#include "stepper.h"
#include "hcsr04.h"
#include "io_manager.h"
#include "main.h"
#include "udp.h"
#include "uart_manager.h"
#include <stdio.h>
#include <stddef.h>

#define STEP_TIMER_PRESCALER       107U
#define STEP_TIMER_PERIOD          499U  /* 2 kHz timer tick */
#define STEP_START_PERIOD_TICKS      8U  /* 250 step pulses/s */
#define STEP_MIN_PERIOD_TICKS        2U  /* 1 kstep/s max */
#define STEP_RAMP_INTERVAL_TICKS   400U  /* 200 ms per acceleration step */
#define STEP_OPERATION_TIMEOUT_MS 15000U
#define LIMIT_DEBOUNCE_MS            20U
#define LIMIT_DEBOUNCE_TICKS         40U  /* 20 ms at the 2 kHz step timer */
#define AUTO_DOWN_DISTANCE_CM       35U
#define AUTO_DOWN_CONFIRM_COUNT      3U
#define TOP_STABLE_DELAY_MS       1000U

/* Limit switches are NC-to-GND, with a pull-up: open at the limit reads high. */
#define LIMIT_ACTIVE_LEVEL GPIO_PIN_SET

/* TB6600 enable is assumed active-low. Adjust DIR levels to match motor wiring. */
#define DRIVER_ENABLE_LEVEL GPIO_PIN_RESET
#define DRIVER_DISABLE_LEVEL GPIO_PIN_SET
#define STEPPER1_DIR_CLIMB GPIO_PIN_SET
#define STEPPER2_DIR_CLIMB GPIO_PIN_RESET /* Rear lift is mounted mirrored. */

typedef enum
{
    LEVEL_UNKNOWN = 0,
    LEVEL_AT_BOTTOM,
    LEVEL_CLIMBING,
    LEVEL_TOP_SETTLING,
    LEVEL_AT_TOP,
    LEVEL_DESCENDING,
    LEVEL_FAULT
} Level_State;

typedef struct
{
    IO_Signal step;
    IO_Signal dir;
    IO_Signal enable;
    IO_Signal top_limit;
    IO_Signal bottom_limit;
} Stepper_Channel;

static const Stepper_Channel channels[2] = {
    {IO_STEPPER1_STEP, IO_STEPPER1_DIR, IO_STEPPER1_ENA,
     IO_LIFT1_TOP, IO_LIFT1_BOTTOM},
    {IO_STEPPER2_STEP, IO_STEPPER2_DIR, IO_STEPPER2_ENA,
     IO_LIFT2_TOP, IO_LIFT2_BOTTOM}
};

TIM_HandleTypeDef htim6;
static volatile Level_State level_state = LEVEL_UNKNOWN;
static volatile uint8_t motor_done[2];
static volatile uint8_t step_phase[2];
static volatile uint8_t step_wait[2];
static volatile uint8_t step_period_ticks;
static volatile uint16_t operation_ms;
static volatile uint16_t submillisecond_ticks;
static volatile uint16_t ramp_ticks;
static volatile uint8_t fault_code;
static uint32_t top_settle_started;
static uint8_t distance_confirmations;
static uint8_t fault_reported;
static uint8_t descent_reported;
static uint8_t hcsr04_after_climb = 1U;
static const char *top_done_status = "ACT_DONE:LEO";
static volatile uint8_t limit_stable[4];
static volatile uint8_t limit_candidate[4];
static volatile uint8_t limit_debounce_ticks[4];

static const IO_Signal limit_signals[4] = {
    IO_LIFT1_TOP, IO_LIFT1_BOTTOM, IO_LIFT2_TOP, IO_LIFT2_BOTTOM
};

static uint8_t LimitActive(IO_Signal signal)
{
    uint32_t i;

    for (i = 0U; i < 4U; ++i)
    {
        if (limit_signals[i] == signal)
        {
            return limit_stable[i];
        }
    }

    return 0U;
}

static void UpdateLimitDebounce(void)
{
    uint32_t i;

    for (i = 0U; i < 4U; ++i)
    {
        uint8_t raw_active = (uint8_t)(IO_Read(limit_signals[i]) == LIMIT_ACTIVE_LEVEL);

        if (raw_active != limit_candidate[i])
        {
            limit_candidate[i] = raw_active;
            limit_debounce_ticks[i] = 0U;
        }
        else if (limit_debounce_ticks[i] < LIMIT_DEBOUNCE_TICKS)
        {
            ++limit_debounce_ticks[i];
            if (limit_debounce_ticks[i] >= LIMIT_DEBOUNCE_TICKS)
            {
                limit_stable[i] = limit_candidate[i];
            }
        }
    }
}

static void SetStepPulsesLow(void)
{
    uint32_t i;

    for (i = 0U; i < 2U; ++i)
    {
        (void)IO_Write(channels[i].step, GPIO_PIN_RESET);
    }
}

static void DisableStepperDrivers(void)
{
    uint32_t i;

    for (i = 0U; i < 2U; ++i)
    {
        (void)IO_Write(channels[i].enable, DRIVER_DISABLE_LEVEL);
    }
}

static uint8_t LimitsContradictory(uint32_t index)
{
    return (uint8_t)((LimitActive(channels[index].top_limit) != 0U) &&
                     (LimitActive(channels[index].bottom_limit) != 0U));
}

static uint8_t AtBothBottomLimits(void)
{
    return (uint8_t)(LimitActive(IO_LIFT1_BOTTOM) &&
                     LimitActive(IO_LIFT2_BOTTOM) &&
                     !LimitActive(IO_LIFT1_TOP) &&
                     !LimitActive(IO_LIFT2_TOP));
}

static uint8_t AtBothTopLimits(void)
{
    return (uint8_t)(LimitActive(IO_LIFT1_TOP) &&
                     LimitActive(IO_LIFT2_TOP) &&
                     !LimitActive(IO_LIFT1_BOTTOM) &&
                     !LimitActive(IO_LIFT2_BOTTOM));
}

static void StopStepTimer(void)
{
    (void)HAL_TIM_Base_Stop_IT(&htim6);
}

static void EnterFault(uint8_t code)
{
    uint8_t was_moving = Stepper_IsMotionActive();

    StopStepTimer();
    SetStepPulsesLow();
    if (was_moving == 0U)
    {
        DisableStepperDrivers();
    }
    HCSR04_SetEnabled(0U);
    fault_code = code;
    level_state = LEVEL_FAULT;
}

static HAL_StatusTypeDef StartMotion(uint8_t climbing)
{
    uint32_t i;

    if (climbing != 0U)
    {
        HCSR04_SetEnabled(0U);
        distance_confirmations = 0U;
        for (i = 0U; i < 2U; ++i)
        {
            (void)IO_Write(channels[i].dir,
                           (i == 0U) ? STEPPER1_DIR_CLIMB : STEPPER2_DIR_CLIMB);
        }
        level_state = LEVEL_CLIMBING;
    }
    else
    {
        HCSR04_SetEnabled(0U);
        distance_confirmations = 0U;
        for (i = 0U; i < 2U; ++i)
        {
            GPIO_PinState down_dir = (i == 0U) ?
                ((STEPPER1_DIR_CLIMB == GPIO_PIN_SET) ? GPIO_PIN_RESET : GPIO_PIN_SET) :
                ((STEPPER2_DIR_CLIMB == GPIO_PIN_SET) ? GPIO_PIN_RESET : GPIO_PIN_SET);
            (void)IO_Write(channels[i].dir, down_dir);
        }
        level_state = LEVEL_DESCENDING;
    }

    for (i = 0U; i < 2U; ++i)
    {
        motor_done[i] = 0U;
        step_phase[i] = 0U;
        step_wait[i] = 0U;
        (void)IO_Write(channels[i].step, GPIO_PIN_RESET);
        (void)IO_Write(channels[i].enable, DRIVER_ENABLE_LEVEL);
    }

    operation_ms = 0U;
    submillisecond_ticks = 0U;
    ramp_ticks = 0U;
    step_period_ticks = STEP_START_PERIOD_TICKS;
    fault_code = 0U;
    fault_reported = 0U;
    descent_reported = 0U;

    __HAL_TIM_SET_COUNTER(&htim6, 0U);
    if (HAL_TIM_Base_Start_IT(&htim6) != HAL_OK)
    {
        EnterFault(4U);
        return HAL_ERROR;
    }
    return HAL_OK;
}

void Stepper_Init(void)
{
    uint32_t i;

    __HAL_RCC_TIM6_CLK_ENABLE();
    for (i = 0U; i < 4U; ++i)
    {
        limit_stable[i] = (uint8_t)(IO_Read(limit_signals[i]) == LIMIT_ACTIVE_LEVEL);
        limit_candidate[i] = limit_stable[i];
        limit_debounce_ticks[i] = LIMIT_DEBOUNCE_TICKS;
    }

    htim6.Instance = TIM6;
    htim6.Init.Prescaler = STEP_TIMER_PRESCALER;
    htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim6.Init.Period = STEP_TIMER_PERIOD;
    htim6.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
    {
        Error_Handler();
    }

    HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 6U, 0U);
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
    SetStepPulsesLow();
    DisableStepperDrivers();
    HCSR04_Init();

    if (LimitsContradictory(0U) || LimitsContradictory(1U))
    {
        EnterFault(1U);
    }
    else if (AtBothBottomLimits())
    {
        level_state = LEVEL_AT_BOTTOM;
    }
    else
    {
        level_state = LEVEL_UNKNOWN;
    }
}

static Stepper_CommandResult StartClimbWithMode(uint8_t enable_hcsr04,
                                                const char *done_status)
{
    if ((level_state == LEVEL_CLIMBING) ||
        (level_state == LEVEL_DESCENDING) ||
        (level_state == LEVEL_TOP_SETTLING))
    {
        return STEPPER_COMMAND_BUSY;
    }
    if (level_state != LEVEL_AT_BOTTOM)
    {
        return STEPPER_COMMAND_NOT_AT_BOTTOM;
    }
    if (LimitsContradictory(0U) || LimitsContradictory(1U) ||
        !AtBothBottomLimits())
    {
        return STEPPER_COMMAND_LIMIT_FAULT;
    }
    hcsr04_after_climb = (enable_hcsr04 != 0U) ? 1U : 0U;
    top_done_status = (done_status != NULL) ? done_status : "ACT_DONE:LEO";
    if (StartMotion(1U) != HAL_OK)
    {
        return STEPPER_COMMAND_TIMER_FAULT;
    }
    return STEPPER_COMMAND_OK;
}

Stepper_CommandResult Stepper_StartClimb(void)
{
    return StartClimbWithMode(1U, "ACT_DONE:LEO");
}

Stepper_CommandResult Stepper_NangThan(void)
{
    /* NANG_THAN raises the body for block placement; keep HC-SR04 disabled. */
    HCSR04_SetEnabled(0U);
    return StartClimbWithMode(0U, "ACT_DONE:NANG_THAN");
}

Stepper_CommandResult Stepper_LeoCauThang(void)
{
    /* One-shot ascent: do not arm the HC-SR04 auto-descent after reaching top. */
    return StartClimbWithMode(0U, "ACT_DONE:LEO_CAU_THANG");
}

void Stepper_Abort(void)
{
    if (Stepper_IsMotionActive() == 0U) return;

    StopStepTimer();
    SetStepPulsesLow();
    HCSR04_SetEnabled(0U);
    /* Keep both drivers enabled to hold the mechanism at its current position. */
    fault_code = 6U;
    fault_reported = 0U;
    level_state = LEVEL_FAULT;
}

uint8_t Stepper_IsMotionActive(void)
{
    return (uint8_t)((level_state == LEVEL_CLIMBING) ||
                     (level_state == LEVEL_DESCENDING) ||
                     (level_state == LEVEL_TOP_SETTLING));
}

static void Stepper_TickISR(void)
{
    uint32_t i;

    UpdateLimitDebounce();

    if ((level_state != LEVEL_CLIMBING) && (level_state != LEVEL_DESCENDING))
    {
        return;
    }

    if (++submillisecond_ticks >= 2U)
    {
        submillisecond_ticks = 0U;
        if (++operation_ms >= STEP_OPERATION_TIMEOUT_MS)
        {
            EnterFault(3U);
            return;
        }
    }

    if (++ramp_ticks >= STEP_RAMP_INTERVAL_TICKS)
    {
        ramp_ticks = 0U;
        if (step_period_ticks > STEP_MIN_PERIOD_TICKS)
        {
            --step_period_ticks;
        }
    }

    for (i = 0U; i < 2U; ++i)
    {
        IO_Signal target_limit = (level_state == LEVEL_CLIMBING) ?
                                 channels[i].top_limit : channels[i].bottom_limit;

        if (motor_done[i] != 0U)
        {
            continue;
        }
        if (LimitsContradictory(i) != 0U)
        {
            EnterFault(1U);
            return;
        }
        if (step_phase[i] != 0U)
        {
            (void)IO_Write(channels[i].step, GPIO_PIN_RESET);
            step_phase[i] = 0U;
            step_wait[i] = (uint8_t)(step_period_ticks - 2U);
            continue;
        }
        if (step_wait[i] > 0U)
        {
            --step_wait[i];
            continue;
        }
        if (LimitActive(target_limit) != 0U)
        {
            motor_done[i] = 1U;
            continue;
        }

        (void)IO_Write(channels[i].step, GPIO_PIN_SET);
        step_phase[i] = 1U;
    }

    if ((motor_done[0] != 0U) && (motor_done[1] != 0U))
    {
        StopStepTimer();
        SetStepPulsesLow();
        if (level_state == LEVEL_CLIMBING)
        {
            level_state = LEVEL_TOP_SETTLING;
            top_settle_started = HAL_GetTick();
        }
        else
        {
            level_state = LEVEL_AT_BOTTOM;
            HCSR04_SetEnabled(0U);
        }
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *timer)
{
    if (timer->Instance == TIM6)
    {
        Stepper_TickISR();
    }
}

void Stepper_Task(void)
{
    uint16_t distance_cm;
    uint8_t valid;
    uint32_t now = HAL_GetTick();

    HCSR04_Task();

    if ((level_state == LEVEL_TOP_SETTLING) &&
        ((uint32_t)(now - top_settle_started) >= TOP_STABLE_DELAY_MS))
    {
        level_state = LEVEL_AT_TOP;
        distance_confirmations = 0U;
        descent_reported = 0U;
        HCSR04_SetEnabled(hcsr04_after_climb);
        UDP_Manager_SendStatus(top_done_status);
    }

    if ((level_state == LEVEL_AT_TOP) &&
        (hcsr04_after_climb != 0U) &&
        (HCSR04_TakeSample(&distance_cm, &valid) != 0U))
    {
        if ((valid != 0U) && (distance_cm > AUTO_DOWN_DISTANCE_CM))
        {
            if (distance_confirmations < AUTO_DOWN_CONFIRM_COUNT)
            {
                ++distance_confirmations;
            }
        }
        else
        {
            distance_confirmations = 0U;
        }

        if ((distance_confirmations >= AUTO_DOWN_CONFIRM_COUNT) &&
            (descent_reported == 0U))
        {
            if (!AtBothTopLimits())
            {
                EnterFault(2U);
            }
            else if (UART_Manager_SendMotion(0, 0) != HAL_OK)
            {
                EnterFault(5U);
            }
            else if (StartMotion(0U) == HAL_OK)
            {
                descent_reported = 1U;
                UDP_Manager_SendStatus("STAIR_AUTO_DOWN");
                UDP_Manager_SendStatus("ACT_BUSY:XUONG");
            }
            else
            {
                EnterFault(2U);
            }
        }
    }

    if ((level_state == LEVEL_AT_BOTTOM) && (descent_reported != 0U))
    {
        descent_reported = 0U;
        UDP_Manager_SendStatus("ACT_DONE:XUONG");
    }

    if ((level_state == LEVEL_FAULT) && (fault_reported == 0U))
    {
        char message[24];
        (void)snprintf(message, sizeof(message), "ACT_FAULT:%u", fault_code);
        (void)IO_Write(IO_FAULT_LED, GPIO_PIN_SET);
        (void)IO_Write(IO_BUZZER, GPIO_PIN_SET);
        UDP_Manager_SendStatus(message);
        fault_reported = 1U;
    }
}
