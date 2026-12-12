#include "hcsr04.h"
#include "bno08x.h"
#include "io_manager.h"
#include "main.h"
#include <stddef.h>

#define HCSR04_TRIGGER_US          10U
#define HCSR04_ECHO_TIMEOUT_US  30000U
#define HCSR04_SAMPLE_PERIOD_MS    60U
#define HCSR04_MIN_DISTANCE_CM      2U
#define HCSR04_MAX_DISTANCE_CM    400U

typedef enum
{
    HCSR04_IDLE = 0,
    HCSR04_TRIGGER_HIGH,
    HCSR04_WAIT_RISE,
    HCSR04_WAIT_FALL
} HCSR04_State;

static volatile HCSR04_State state;
static volatile uint8_t enabled;
static volatile uint8_t sample_ready;
static volatile uint8_t sample_valid;
static volatile uint16_t sample_distance_cm;
static volatile uint32_t sample_tick;
static uint32_t cycle_per_us;
static uint32_t state_start_cycle;
static uint32_t echo_rise_cycle;
static uint32_t next_trigger_tick;

static void PublishInvalidSample(void)
{
    sample_ready = 1U;
    sample_valid = 0U;
    sample_tick = 0U;
    state = HCSR04_IDLE;
}

void HCSR04_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    cycle_per_us = SystemCoreClock / 1000000U;
    if (cycle_per_us == 0U)
    {
        cycle_per_us = 1U;
    }

    state = HCSR04_IDLE;
    enabled = 0U;
    sample_ready = 0U;
    sample_valid = 0U;
    next_trigger_tick = HAL_GetTick();
    (void)IO_Write(IO_HCSR04_TRIG, GPIO_PIN_RESET);

    gpio.Pin = GPIO_PIN_3;
    gpio.Mode = GPIO_MODE_IT_RISING_FALLING;
    gpio.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(GPIOC, &gpio);
    HAL_NVIC_SetPriority(EXTI3_IRQn, 5U, 0U);
    HAL_NVIC_EnableIRQ(EXTI3_IRQn);
}

void HCSR04_SetEnabled(uint8_t value)
{
    enabled = (value != 0U) ? 1U : 0U;
    state = HCSR04_IDLE;
    sample_ready = 0U;
    sample_valid = 0U;
    next_trigger_tick = HAL_GetTick() + HCSR04_SAMPLE_PERIOD_MS;
    (void)IO_Write(IO_HCSR04_TRIG, GPIO_PIN_RESET);
}

void HCSR04_Task(void)
{
    uint32_t now_cycle;
    uint32_t elapsed_cycles;

    if (enabled == 0U)
    {
        return;
    }

    now_cycle = DWT->CYCCNT;

    switch (state)
    {
        case HCSR04_IDLE:
            if ((int32_t)(HAL_GetTick() - next_trigger_tick) >= 0)
            {
                (void)IO_Write(IO_HCSR04_TRIG, GPIO_PIN_SET);
                state_start_cycle = now_cycle;
                next_trigger_tick = HAL_GetTick() + HCSR04_SAMPLE_PERIOD_MS;
                state = HCSR04_TRIGGER_HIGH;
            }
            break;

        case HCSR04_TRIGGER_HIGH:
            elapsed_cycles = now_cycle - state_start_cycle;
            if (elapsed_cycles >= (HCSR04_TRIGGER_US * cycle_per_us))
            {
                (void)IO_Write(IO_HCSR04_TRIG, GPIO_PIN_RESET);
                state_start_cycle = now_cycle;
                state = HCSR04_WAIT_RISE;
            }
            break;

        case HCSR04_WAIT_RISE:
        case HCSR04_WAIT_FALL:
            if ((uint32_t)(now_cycle - state_start_cycle) >=
                (HCSR04_ECHO_TIMEOUT_US * cycle_per_us))
            {
                PublishInvalidSample();
            }
            break;

        default:
            state = HCSR04_IDLE;
            (void)IO_Write(IO_HCSR04_TRIG, GPIO_PIN_RESET);
            break;
    }
}

void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
    uint32_t edge_cycle;

    if (pin == GPIO_PIN_10)
    {
        BNO08x_NotifyInterrupt();
        return;
    }

    if ((pin != GPIO_PIN_3) || (enabled == 0U))
    {
        return;
    }

    edge_cycle = DWT->CYCCNT;
    if ((state == HCSR04_WAIT_RISE) &&
        (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_3) == GPIO_PIN_SET))
    {
        echo_rise_cycle = edge_cycle;
        state_start_cycle = edge_cycle;
        state = HCSR04_WAIT_FALL;
    }
    else if ((state == HCSR04_WAIT_FALL) &&
             (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_3) == GPIO_PIN_RESET))
    {
        uint32_t pulse_us = (edge_cycle - echo_rise_cycle) / cycle_per_us;
        uint32_t distance = pulse_us / 58U;
        sample_distance_cm = (uint16_t)distance;
        sample_valid = (uint8_t)((distance >= HCSR04_MIN_DISTANCE_CM) &&
                                 (distance <= HCSR04_MAX_DISTANCE_CM));
        sample_tick = HAL_GetTick();
        sample_ready = 1U;
        state = HCSR04_IDLE;
    }
}

uint8_t HCSR04_TakeSample(uint16_t *distance_cm, uint8_t *valid)
{
    if ((sample_ready == 0U) || (distance_cm == NULL) || (valid == NULL))
    {
        return 0U;
    }

    *distance_cm = sample_distance_cm;
    *valid = sample_valid;
    sample_ready = 0U;
    return 1U;
}

uint8_t HCSR04_GetLatestSample(uint16_t *distance_cm, uint32_t now_ms,
                               uint32_t max_age_ms)
{
    uint32_t tick;
    uint16_t distance;

    if ((distance_cm == NULL) || (enabled == 0U) || (sample_valid == 0U))
    {
        return 0U;
    }
    tick = sample_tick;
    distance = sample_distance_cm;
    if (((uint32_t)(now_ms - tick) > max_age_ms) || (tick == 0U))
    {
        return 0U;
    }
    *distance_cm = distance;
    return 1U;
}
