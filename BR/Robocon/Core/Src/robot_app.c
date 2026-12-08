#include "robot_app.h"
#include "actuator.h"
#include "encoder.h"
#include "io_manager.h"
#include "stepper.h"
#include "protocol.h"
#include "udp.h"
#include "uart_manager.h"
#include "servo_manager.h"
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#define MOTION_TIMEOUT_MS       300U
#define TELEMETRY_PERIOD_MS      20U
#define HEARTBEAT_PERIOD_MS     500U
#define ALERT_BEEP_MS           120U
#define CONTROL_QUEUE_DEPTH       4U
#define CONTROL_QUEUE_MAX_SIZE   64U
#define CONTROL_ITEM_MOTION        0U
#define CONTROL_ITEM_SERVO         1U

typedef struct
{
    uint16_t length;
    uint8_t type;
    uint8_t data[CONTROL_QUEUE_MAX_SIZE];
} ControlQueueItem;

static ControlQueueItem control_queue[CONTROL_QUEUE_DEPTH];
static uint8_t control_queue_head;
static uint8_t control_queue_tail;
static uint8_t control_queue_count;

static uint32_t last_motion_tick;
static uint32_t next_telemetry_tick;
static uint32_t next_heartbeat_tick;
static uint32_t beep_end_tick;
static uint32_t motion_sequence;
static uint8_t motion_active;
static uint8_t watchdog_stopped = 1U;
static uint8_t heartbeat_state;
static uint8_t alert_beeping;

static void SignalAlert(void)
{
    alert_beeping = 1U;
    beep_end_tick = HAL_GetTick() + ALERT_BEEP_MS;
    (void)IO_Write(IO_BUZZER, GPIO_PIN_SET);
}

static void SendMotionStop(const char *status)
{
    if (UART_Manager_SendMotion(0, 0) == HAL_OK)
    {
        motion_active = 0U;
        watchdog_stopped = 1U;
        if (status != NULL)
        {
            UDP_Manager_SendStatus(status);
        }
    }
    else
    {
        (void)IO_Write(IO_FAULT_LED, GPIO_PIN_SET);
        SignalAlert();
        UDP_Manager_SendStatus("FAULT:UART_TX");
    }
}

void RobotApp_Init(void)
{
    IO_Manager_Init();
    Encoder_Init();
    Stepper_Init();
    ServoManager_Init();
    UDP_Manager_Init();
    (void)UART_Manager_SendMotion(0, 0);

    last_motion_tick = HAL_GetTick();
    next_telemetry_tick = last_motion_tick;
    next_heartbeat_tick = last_motion_tick;
    (void)IO_Write(IO_STATUS_LED1, GPIO_PIN_RESET);
    (void)IO_Write(IO_FAULT_LED, GPIO_PIN_RESET);
    (void)IO_Write(IO_BUZZER, GPIO_PIN_RESET);
}

static uint8_t QueueControlItem(const uint8_t *data,
                                uint16_t length,
                                uint8_t type)
{
    ControlQueueItem *item;

    if ((data == NULL) || (length == 0U) ||
        (length > CONTROL_QUEUE_MAX_SIZE) ||
        (control_queue_count >= CONTROL_QUEUE_DEPTH))
    {
        return 0U;
    }

    item = &control_queue[control_queue_head];
    memcpy(item->data, data, length);
    item->length = length;
    item->type = type;
    control_queue_head = (uint8_t)((control_queue_head + 1U) % CONTROL_QUEUE_DEPTH);
    ++control_queue_count;
    return 1U;
}

uint8_t RobotApp_QueueControl(const uint8_t *data, uint16_t length)
{
    return QueueControlItem(data, length, CONTROL_ITEM_MOTION);
}

uint8_t RobotApp_QueueServo(const uint8_t *data, uint16_t length)
{
    return QueueControlItem(data, length, CONTROL_ITEM_SERVO);
}

static void HandleStepperClimb(Stepper_CommandResult (*climb_fn)(void),
                               const char *busy_status)
{
    Stepper_CommandResult result;

    if (UART_Manager_SendMotion(0, 0) != HAL_OK)
    {
        UDP_Manager_SendStatus("ACT_FAULT:UART_TX");
        return;
    }

    result = climb_fn();
    if (result == STEPPER_COMMAND_OK)
    {
        UDP_Manager_SendStatus(busy_status);
    }
    else if (result == STEPPER_COMMAND_BUSY)
    {
        UDP_Manager_SendStatus("COMMAND_REJECTED:STEPPER_BUSY");
    }
    else if (result == STEPPER_COMMAND_NOT_AT_BOTTOM)
    {
        UDP_Manager_SendStatus("COMMAND_REJECTED:NOT_AT_BOTTOM");
    }
    else if (result == STEPPER_COMMAND_LIMIT_FAULT)
    {
        UDP_Manager_SendStatus("ACT_FAULT:LIMIT_STATE");
        (void)IO_Write(IO_FAULT_LED, GPIO_PIN_SET);
    }
    else
    {
        UDP_Manager_SendStatus("ACT_FAULT:STEPPER_TIMER");
        (void)IO_Write(IO_FAULT_LED, GPIO_PIN_SET);
    }
}

static uint8_t DispatchActuatorCommand(Robot_TextCommand cmd)
{
    static const struct
    {
        Robot_TextCommand command;
        void (*handler)(void);
        const char *status;
    } table[] = {
        {ROBOT_CMD_GAP_EARTH,   Actuator_GapEarth,   "ACT_DONE:GAP_EARTH"},
        {ROBOT_CMD_GAP_SKY,     Actuator_GapSky,     "ACT_DONE:GAP_SKY"},
        {ROBOT_CMD_GAP_MUSTIKA, Actuator_GapMustika, "ACT_DONE:GAP_MUSTIKA"},
        {ROBOT_CMD_THA_EARTH,   Actuator_ThaEarth,   "ACT_DONE:THA_EARTH"},
        {ROBOT_CMD_THA_SKY,     Actuator_ThaSky,     "ACT_DONE:THA_SKY"},
        {ROBOT_CMD_THA_MUSTIKA, Actuator_ThaMustika, "ACT_DONE:THA_MUSTIKA"}
    };
    size_t i;

    for (i = 0U; i < (sizeof(table) / sizeof(table[0])); ++i)
    {
        if (table[i].command == cmd)
        {
            table[i].handler();
            UDP_Manager_SendStatus(table[i].status);
            return 1U;
        }
    }

    return 0U;
}

static void ProcessControl(const ControlQueueItem *item)
{
    const uint8_t *data = item->data;
    uint16_t length = item->length;
    Robot_MotionCommand command;
    Robot_TextCommand text_command;
    char response[48];

    if (item->type == CONTROL_ITEM_SERVO)
    {
        uint8_t angle_deg;
        if (Protocol_ParseServoAngle(data, length, &angle_deg) == 0U)
        {
            UDP_Manager_SendStatus("SERVO_REJECTED:BAD_PACKET");
            return;
        }
        if (ServoManager_SetAngle(angle_deg) == 0U)
        {
            UDP_Manager_SendStatus("SERVO_REJECTED:ANGLE");
            return;
        }
        (void)snprintf(response, sizeof(response), "SERVO_APPLIED:%u",
                       (unsigned int)angle_deg);
        UDP_Manager_SendStatus(response);
        return;
    }

    text_command = Protocol_ParseTextCommand(data, length);
    if (text_command == ROBOT_CMD_STOP)
    {
        SendMotionStop("STOP_APPLIED");
        return;
    }

    if (text_command == ROBOT_CMD_LEO)
    {
        HandleStepperClimb(Stepper_StartClimb, "ACT_BUSY:LEO");
        return;
    }

    if (text_command == ROBOT_CMD_LEO_CAU_THANG)
    {
        HandleStepperClimb(Stepper_LeoCauThang, "ACT_BUSY:LEO_CAU_THANG");
        return;
    }

    if (text_command == ROBOT_CMD_NANG_THAN)
    {
        HandleStepperClimb(Stepper_NangThan, "ACT_BUSY:NANG_THAN");
        return;
    }

    if (DispatchActuatorCommand(text_command) != 0U)
    {
        return;
    }

    if (text_command == ROBOT_CMD_UNSUPPORTED_ACTION)
    {
        (void)IO_Write(IO_FAULT_LED, GPIO_PIN_SET);
        SignalAlert();
        UDP_Manager_SendStatus("ACTION_NOT_IMPLEMENTED");
        return;
    }

    if (Protocol_ParseMotion(data, length, &command) == 0U)
    {
        UDP_Manager_SendStatus("COMMAND_REJECTED:BAD_PACKET");
        return;
    }

    if ((Stepper_IsMotionActive() != 0U) &&
        ((command.angular_mrad_s != 0) || (command.linear_mm_s != 0)))
    {
        UDP_Manager_SendStatus("COMMAND_REJECTED:STAIR_ACTIVE");
        return;
    }

    {
        int16_t steer = (int16_t)(((int32_t)command.angular_mrad_s * 1000) /
                                  ROBOT_ANGULAR_LIMIT_MRAD_S);
        int16_t speed = (int16_t)(((int32_t)command.linear_mm_s * 1000) /
                                  ROBOT_LINEAR_LIMIT_MM_S);

        if (UART_Manager_SendMotion(steer, speed) != HAL_OK)
        {
            (void)UART_Manager_SendMotion(0, 0);
            motion_active = 0U;
            watchdog_stopped = 1U;
            (void)IO_Write(IO_FAULT_LED, GPIO_PIN_SET);
            SignalAlert();
            UDP_Manager_SendStatus("FAULT:UART_TX");
            return;
        }
    }

    ++motion_sequence;
    last_motion_tick = HAL_GetTick();
    motion_active = (uint8_t)((command.angular_mrad_s != 0) ||
                              (command.linear_mm_s != 0));
    watchdog_stopped = 0U;
    (void)IO_Write(IO_FAULT_LED, GPIO_PIN_RESET);
    (void)snprintf(response, sizeof(response), "MOTION_APPLIED:%lu",
                   (unsigned long)motion_sequence);
    UDP_Manager_SendStatus(response);
}

void RobotApp_Task(void)
{
    uint32_t now = HAL_GetTick();
    int32_t counts[ENCODER_COUNT];
    uint32_t i;

    if (control_queue_count > 0U)
    {
        ControlQueueItem *item = &control_queue[control_queue_tail];
        ProcessControl(item);
        control_queue_tail = (uint8_t)((control_queue_tail + 1U) % CONTROL_QUEUE_DEPTH);
        --control_queue_count;
        now = HAL_GetTick();
    }

    Encoder_Update();
    Stepper_Task();

    if ((motion_active != 0U) &&
        ((uint32_t)(now - last_motion_tick) >= MOTION_TIMEOUT_MS) &&
        (watchdog_stopped == 0U))
    {
        SendMotionStop("MOTION_TIMEOUT:STOPPED");
        (void)IO_Write(IO_FAULT_LED, GPIO_PIN_SET);
    }

    if ((int32_t)(now - next_telemetry_tick) >= 0)
    {
        next_telemetry_tick = now + TELEMETRY_PERIOD_MS;
        for (i = 0U; i < ENCODER_COUNT; ++i)
        {
            counts[i] = Encoder_GetCount((Encoder_Id)i);
        }
        UDP_Manager_SendEncoderTelemetry(motion_sequence, now, counts);
    }

    if ((int32_t)(now - next_heartbeat_tick) >= 0)
    {
        next_heartbeat_tick = now + HEARTBEAT_PERIOD_MS;
        heartbeat_state ^= 1U;
        (void)IO_Write(IO_STATUS_LED1,
                       heartbeat_state ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }

    if ((alert_beeping != 0U) && ((int32_t)(now - beep_end_tick) >= 0))
    {
        alert_beeping = 0U;
        (void)IO_Write(IO_BUZZER, GPIO_PIN_RESET);
    }
}
