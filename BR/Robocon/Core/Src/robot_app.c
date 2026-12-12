#include "robot_app.h"
#include "actuator.h"
#include "encoder.h"
#include "io_manager.h"
#include "stepper.h"
#include "hcsr04.h"
#include "bno08x.h"
#include "protocol.h"
#include "safety.h"
#include "udp.h"
#include "uart_manager.h"
#include "servo_manager.h"
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#define MOTION_TIMEOUT_MS       300U
#define BRIDGE_CONTROL_TIMEOUT_MS 350U
#ifndef ENCODER_STALL_TIMEOUT_MS
#define ENCODER_STALL_TIMEOUT_MS 1000U
#endif
#ifndef ENCODER_WATCH_MIN_VX_MM_S
#define ENCODER_WATCH_MIN_VX_MM_S 250
#endif
#ifndef ENCODER_WATCH_MIN_WZ_MRAD_S
#define ENCODER_WATCH_MIN_WZ_MRAD_S 700
#endif
#define TELEMETRY_PERIOD_MS      20U
#define HEARTBEAT_PERIOD_MS     500U
#define ALERT_BEEP_MS           120U
#define CONTROL_QUEUE_DEPTH       4U
#define CONTROL_QUEUE_MAX_SIZE   64U
#define DEFERRED_ACTUATOR_DEPTH   8U
#define V1_ACK_CACHE_DEPTH         4U
#define YAW_RATE_PID_KP            0.35f
#define YAW_RATE_PID_KI            0.08f
#define YAW_RATE_PID_KD            0.004f
#define YAW_RATE_PID_INTEGRAL_MAX  8000.0f
#define YAW_RATE_PID_DT_MIN        0.005f
#define YAW_RATE_PID_DT_MAX        0.100f
#define STEPPER_AUTO_REFRESH_MS       40U
#define CONTROL_ITEM_MOTION        0U
#define CONTROL_ITEM_SERVO         1U
#define CONTROL_ITEM_PROTOCOL_V1   2U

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
static Robot_ProtocolV1Packet deferred_actuator_queue[DEFERRED_ACTUATOR_DEPTH];
static uint8_t deferred_actuator_head;
static uint8_t deferred_actuator_tail;
static uint8_t deferred_actuator_count;

static uint32_t last_motion_tick;
static uint32_t last_bridge_control_tick;
static uint32_t next_telemetry_tick;
static uint32_t next_heartbeat_tick;
static uint32_t beep_end_tick;
static uint32_t motion_sequence;
static uint8_t motion_active;
static uint8_t watchdog_stopped = 1U;
static int32_t encoder_watch_count[ENCODER_COUNT];
static uint32_t encoder_watch_progress_tick[ENCODER_COUNT];
static uint8_t encoder_watch_active;
static uint8_t encoder_fault_latched;
static uint8_t heartbeat_state;
static uint8_t alert_beeping;
static uint8_t v1_sequence_initialized;
static uint16_t v1_last_sequence;
typedef struct
{
    uint16_t sequence;
    uint16_t command;
    uint16_t result;
    uint8_t valid;
} V1AckCacheEntry;
static V1AckCacheEntry v1_ack_cache[V1_ACK_CACHE_DEPTH];
static uint8_t v1_ack_cache_next;
static float yaw_pid_integral;
static float yaw_pid_previous_rate;
static uint32_t yaw_pid_last_tick;
static uint32_t stepper_auto_refresh_tick;
static uint8_t stepper_auto_drive_active;
static Safety_Manager safety_manager;
static uint8_t safety_stop_applied;
typedef enum
{
    EARTH_STACK_IDLE = 0U,
    EARTH_STACK_WAIT_TOP,
    EARTH_STACK_WAIT_DROP,
    EARTH_STACK_WAIT_BOTTOM,
    EARTH_STACK_FAULT
} EarthStackState;
static EarthStackState earth_stack_state;
static void SignalAlert(void);
static void SendMotionStop(const char *status);
static uint8_t EarthStack_IsActive(void);
static uint16_t ExecuteV1Command(const Robot_ProtocolV1Packet *packet);

#if SAFETY_IO_COMMISSIONED
static Safety_Observation Safety_ReadLevel(IO_Signal signal,
                                           uint8_t safe_level)
{
    return ((uint8_t)IO_Read(signal) == safe_level) ?
           SAFETY_OBSERVATION_SAFE : SAFETY_OBSERVATION_FAULT;
}
#endif

static Safety_Inputs Safety_ReadInputs(void)
{
    Safety_Inputs inputs = {
        SAFETY_OBSERVATION_UNKNOWN,
        SAFETY_OBSERVATION_UNKNOWN,
        SAFETY_OBSERVATION_UNKNOWN,
        SAFETY_OBSERVATION_UNKNOWN,
        SAFETY_OBSERVATION_UNKNOWN
    };

#if SAFETY_IO_COMMISSIONED
    inputs.estop_feedback_1 = Safety_ReadLevel(
        IO_ESTOP_FEEDBACK1, SAFETY_ESTOP1_SAFE_LEVEL);
    inputs.estop_feedback_2 = Safety_ReadLevel(
        IO_ESTOP_FEEDBACK2, SAFETY_ESTOP2_SAFE_LEVEL);
    inputs.safety_feedback = Safety_ReadLevel(
        IO_SAFETY_FEEDBACK, SAFETY_CHAIN_SAFE_LEVEL);
    inputs.hoverboard_front_fault = Safety_ReadLevel(
        IO_HOVERBOARD_FRONT_FAULT, SAFETY_HOVERBOARD_FRONT_SAFE_LEVEL);
    inputs.hoverboard_rear_fault = Safety_ReadLevel(
        IO_HOVERBOARD_REAR_FAULT, SAFETY_HOVERBOARD_REAR_SAFE_LEVEL);
#endif
    return inputs;
}

static void SafetyManager_Task(void)
{
    Safety_Inputs inputs = Safety_ReadInputs();

    Safety_ManagerUpdate(&safety_manager, &inputs);
    if ((Safety_ManagerIsMotionPermitted(&safety_manager) == 0U) &&
        (safety_stop_applied == 0U))
    {
        safety_stop_applied = 1U;
        SendMotionStop("FAULT:SAFETY_INTERLOCK");
        (void)IO_Write(IO_FAULT_LED, GPIO_PIN_SET);
        SignalAlert();
        UDP_Manager_SendStatus("SAFETY_LATCHED:POWER_CYCLE_REQUIRED");
        UDP_Manager_SendV1Fault(ROBOT_V1_FAULT_SAFETY_INTERLOCK,
                                ROBOT_V1_FAULT_SOURCE_SAFETY,
                                v1_last_sequence, HAL_GetTick());
    }
}

static uint8_t QueueDeferredActuator(const Robot_ProtocolV1Packet *packet)
{
    if ((packet == NULL) || (deferred_actuator_count >= DEFERRED_ACTUATOR_DEPTH))
        return 0U;
    deferred_actuator_queue[deferred_actuator_head] = *packet;
    deferred_actuator_head = (uint8_t)((deferred_actuator_head + 1U) %
                                       DEFERRED_ACTUATOR_DEPTH);
    ++deferred_actuator_count;
    return 1U;
}

static void ClearDeferredActuators(void)
{
    deferred_actuator_head = 0U;
    deferred_actuator_tail = 0U;
    deferred_actuator_count = 0U;
}

static void ServiceDeferredActuator(void)
{
    uint16_t result;
    Robot_ProtocolV1Packet *packet;
    if ((deferred_actuator_count == 0U) || (Actuator_IsBusy() != 0U) ||
        (EarthStack_IsActive() != 0U))
        return;
    packet = &deferred_actuator_queue[deferred_actuator_tail];
    result = ExecuteV1Command(packet);
    if (result == ROBOT_V1_ACK_OK)
    {
        deferred_actuator_tail = (uint8_t)((deferred_actuator_tail + 1U) %
                                           DEFERRED_ACTUATOR_DEPTH);
        --deferred_actuator_count;
    }
    else
    {
        UDP_Manager_SendStatus("ACT_REJECTED:QUEUED_COMMAND");
        deferred_actuator_tail = (uint8_t)((deferred_actuator_tail + 1U) %
                                           DEFERRED_ACTUATOR_DEPTH);
        --deferred_actuator_count;
    }
}

static uint8_t EarthStack_IsActive(void)
{
    return (uint8_t)(earth_stack_state != EARTH_STACK_IDLE);
}

static void EncoderWatch_Arm(void)
{
    uint32_t i;
    uint32_t now = HAL_GetTick();
    for (i = 0U; i < ENCODER_COUNT; ++i)
    {
        encoder_watch_count[i] = Encoder_GetCount((Encoder_Id)i);
        encoder_watch_progress_tick[i] = now;
    }
    encoder_watch_active = 1U;
}

static void EncoderWatch_Task(uint32_t now)
{
    uint32_t i;
    if ((encoder_watch_active == 0U) || (encoder_fault_latched != 0U)) return;
    for (i = 0U; i < ENCODER_COUNT; ++i)
    {
        int32_t count = Encoder_GetCount((Encoder_Id)i);
        if (count != encoder_watch_count[i])
        {
            encoder_watch_count[i] = count;
            encoder_watch_progress_tick[i] = now;
        }
        else if ((uint32_t)(now - encoder_watch_progress_tick[i]) >=
                 ENCODER_STALL_TIMEOUT_MS)
        {
            encoder_fault_latched = 1U;
            encoder_watch_active = 0U;
            SendMotionStop("FAULT:ENCODER_STALL");
            (void)IO_Write(IO_FAULT_LED, GPIO_PIN_SET);
            SignalAlert();
            UDP_Manager_SendV1Fault(ROBOT_V1_FAULT_ENCODER_STALL,
                                    ROBOT_V1_FAULT_SOURCE_DRIVE,
                                    v1_last_sequence, now);
            return;
        }
    }
}

static void BridgeControlWatchdog_Task(uint32_t now)
{
    uint8_t local_action_active = (uint8_t)(
        (Stepper_IsMotionActive() != 0U) ||
        (stepper_auto_drive_active != 0U) ||
        (Actuator_IsBusy() != 0U));
    if ((local_action_active != 0U) &&
        ((uint32_t)(now - last_bridge_control_tick) >=
         BRIDGE_CONTROL_TIMEOUT_MS))
    {
        SendMotionStop("FAULT:BRIDGE_CONTROL_TIMEOUT");
        (void)IO_Write(IO_FAULT_LED, GPIO_PIN_SET);
        SignalAlert();
        UDP_Manager_SendV1Fault(ROBOT_V1_FAULT_BRIDGE_TIMEOUT,
                                ROBOT_V1_FAULT_SOURCE_LINK,
                                v1_last_sequence, now);
    }
}

static void EarthStack_StartLowering(const char *failure_status)
{
    Stepper_CommandResult result = Stepper_HaThan();
    if (result == STEPPER_COMMAND_OK)
    {
        earth_stack_state = EARTH_STACK_WAIT_BOTTOM;
        UDP_Manager_SendStatus("ACT_STEP:EARTH_BODY_LOWERING");
    }
    else
    {
        earth_stack_state = EARTH_STACK_FAULT;
        UDP_Manager_SendStatus((failure_status != NULL) ? failure_status :
                               "ACT_FAULT:EARTH_BODY_LOWER");
    }
}

static void EarthStack_StartDropAtTop(void)
{
    Actuator_StartResult result = Actuator_ThaEarth();
    if (result == ACTUATOR_START_OK)
    {
        earth_stack_state = EARTH_STACK_WAIT_DROP;
        UDP_Manager_SendStatus("ACT_BUSY:THA_EARTH_STACK");
        return;
    }

    if (result == ACTUATOR_START_NOT_COMMISSIONED)
        UDP_Manager_SendStatus("ACT_REJECTED:NOT_COMMISSIONED");
    else if (result == ACTUATOR_START_BUSY)
        UDP_Manager_SendStatus("ACT_REJECTED:BUSY");
    else if (result == ACTUATOR_START_LATCHED_FAULT)
        UDP_Manager_SendStatus("ACT_REJECTED:FAULT_LATCHED");
    else
        UDP_Manager_SendStatus("ACT_REJECTED:LIMIT_OR_IO");
    EarthStack_StartLowering("ACT_FAULT:EARTH_BODY_RECOVERY");
}

static void EarthStack_Service(void)
{
    if (earth_stack_state == EARTH_STACK_WAIT_TOP)
    {
        if (Stepper_IsFaulted() != 0U)
        {
            earth_stack_state = EARTH_STACK_FAULT;
            UDP_Manager_SendStatus("ACT_FAULT:EARTH_BODY_RAISE");
        }
        else if ((Stepper_IsMotionActive() == 0U) &&
                 (Stepper_IsAtTop() != 0U))
        {
            EarthStack_StartDropAtTop();
        }
    }
    else if (earth_stack_state == EARTH_STACK_WAIT_BOTTOM)
    {
        if (Stepper_IsFaulted() != 0U)
        {
            earth_stack_state = EARTH_STACK_FAULT;
            UDP_Manager_SendStatus("ACT_FAULT:EARTH_BODY_LOWER");
        }
        else if ((Stepper_IsMotionActive() == 0U) &&
                 (Stepper_IsAtBottom() != 0U))
        {
            earth_stack_state = EARTH_STACK_IDLE;
            UDP_Manager_SendStatus("ACT_DONE:THA_EARTH_STACK");
        }
    }
}

static void ResetYawRatePid(void)
{
    yaw_pid_integral = 0.0f;
    yaw_pid_previous_rate = 0.0f;
    yaw_pid_last_tick = 0U;
}

/* Local stair sequences own the hoverboard during their timed advances.
 * Refresh UART so the MiniPC watchdog cannot interrupt either sequence. */
static void ServiceStepperAutoDrive(uint32_t now)
{
    int16_t speed_normalized;
    uint8_t requested = Stepper_GetAutoDriveSpeed(&speed_normalized);

    if (requested != 0U)
    {
        if ((stepper_auto_drive_active == 0U) ||
            ((uint32_t)(now - stepper_auto_refresh_tick) >=
             STEPPER_AUTO_REFRESH_MS))
        {
            if (UART_Manager_SendMotion(0, speed_normalized) != HAL_OK)
            {
                (void)UART_Manager_SendMotion(0, 0);
                stepper_auto_drive_active = 0U;
                motion_active = 0U;
                watchdog_stopped = 1U;
                (void)IO_Write(IO_FAULT_LED, GPIO_PIN_SET);
                SignalAlert();
                Stepper_Abort();
                UDP_Manager_SendStatus("ACT_FAULT:AUTO_DOWN_UART");
                return;
            }
            stepper_auto_drive_active = 1U;
            stepper_auto_refresh_tick = now;
            last_motion_tick = now;
            motion_active = 1U;
            watchdog_stopped = 0U;
        }
        return;
    }

    if (stepper_auto_drive_active != 0U)
    {
        if (UART_Manager_SendMotion(0, 0) != HAL_OK)
        {
            (void)IO_Write(IO_FAULT_LED, GPIO_PIN_SET);
            SignalAlert();
            UDP_Manager_SendStatus("ACT_FAULT:AUTO_DOWN_STOP");
        }
        stepper_auto_drive_active = 0U;
        motion_active = 0U;
        watchdog_stopped = 1U;
        last_motion_tick = now;
    }
}

/* BNO08x closes the angular-rate loop; without a fresh IMU sample this
 * deliberately falls back to the MiniPC's requested angular rate. */
static int16_t ApplyYawRatePid(int16_t requested_mrad_s)
{
    int16_t measured_sensor_mrad_s;
    int16_t measured_mrad_s;
    uint32_t now = HAL_GetTick();
    float dt;
    float error;
    float correction;
    int32_t output;

    if (BNO08x_GetYawRateMradS(&measured_sensor_mrad_s) == 0U)
    {
        yaw_pid_integral = 0.0f;
        yaw_pid_last_tick = 0U;
        return requested_mrad_s;
    }

    /* Positive UART steer turns the BR right, opposite positive CCW IMU yaw. */
    measured_mrad_s = (int16_t)-measured_sensor_mrad_s;

    if (yaw_pid_last_tick == 0U)
    {
        yaw_pid_last_tick = now;
        yaw_pid_previous_rate = (float)measured_mrad_s;
        return requested_mrad_s;
    }

    dt = (float)(uint32_t)(now - yaw_pid_last_tick) * 0.001f;
    yaw_pid_last_tick = now;
    if ((dt < YAW_RATE_PID_DT_MIN) || (dt > YAW_RATE_PID_DT_MAX))
    {
        yaw_pid_integral = 0.0f;
        yaw_pid_previous_rate = (float)measured_mrad_s;
        return requested_mrad_s;
    }

    error = (float)requested_mrad_s - (float)measured_mrad_s;
    if ((requested_mrad_s == 0) && (measured_mrad_s > -25) &&
        (measured_mrad_s < 25))
    {
        yaw_pid_integral = 0.0f;
    }
    yaw_pid_integral += error * dt;
    if (yaw_pid_integral > YAW_RATE_PID_INTEGRAL_MAX)
        yaw_pid_integral = YAW_RATE_PID_INTEGRAL_MAX;
    if (yaw_pid_integral < -YAW_RATE_PID_INTEGRAL_MAX)
        yaw_pid_integral = -YAW_RATE_PID_INTEGRAL_MAX;

    correction = (YAW_RATE_PID_KP * error) +
                 (YAW_RATE_PID_KI * yaw_pid_integral) -
                 (YAW_RATE_PID_KD *
                  (((float)measured_mrad_s - yaw_pid_previous_rate) / dt));
    yaw_pid_previous_rate = (float)measured_mrad_s;
    output = (int32_t)requested_mrad_s + (int32_t)correction;
    if (output > ROBOT_ANGULAR_LIMIT_MRAD_S)
        output = ROBOT_ANGULAR_LIMIT_MRAD_S;
    if (output < -ROBOT_ANGULAR_LIMIT_MRAD_S)
        output = -ROBOT_ANGULAR_LIMIT_MRAD_S;
    return (int16_t)output;
}

static void SignalAlert(void)
{
    alert_beeping = 1U;
    beep_end_tick = HAL_GetTick() + ALERT_BEEP_MS;
    (void)IO_Write(IO_BUZZER, GPIO_PIN_SET);
}

static void SendTelemetryV1(uint32_t now, const int32_t counts[4])
{
    Robot_TelemetryV1Snapshot snapshot;
    uint8_t payload[ROBOT_V1_TELEMETRY_PAYLOAD_SIZE];
    uint16_t distance_cm;
    uint8_t stepper_mask = 0U;
    uint16_t cylinder_mask = 0U;
    uint16_t imu_yaw;

    (void)memset(&snapshot, 0, sizeof(snapshot));
    snapshot.uptime_ms = now;
    snapshot.accepted_command_seq = v1_last_sequence;
    snapshot.robot_state = (IO_Read(IO_FAULT_LED) == GPIO_PIN_SET) ? 3U :
                           ((Stepper_IsMotionActive() != 0U) ? 2U :
                           ((motion_active != 0U) ? 1U : 0U));
    snapshot.safety_flags = (uint16_t)((motion_active ? 1U : 0U) |
                              (watchdog_stopped ? 2U : 0U) |
                              ((Stepper_IsMotionActive() != 0U) ? 4U : 0U) |
                              ((IO_Read(IO_FAULT_LED) == GPIO_PIN_SET) ? 8U : 0U) |
                              ((Safety_ManagerIsMotionPermitted(&safety_manager) == 0U) ?
                               16U : 0U));
    snapshot.validity_flags = ROBOT_V1_TEL_VALID_ENCODERS |
                              ROBOT_V1_TEL_VALID_CYL_LIMITS |
                              ROBOT_V1_TEL_VALID_STEPPER_LIMITS |
                              ROBOT_V1_TEL_VALID_OBJECT_PRESENCE;
    if (v1_sequence_initialized != 0U)
    {
        snapshot.validity_flags |= ROBOT_V1_TEL_VALID_ACCEPTED_SEQ;
    }
    snapshot.encoder_counts[0] = counts[0];
    snapshot.encoder_counts[1] = counts[1];
    snapshot.encoder_counts[2] = counts[2];
    snapshot.encoder_counts[3] = counts[3];
    if (BNO08x_GetYawCentideg(&imu_yaw) != 0U)
    {
        snapshot.imu_yaw_centideg = imu_yaw;
        snapshot.validity_flags |= ROBOT_V1_TEL_VALID_IMU_YAW;
    }
    if (HCSR04_GetLatestSample(&distance_cm, now, 200U) != 0U)
    {
        snapshot.range_mm = (uint16_t)(distance_cm * 10U);
        snapshot.validity_flags |= ROBOT_V1_TEL_VALID_RANGE;
    }
    if (IO_Read(IO_EARTH_GRIP_HOME) == GPIO_PIN_SET) cylinder_mask |= (1U << 0);
    if (IO_Read(IO_EARTH_GRIP_EXTEND) == GPIO_PIN_SET) cylinder_mask |= (1U << 1);
    if (IO_Read(IO_EARTH_LIFT_HOME) == GPIO_PIN_SET) cylinder_mask |= (1U << 2);
    if (IO_Read(IO_EARTH_LIFT_EXTEND) == GPIO_PIN_SET) cylinder_mask |= (1U << 3);
    if (IO_Read(IO_SKY_GRIP_HOME) == GPIO_PIN_SET) cylinder_mask |= (1U << 4);
    if (IO_Read(IO_SKY_GRIP_EXTEND) == GPIO_PIN_SET) cylinder_mask |= (1U << 5);
    if (IO_Read(IO_SKY_LIFT_HOME) == GPIO_PIN_SET) cylinder_mask |= (1U << 6);
    if (IO_Read(IO_SKY_LIFT_EXTEND) == GPIO_PIN_SET) cylinder_mask |= (1U << 7);
    if (IO_Read(IO_MUSTIKA_GRIP_HOME) == GPIO_PIN_SET) cylinder_mask |= (1U << 8);
    if (IO_Read(IO_MUSTIKA_GRIP_EXTEND) == GPIO_PIN_SET) cylinder_mask |= (1U << 9);
    if (IO_Read(IO_MUSTIKA_LIFT_HOME) == GPIO_PIN_SET) cylinder_mask |= (1U << 10);
    if (IO_Read(IO_MUSTIKA_LIFT_EXTEND) == GPIO_PIN_SET) cylinder_mask |= (1U << 11);
    snapshot.cylinder_limit_mask = cylinder_mask;

    if (IO_Read(IO_LIFT1_TOP) == GPIO_PIN_SET) stepper_mask |= 1U;
    if (IO_Read(IO_LIFT1_BOTTOM) == GPIO_PIN_SET) stepper_mask |= 2U;
    if (IO_Read(IO_LIFT2_TOP) == GPIO_PIN_SET) stepper_mask |= 4U;
    if (IO_Read(IO_LIFT2_BOTTOM) == GPIO_PIN_SET) stepper_mask |= 8U;
    snapshot.stepper_limit_mask = stepper_mask;
    if (IO_Read(IO_EARTH_OBJECT_PRESENT) == GPIO_PIN_RESET)
        snapshot.object_presence_mask |= 1U;
    if (IO_Read(IO_SKY_OBJECT_PRESENT) == GPIO_PIN_RESET)
        snapshot.object_presence_mask |= 2U;
    if (IO_Read(IO_MUSTIKA_OBJECT_PRESENT) == GPIO_PIN_RESET)
        snapshot.object_presence_mask |= 4U;

    if (Protocol_EncodeTelemetryV1(&snapshot, payload, sizeof(payload)) == sizeof(payload))
    {
        UDP_Manager_SendV1Telemetry(payload, sizeof(payload));
    }
}

static void SendMotionStop(const char *status)
{
    encoder_watch_active = 0U;
    ClearDeferredActuators();
    Actuator_Abort();
    Stepper_Abort();
    earth_stack_state = EARTH_STACK_IDLE;
    if (UART_Manager_SendMotion(0, 0) == HAL_OK)
    {
        ResetYawRatePid();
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

/* The motion watchdog owns only the drive output. It must not abort a
 * cylinder stroke or a body-lift sequence when the MiniPC velocity stream
 * goes stale; explicit STOP/fault handling remains the full abort path. */
static void HoldWheelsOnly(const char *status)
{
    if (UART_Manager_SendMotion(0, 0) == HAL_OK)
    {
        ResetYawRatePid();
        motion_active = 0U;
        encoder_watch_active = 0U;
        watchdog_stopped = 1U;
        if (status != NULL) UDP_Manager_SendStatus(status);
    }
    else
    {
        SendMotionStop("FAULT:UART_TX");
        (void)IO_Write(IO_FAULT_LED, GPIO_PIN_SET);
        SignalAlert();
    }
}

void RobotApp_Init(void)
{
    IO_Manager_Init();
    Actuator_Init();
    Safety_ManagerInit(&safety_manager);
    safety_stop_applied = 0U;
#if SAFETY_IO_COMMISSIONED
    Safety_Inputs safety_inputs;
    safety_inputs = Safety_ReadInputs();
    /* A power cycle is the only reset path until a dedicated physical reset
     * input and its wiring are commissioned. Reset succeeds only if every
     * feedback channel is at its measured safe level. */
    (void)Safety_ManagerReset(&safety_manager, &safety_inputs, 1U);
#endif
    Encoder_Init();
    encoder_watch_active = 0U;
    encoder_fault_latched = 0U;
    Stepper_Init();
    ServoManager_Init();
    UDP_Manager_Init();
    (void)UART_Manager_SendMotion(0, 0);
    BNO08x_Init();

    last_motion_tick = HAL_GetTick();
    last_bridge_control_tick = last_motion_tick;
    next_telemetry_tick = last_motion_tick;
    next_heartbeat_tick = last_motion_tick;
    (void)IO_Write(IO_STATUS_LED1, GPIO_PIN_RESET);
    (void)IO_Write(IO_FAULT_LED, GPIO_PIN_RESET);
    (void)IO_Write(IO_BUZZER, GPIO_PIN_RESET);
    SafetyManager_Task();
}

static uint8_t QueueControlItem(const uint8_t *data,
                                uint16_t length,
                                uint8_t type,
                                uint8_t priority)
{
    ControlQueueItem *item;

    if ((data == NULL) || (length == 0U) ||
        (length > CONTROL_QUEUE_MAX_SIZE))
    {
        return 0U;
    }

    if (priority != 0U)
    {
        control_queue_head = 0U;
        control_queue_tail = 0U;
        control_queue_count = 0U;
    }
    else if (control_queue_count >= CONTROL_QUEUE_DEPTH)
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
    return QueueControlItem(data, length, CONTROL_ITEM_MOTION, 0U);
}

uint8_t RobotApp_QueueV1Control(const uint8_t *data, uint16_t length)
{
    Robot_ProtocolV1Packet packet;
    uint8_t priority;

    if ((Protocol_DecodeV1(data, length, &packet) == 0U) ||
        (packet.message_type != ROBOT_V1_MESSAGE_COMMAND) ||
        (Protocol_ValidateCommandV1(&packet) == 0U))
    {
        return 0U;
    }

    priority = (uint8_t)(packet.command_id == ROBOT_V1_CMD_STOP);
    return QueueControlItem(data, length, CONTROL_ITEM_PROTOCOL_V1, priority);
}

uint8_t RobotApp_QueueServo(const uint8_t *data, uint16_t length)
{
    return QueueControlItem(data, length, CONTROL_ITEM_SERVO, 0U);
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
    ResetYawRatePid();
    motion_active = 0U;
    watchdog_stopped = 1U;
    last_motion_tick = HAL_GetTick();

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
        Actuator_StartResult (*handler)(void);
        const char *name;
    } table[] = {
        {ROBOT_CMD_GAP_EARTH,   Actuator_GapEarth,   "GAP_EARTH"},
        {ROBOT_CMD_GAP_SKY,     Actuator_GapSky,     "GAP_SKY"},
        {ROBOT_CMD_GAP_MUSTIKA, Actuator_GapMustika, "GAP_MUSTIKA"},
        {ROBOT_CMD_THA_EARTH,   Actuator_ThaEarth,   "THA_EARTH"},
        {ROBOT_CMD_THA_SKY,     Actuator_ThaSky,     "THA_SKY"},
        {ROBOT_CMD_THA_MUSTIKA, Actuator_ThaMustika, "THA_MUSTIKA"},
        {ROBOT_CMD_THA_SKY_HIGH, Actuator_ThaSkyHigh, "THA_SKY_HIGH"},
        {ROBOT_CMD_THA_MUSTIKA_HIGH, Actuator_ThaMustikaHigh, "THA_MUSTIKA_HIGH"}
    };
    size_t i;

    if (cmd == ROBOT_CMD_HA_SKY)
    {
        Actuator_StartResult result = Actuator_HaSky();
        if (result == ACTUATOR_START_OK)
            UDP_Manager_SendStatus("ACT_BUSY:HA_SKY");
        else if (result == ACTUATOR_START_NOT_COMMISSIONED)
            UDP_Manager_SendStatus("ACT_REJECTED:NOT_COMMISSIONED");
        else if (result == ACTUATOR_START_BUSY)
            UDP_Manager_SendStatus("ACT_REJECTED:BUSY");
        else if (result == ACTUATOR_START_LATCHED_FAULT)
            UDP_Manager_SendStatus("ACT_REJECTED:FAULT_LATCHED");
        else
            UDP_Manager_SendStatus("ACT_REJECTED:LIMIT_OR_IO");
        return 1U;
    }

    if (cmd == ROBOT_CMD_THA_EARTH_STACK)
    {
        Stepper_CommandResult step_result;
        if ((Actuator_IsBusy() != 0U) || (Stepper_IsMotionActive() != 0U) ||
            (Stepper_IsFaulted() != 0U) ||
            (earth_stack_state != EARTH_STACK_IDLE))
        {
            UDP_Manager_SendStatus("COMMAND_REJECTED:BUSY");
            return 1U;
        }
        if (UART_Manager_SendMotion(0, 0) != HAL_OK)
        {
            UDP_Manager_SendStatus("ACT_FAULT:UART_TX");
            return 1U;
        }
        ResetYawRatePid();
        motion_active = 0U;
        watchdog_stopped = 1U;
        if (Stepper_IsAtTop() != 0U)
        {
            EarthStack_StartDropAtTop();
        }
        else
        {
            step_result = Stepper_RaiseEarthStack();
            if (step_result == STEPPER_COMMAND_OK)
            {
                earth_stack_state = EARTH_STACK_WAIT_TOP;
                UDP_Manager_SendStatus("ACT_BUSY:THA_EARTH_STACK");
            }
            else
            {
                UDP_Manager_SendStatus(
                    (step_result == STEPPER_COMMAND_LIMIT_FAULT) ?
                    "ACT_FAULT:LIMIT_STATE" :
                    (step_result == STEPPER_COMMAND_TIMER_FAULT) ?
                    "ACT_FAULT:STEPPER_TIMER" :
                    "COMMAND_REJECTED:EARTH_BODY_NOT_READY");
            }
        }
        return 1U;
    }

    for (i = 0U; i < (sizeof(table) / sizeof(table[0])); ++i)
    {
        if (table[i].command == cmd)
        {
            Actuator_StartResult result = table[i].handler();
            char response[64];
            if (result == ACTUATOR_START_OK)
                (void)snprintf(response, sizeof(response), "ACT_BUSY:%s", table[i].name);
            else if (result == ACTUATOR_START_BUSY)
                (void)snprintf(response, sizeof(response), "ACT_REJECTED:BUSY");
            else if (result == ACTUATOR_START_NOT_COMMISSIONED)
                (void)snprintf(response, sizeof(response), "ACT_REJECTED:NOT_COMMISSIONED");
            else if (result == ACTUATOR_START_LATCHED_FAULT)
                (void)snprintf(response, sizeof(response), "ACT_REJECTED:FAULT_LATCHED");
            else
                (void)snprintf(response, sizeof(response), "ACT_REJECTED:LIMIT_OR_IO");
            UDP_Manager_SendStatus(response);
            if ((result == ACTUATOR_START_LATCHED_FAULT) ||
                (result == ACTUATOR_START_IO_ERROR))
            {
                (void)IO_Write(IO_FAULT_LED, GPIO_PIN_SET);
                SignalAlert();
            }
            return 1U;
        }
    }

    return 0U;
}

static uint16_t ExecuteV1Command(const Robot_ProtocolV1Packet *packet)
{
    Robot_MotionV1Command command;

    if ((packet == NULL) ||
        ((packet->command_id != ROBOT_V1_CMD_STOP) &&
         (Safety_ManagerIsMotionPermitted(&safety_manager) == 0U)))
    {
        return (packet != NULL) ? ROBOT_V1_ACK_SAFETY_STOP :
                                  ROBOT_V1_ACK_BAD_VALUE;
    }

    switch (packet->command_id)
    {
        case ROBOT_V1_CMD_STOP:
            ClearDeferredActuators();
            encoder_watch_active = 0U;
            if (UART_Manager_SendMotion(0, 0) != HAL_OK)
            {
                return ROBOT_V1_ACK_INTERNAL_ERROR;
            }
            ResetYawRatePid();
            Actuator_Abort();
            Stepper_Abort();
            earth_stack_state = EARTH_STACK_IDLE;
            motion_active = 0U;
            watchdog_stopped = 1U;
            last_motion_tick = HAL_GetTick();
            return ROBOT_V1_ACK_OK;

        case ROBOT_V1_CMD_MOTION:
        {
            int16_t corrected_wz_mrad_s;
            int16_t steer;
            int16_t speed;
            if ((Protocol_ParseMotionV1(packet, &command) == 0U))
            {
                return ROBOT_V1_ACK_BAD_VALUE;
            }
            if ((encoder_fault_latched != 0U) &&
                ((command.vx_mm_s != 0) || (command.wz_mrad_s != 0)))
                return ROBOT_V1_ACK_SAFETY_STOP;
            /* The bridge's regular zero setpoint is a keepalive. During the
             * local stair advance it must not overwrite the 40 ms UART drive. */
            if ((command.vx_mm_s == 0) && (command.wz_mrad_s == 0) &&
                (stepper_auto_drive_active != 0U))
            {
                last_bridge_control_tick = HAL_GetTick();
                return ROBOT_V1_ACK_OK;
            }
            if ((command.vx_mm_s == 0) && (command.wz_mrad_s == 0))
            {
                if (UART_Manager_SendMotion(0, 0) != HAL_OK)
                    return ROBOT_V1_ACK_INTERNAL_ERROR;
                ResetYawRatePid();
                motion_active = 0U;
                encoder_watch_active = 0U;
                watchdog_stopped = 1U;
                last_motion_tick = HAL_GetTick();
                last_bridge_control_tick = last_motion_tick;
                return ROBOT_V1_ACK_OK;
            }
            if ((EarthStack_IsActive() != 0U) &&
                ((command.vx_mm_s != 0) || (command.wz_mrad_s != 0)))
            {
                return ROBOT_V1_ACK_SAFETY_STOP;
            }
            if ((Stepper_IsMotionActive() != 0U) &&
                ((command.vx_mm_s != 0) || (command.wz_mrad_s != 0)))
            {
                return ROBOT_V1_ACK_SAFETY_STOP;
            }
            corrected_wz_mrad_s = ApplyYawRatePid(command.wz_mrad_s);
            steer = (int16_t)(((int64_t)corrected_wz_mrad_s * 1000LL) /
                              ROBOT_ANGULAR_LIMIT_MRAD_S);
            speed = (int16_t)(((int64_t)command.vx_mm_s * 1000LL) /
                              ROBOT_LINEAR_LIMIT_MM_S);
            if (UART_Manager_SendMotion(steer, speed) != HAL_OK)
            {
                (void)UART_Manager_SendMotion(0, 0);
                motion_active = 0U;
                watchdog_stopped = 1U;
                (void)IO_Write(IO_FAULT_LED, GPIO_PIN_SET);
                SignalAlert();
                return ROBOT_V1_ACK_INTERNAL_ERROR;
            }
            ++motion_sequence;
            last_motion_tick = HAL_GetTick();
            motion_active = (uint8_t)((steer != 0) || (speed != 0));
            watchdog_stopped = 0U;
            if ((command.vx_mm_s >= ENCODER_WATCH_MIN_VX_MM_S) ||
                (command.vx_mm_s <= -ENCODER_WATCH_MIN_VX_MM_S) ||
                (command.wz_mrad_s >= ENCODER_WATCH_MIN_WZ_MRAD_S) ||
                (command.wz_mrad_s <= -ENCODER_WATCH_MIN_WZ_MRAD_S))
            {
                if (encoder_watch_active == 0U) EncoderWatch_Arm();
            }
            else
            {
                encoder_watch_active = 0U;
            }
            (void)IO_Write(IO_FAULT_LED, GPIO_PIN_RESET);
            return ROBOT_V1_ACK_OK;
        }

        case ROBOT_V1_CMD_SERVO_CAMERA:
        {
            uint16_t angle_cdeg = (uint16_t)packet->payload[0] |
                                  ((uint16_t)packet->payload[1] << 8);
            if ((angle_cdeg % 100U) != 0U)
            {
                return ROBOT_V1_ACK_BAD_VALUE;
            }
            return (ServoManager_SetAngle((uint8_t)(angle_cdeg / 100U)) != 0U) ?
                   ROBOT_V1_ACK_OK : ROBOT_V1_ACK_BAD_VALUE;
        }

        case ROBOT_V1_CMD_SERVO_SKY:
        {
            uint16_t angle_cdeg = (uint16_t)packet->payload[0] |
                                  ((uint16_t)packet->payload[1] << 8);
            if ((angle_cdeg % 100U) != 0U) return ROBOT_V1_ACK_BAD_VALUE;
            return (ServoManager_SetSkyAngle((uint8_t)(angle_cdeg / 100U)) != 0U) ?
                   ROBOT_V1_ACK_OK : ROBOT_V1_ACK_BAD_VALUE;
        }

        case ROBOT_V1_CMD_STEPPER_CLIMB:
        {
            if (UART_Manager_SendMotion(0, 0) != HAL_OK)
            {
                return ROBOT_V1_ACK_INTERNAL_ERROR;
            }
            motion_active = 0U;
            encoder_watch_active = 0U;
            watchdog_stopped = 1U;
            last_motion_tick = HAL_GetTick();
            Stepper_CommandResult result = Stepper_LeoCauThang();
            if (result == STEPPER_COMMAND_OK)
            {
                return ROBOT_V1_ACK_OK;
            }
            if (result == STEPPER_COMMAND_BUSY)
            {
                return ROBOT_V1_ACK_BUSY;
            }
            if (result == STEPPER_COMMAND_NOT_AT_BOTTOM)
            {
                return ROBOT_V1_ACK_BAD_STATE;
            }
            return ROBOT_V1_ACK_INTERNAL_ERROR;
        }

        case ROBOT_V1_CMD_ACTUATOR:
        {
            if (EarthStack_IsActive() != 0U) return ROBOT_V1_ACK_BUSY;
            uint16_t timeout_ms = (uint16_t)packet->payload[2] |
                                  ((uint16_t)packet->payload[3] << 8);
            Actuator_StartResult result = Actuator_MoveValve(
                packet->payload[0], packet->payload[1], timeout_ms);
            if (result == ACTUATOR_START_OK) return ROBOT_V1_ACK_OK;
            if (result == ACTUATOR_START_BUSY) return ROBOT_V1_ACK_BUSY;
            if (result == ACTUATOR_START_NOT_COMMISSIONED)
                return ROBOT_V1_ACK_UNSUPPORTED;
            if (result == ACTUATOR_START_LATCHED_FAULT)
                return ROBOT_V1_ACK_SAFETY_STOP;
            return ROBOT_V1_ACK_BAD_STATE;
        }

        case ROBOT_V1_CMD_TASK_CONTROL:
        case ROBOT_V1_CMD_TEST_MODE:
        default:
            return ROBOT_V1_ACK_UNSUPPORTED;
    }
}

static void ProcessProtocolV1Control(const ControlQueueItem *item)
{
    Robot_ProtocolV1Packet packet;
    uint8_t sequence_result;
    uint16_t result;
    uint8_t i;

    if ((Protocol_DecodeV1(item->data, item->length, &packet) == 0U) ||
        (Protocol_ValidateCommandV1(&packet) == 0U))
    {
        return;
    }

    sequence_result = Protocol_CheckSequenceV1(v1_sequence_initialized,
                                                v1_last_sequence,
                                                packet.sequence);

    /* STOP is the queue's safety-priority command. Execute it even if an
     * earlier datagram was lost, or if the STOP itself is a retransmission.
     * Never move the sequence watermark backwards for a delayed STOP. */
    if (packet.command_id == ROBOT_V1_CMD_STOP)
    {
        last_bridge_control_tick = HAL_GetTick();
        result = ExecuteV1Command(&packet);
        if ((sequence_result == ROBOT_V1_SEQUENCE_NEW) ||
            (v1_sequence_initialized == 0U))
        {
            v1_sequence_initialized = 1U;
            v1_last_sequence = packet.sequence;
        }
        v1_ack_cache[v1_ack_cache_next].sequence = packet.sequence;
        v1_ack_cache[v1_ack_cache_next].command = packet.command_id;
        v1_ack_cache[v1_ack_cache_next].result = result;
        v1_ack_cache[v1_ack_cache_next].valid = 1U;
        v1_ack_cache_next = (uint8_t)((v1_ack_cache_next + 1U) % V1_ACK_CACHE_DEPTH);
        UDP_Manager_SendV1Ack(packet.sequence, packet.command_id, result,
                              HAL_GetTick());
        return;
    }

    if (sequence_result == ROBOT_V1_SEQUENCE_DUPLICATE)
    {
        last_bridge_control_tick = HAL_GetTick();
        result = ROBOT_V1_ACK_BAD_STATE;
        for (i = 0U; i < V1_ACK_CACHE_DEPTH; ++i)
        {
            if ((v1_ack_cache[i].valid != 0U) &&
                (v1_ack_cache[i].sequence == packet.sequence))
            {
                result = (packet.command_id == v1_ack_cache[i].command) ?
                         v1_ack_cache[i].result : ROBOT_V1_ACK_BAD_STATE;
                break;
            }
        }
        UDP_Manager_SendV1Ack(packet.sequence, packet.command_id, result,
                              HAL_GetTick());
        return;
    }
    if (sequence_result == ROBOT_V1_SEQUENCE_STALE)
    {
        for (i = 0U; i < V1_ACK_CACHE_DEPTH; ++i)
        {
            if ((v1_ack_cache[i].valid != 0U) &&
                (v1_ack_cache[i].sequence == packet.sequence))
            {
                result = (packet.command_id == v1_ack_cache[i].command) ?
                         v1_ack_cache[i].result : ROBOT_V1_ACK_BAD_STATE;
                UDP_Manager_SendV1Ack(packet.sequence, packet.command_id, result,
                                      HAL_GetTick());
                return;
            }
        }
        UDP_Manager_SendV1Ack(packet.sequence, packet.command_id,
                              ROBOT_V1_ACK_BAD_STATE, HAL_GetTick());
        return;
    }

    last_bridge_control_tick = HAL_GetTick();

    /* A lost UDP datagram is not a firmware fault. Serialize direct valve
     * commands so button taps during an active cylinder stroke are retained. */
    if ((packet.command_id != ROBOT_V1_CMD_STOP) &&
        (Safety_ManagerIsMotionPermitted(&safety_manager) == 0U))
    {
        result = ROBOT_V1_ACK_SAFETY_STOP;
    }
    else if ((packet.command_id == ROBOT_V1_CMD_ACTUATOR) &&
        (EarthStack_IsActive() == 0U) &&
        ((Actuator_IsBusy() != 0U) || (deferred_actuator_count != 0U)))
    {
        result = QueueDeferredActuator(&packet) ? ROBOT_V1_ACK_OK :
                                                  ROBOT_V1_ACK_BUSY;
        if (result == ROBOT_V1_ACK_OK)
            UDP_Manager_SendStatus("ACT_QUEUED");
    }
    else
    {
        result = ExecuteV1Command(&packet);
    }
    v1_sequence_initialized = 1U;
    v1_last_sequence = packet.sequence;
    v1_ack_cache[v1_ack_cache_next].sequence = packet.sequence;
    v1_ack_cache[v1_ack_cache_next].command = packet.command_id;
    v1_ack_cache[v1_ack_cache_next].result = result;
    v1_ack_cache[v1_ack_cache_next].valid = 1U;
    v1_ack_cache_next = (uint8_t)((v1_ack_cache_next + 1U) % V1_ACK_CACHE_DEPTH);
    UDP_Manager_SendV1Ack(packet.sequence, packet.command_id, result,
                          HAL_GetTick());
}

static void ProcessControl(const ControlQueueItem *item)
{
    const uint8_t *data = item->data;
    uint16_t length = item->length;
    Robot_MotionCommand command;
    Robot_TextCommand text_command;
    char response[48];

    if (item->type == CONTROL_ITEM_PROTOCOL_V1)
    {
        ProcessProtocolV1Control(item);
        return;
    }

    if (item->type == CONTROL_ITEM_SERVO)
    {
        uint8_t angle_deg;
        if (Safety_ManagerIsMotionPermitted(&safety_manager) == 0U)
        {
            UDP_Manager_SendStatus("SERVO_REJECTED:SAFETY_INTERLOCK");
            return;
        }
        if (EarthStack_IsActive() != 0U)
        {
            UDP_Manager_SendStatus("COMMAND_REJECTED:EARTH_STACK_ACTIVE");
            return;
        }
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

    if (Safety_ManagerIsMotionPermitted(&safety_manager) == 0U)
    {
        UDP_Manager_SendStatus("COMMAND_REJECTED:SAFETY_INTERLOCK");
        return;
    }

    if (EarthStack_IsActive() != 0U)
    {
        UDP_Manager_SendStatus("COMMAND_REJECTED:EARTH_STACK_ACTIVE");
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

    if (text_command == ROBOT_CMD_HA_THAN)
    {
        HandleStepperClimb(Stepper_HaThan, "ACT_BUSY:HA_THAN");
        return;
    }

    if (text_command == ROBOT_CMD_NANG_TRUOC)
    {
        HandleStepperClimb(Stepper_NangTruoc, "ACT_BUSY:NANG_TRUOC");
        return;
    }

    if (text_command == ROBOT_CMD_NANG_SAU)
    {
        HandleStepperClimb(Stepper_NangSau, "ACT_BUSY:NANG_SAU");
        return;
    }

    if (text_command == ROBOT_CMD_HA_TRUOC)
    {
        HandleStepperClimb(Stepper_HaTruoc, "ACT_BUSY:HA_TRUOC");
        return;
    }

    if (text_command == ROBOT_CMD_HA_SAU)
    {
        HandleStepperClimb(Stepper_HaSau, "ACT_BUSY:HA_SAU");
        return;
    }

    if (text_command == ROBOT_CMD_XUONG)
    {
        HandleStepperClimb(Stepper_Xuong, "ACT_BUSY:XUONG");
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
        int16_t corrected_wz_mrad_s = ApplyYawRatePid(command.angular_mrad_s);
        int16_t steer = (int16_t)(((int32_t)corrected_wz_mrad_s * 1000) /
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

        motion_active = (uint8_t)((steer != 0) || (speed != 0));
    }

    ++motion_sequence;
    last_motion_tick = HAL_GetTick();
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

    SafetyManager_Task();

    if (control_queue_count > 0U)
    {
        ControlQueueItem *item = &control_queue[control_queue_tail];
        ProcessControl(item);
        control_queue_tail = (uint8_t)((control_queue_tail + 1U) % CONTROL_QUEUE_DEPTH);
        --control_queue_count;
        now = HAL_GetTick();
    }

    BNO08x_Task();
    Encoder_Update();
    EncoderWatch_Task(now);
    Stepper_Task();
    EarthStack_Service();
    ServiceStepperAutoDrive(now);
    Actuator_Task();
    BridgeControlWatchdog_Task(HAL_GetTick());
    ServiceDeferredActuator();
    {
        const char *actuator_status = Actuator_TakeStatus();
        if (actuator_status != NULL)
        {
            if (strcmp(actuator_status, "ACT_DONE:THA_EARTH") == 0)
            {
                if (earth_stack_state == EARTH_STACK_WAIT_DROP)
                {
                    UDP_Manager_SendStatus("ACT_STEP:EARTH_RELEASED_BODY_LOWERING");
                    EarthStack_StartLowering("ACT_FAULT:EARTH_BODY_LOWER");
                }
                else
                {
                    UDP_Manager_SendStatus(actuator_status);
                }
            }
            else
            {
                if ((earth_stack_state == EARTH_STACK_WAIT_DROP) &&
                    (strncmp(actuator_status, "ACT_FAULT:", 10U) == 0))
                {
                    earth_stack_state = EARTH_STACK_FAULT;
                }
                UDP_Manager_SendStatus(actuator_status);
            }
        }
    }

    if ((motion_active != 0U) &&
        ((uint32_t)(now - last_motion_tick) >= MOTION_TIMEOUT_MS) &&
        (watchdog_stopped == 0U))
    {
        HoldWheelsOnly("MOTION_TIMEOUT:WHEELS_HELD");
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
        SendTelemetryV1(now, counts);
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
