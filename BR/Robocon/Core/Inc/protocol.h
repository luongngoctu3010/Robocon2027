#ifndef ROBOT_PROTOCOL_H
#define ROBOT_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>

#define ROBOT_CONTROL_PACKET_SIZE 8U
#define ROBOT_COMMAND_START       0xABCDU
#define ROBOT_LINEAR_LIMIT_MM_S   600
#define ROBOT_ANGULAR_LIMIT_MRAD_S 1500

#define ROBOT_PROTOCOL_V1_HEADER_SIZE 12U
#define ROBOT_PROTOCOL_V1_CRC_SIZE     2U
#define ROBOT_PROTOCOL_V1_MAX_PACKET 128U
#define ROBOT_PROTOCOL_V1_VERSION     1U
#define ROBOT_PROTOCOL_V1_MAX_PAYLOAD (ROBOT_PROTOCOL_V1_MAX_PACKET - ROBOT_PROTOCOL_V1_HEADER_SIZE - ROBOT_PROTOCOL_V1_CRC_SIZE)

#define ROBOT_V1_MESSAGE_COMMAND   1U
#define ROBOT_V1_MESSAGE_TELEMETRY 2U
#define ROBOT_V1_MESSAGE_ACK       3U
#define ROBOT_V1_MESSAGE_FAULT    4U

typedef enum
{
    ROBOT_V1_ACK_OK = 0U,
    ROBOT_V1_ACK_BUSY = 1U,
    ROBOT_V1_ACK_BAD_VALUE = 2U,
    ROBOT_V1_ACK_BAD_STATE = 3U,
    ROBOT_V1_ACK_UNSUPPORTED = 4U,
    ROBOT_V1_ACK_SAFETY_STOP = 5U,
    ROBOT_V1_ACK_INTERNAL_ERROR = 6U
} Robot_ProtocolV1AckResult;

typedef enum
{
    ROBOT_V1_SEQUENCE_STALE = 0U,
    ROBOT_V1_SEQUENCE_NEW = 1U,
    ROBOT_V1_SEQUENCE_DUPLICATE = 2U
} Robot_ProtocolV1SequenceResult;

#define ROBOT_V1_FAULT_SEQUENCE_GAP 1U
#define ROBOT_V1_FAULT_SOURCE_PROTOCOL 1U
#define ROBOT_V1_FAULT_ENCODER_STALL 2U
#define ROBOT_V1_FAULT_SOURCE_DRIVE 2U
#define ROBOT_V1_FAULT_BRIDGE_TIMEOUT 3U
#define ROBOT_V1_FAULT_SOURCE_LINK 3U
#define ROBOT_V1_FAULT_SAFETY_INTERLOCK 4U
#define ROBOT_V1_FAULT_SOURCE_SAFETY 4U

#define ROBOT_V1_TELEMETRY_PAYLOAD_SIZE 49U
#define ROBOT_V1_TEL_VALID_BODY_VELOCITY (1U << 0)
#define ROBOT_V1_TEL_VALID_ENCODERS      (1U << 1)
#define ROBOT_V1_TEL_VALID_RANGE         (1U << 2)
#define ROBOT_V1_TEL_VALID_IMU_YAW       (1U << 3)
#define ROBOT_V1_TEL_VALID_CYL_LIMITS    (1U << 4)
#define ROBOT_V1_TEL_VALID_STEPPER_LIMITS (1U << 5)
#define ROBOT_V1_TEL_VALID_ACCEPTED_SEQ  (1U << 6)
#define ROBOT_V1_TEL_VALID_OBJECT_PRESENCE (1U << 7)

typedef struct
{
    uint32_t uptime_ms;
    uint32_t accepted_command_seq;
    uint16_t robot_state;
    uint16_t safety_flags;
    uint16_t validity_flags;
    int32_t body_velocity[3];
    int32_t encoder_counts[4];
    uint16_t range_mm;
    uint16_t imu_yaw_centideg;
    uint16_t cylinder_limit_mask;
    uint8_t stepper_limit_mask;
    /* bit 0 Earth, bit 1 Sky, bit 2 Mustika; packed into spare cylinder-mask bits. */
    uint8_t object_presence_mask;
} Robot_TelemetryV1Snapshot;

size_t Protocol_EncodeTelemetryV1(const Robot_TelemetryV1Snapshot *snapshot,
                                  uint8_t *output,
                                  size_t capacity);

typedef enum
{
    ROBOT_V1_CMD_STOP = 1U,
    ROBOT_V1_CMD_MOTION = 2U,
    ROBOT_V1_CMD_SERVO_CAMERA = 3U,
    ROBOT_V1_CMD_SERVO_SKY = 4U,
    ROBOT_V1_CMD_STEPPER_CLIMB = 5U,
    ROBOT_V1_CMD_ACTUATOR = 6U,
    ROBOT_V1_CMD_TASK_CONTROL = 7U,
    ROBOT_V1_CMD_TEST_MODE = 8U
} Robot_ProtocolV1CommandId;

typedef struct
{
    int16_t angular_mrad_s;
    int16_t linear_mm_s;
} Robot_MotionCommand;

typedef struct
{
    uint8_t message_type;
    uint16_t sequence;
    uint16_t command_id;
    uint16_t payload_length;
    uint8_t payload[ROBOT_PROTOCOL_V1_MAX_PAYLOAD];
} Robot_ProtocolV1Packet;

typedef struct
{
    int32_t vx_mm_s;
    int32_t vy_mm_s;
    int32_t wz_mrad_s;
} Robot_MotionV1Command;

/* Version 1 framing validator. Legacy command parsers remain available until
 * the MiniPC and STM32 switch protocols together. */
uint8_t Protocol_ValidateV1(const uint8_t *data, size_t length);
uint8_t Protocol_DecodeV1(const uint8_t *data,
                          size_t length,
                          Robot_ProtocolV1Packet *packet);
size_t Protocol_EncodeV1(const Robot_ProtocolV1Packet *packet,
                         uint8_t *output,
                         size_t capacity);
uint8_t Protocol_ValidateCommandV1(const Robot_ProtocolV1Packet *packet);
uint8_t Protocol_CheckSequenceV1(uint8_t initialized,
                                uint16_t previous_sequence,
                                uint16_t candidate_sequence);
uint8_t Protocol_ParseMotionV1(const Robot_ProtocolV1Packet *packet,
                               Robot_MotionV1Command *motion);

typedef enum
{
    ROBOT_CMD_NONE = 0,
    ROBOT_CMD_STOP,
    ROBOT_CMD_LEO,
    ROBOT_CMD_LEO_CAU_THANG,
    ROBOT_CMD_NANG_THAN,
    ROBOT_CMD_HA_THAN,
    ROBOT_CMD_GAP_EARTH,
    ROBOT_CMD_GAP_SKY,
    ROBOT_CMD_GAP_MUSTIKA,
    ROBOT_CMD_THA_EARTH,
    ROBOT_CMD_THA_EARTH_STACK,
    ROBOT_CMD_THA_SKY,
    ROBOT_CMD_THA_MUSTIKA,
    ROBOT_CMD_THA_SKY_HIGH,
    ROBOT_CMD_THA_MUSTIKA_HIGH,
    ROBOT_CMD_HA_SKY,
    ROBOT_CMD_NANG_TRUOC,
    ROBOT_CMD_NANG_SAU,
    ROBOT_CMD_HA_TRUOC,
    ROBOT_CMD_HA_SAU,
    ROBOT_CMD_XUONG,
    ROBOT_CMD_UNSUPPORTED_ACTION
} Robot_TextCommand;

/* Little-endian packet: start 0xABCD, angular rate in mrad/s, linear speed
 * in mm/s, and uint16 additive checksum. */
uint8_t Protocol_ParseMotion(const uint8_t *data,
                             size_t length,
                             Robot_MotionCommand *command);
uint8_t Protocol_ParseServoAngle(const uint8_t *data,
                                 size_t length,
                                 uint8_t *angle_deg);
Robot_TextCommand Protocol_ParseTextCommand(const uint8_t *data, size_t length);

#endif
