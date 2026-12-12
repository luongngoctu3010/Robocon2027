#include "protocol.h"
#include <string.h>

static uint16_t ReadLE16(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

static void WriteLE16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
}

static void WriteLE32(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
    data[2] = (uint8_t)(value >> 16);
    data[3] = (uint8_t)(value >> 24);
}

size_t Protocol_EncodeTelemetryV1(const Robot_TelemetryV1Snapshot *snapshot,
                                  uint8_t *output,
                                  size_t capacity)
{
    uint16_t validity;
    uint32_t i;

    if ((snapshot == NULL) || (output == NULL) ||
        (capacity < ROBOT_V1_TELEMETRY_PAYLOAD_SIZE) ||
        (snapshot->robot_state > 3U) ||
        ((snapshot->cylinder_limit_mask & 0xF000U) != 0U) ||
        ((snapshot->stepper_limit_mask & 0xF0U) != 0U) ||
        ((snapshot->object_presence_mask & 0xF8U) != 0U))
    {
        return 0U;
    }

    validity = (uint16_t)(snapshot->validity_flags & 0x00FFU);
    memset(output, 0, ROBOT_V1_TELEMETRY_PAYLOAD_SIZE);
    WriteLE32(&output[0], snapshot->uptime_ms);
    if ((validity & ROBOT_V1_TEL_VALID_ACCEPTED_SEQ) != 0U)
    {
        WriteLE32(&output[4], snapshot->accepted_command_seq);
    }
    WriteLE16(&output[8], snapshot->robot_state);
    WriteLE16(&output[10], snapshot->safety_flags);
    WriteLE16(&output[12], validity);
    if ((validity & ROBOT_V1_TEL_VALID_BODY_VELOCITY) != 0U)
    {
        for (i = 0U; i < 3U; ++i)
        {
            WriteLE32(&output[14U + (i * 4U)], (uint32_t)snapshot->body_velocity[i]);
        }
    }
    if ((validity & ROBOT_V1_TEL_VALID_ENCODERS) != 0U)
    {
        for (i = 0U; i < 4U; ++i)
        {
            WriteLE32(&output[26U + (i * 4U)], (uint32_t)snapshot->encoder_counts[i]);
        }
    }
    if ((validity & ROBOT_V1_TEL_VALID_RANGE) != 0U)
    {
        WriteLE16(&output[42], snapshot->range_mm);
    }
    if ((validity & ROBOT_V1_TEL_VALID_IMU_YAW) != 0U)
    {
        WriteLE16(&output[44], snapshot->imu_yaw_centideg);
    }
    if ((validity & ROBOT_V1_TEL_VALID_CYL_LIMITS) != 0U)
    {
        uint16_t packed_limits = (uint16_t)(snapshot->cylinder_limit_mask & 0x0FFFU);
        if ((validity & ROBOT_V1_TEL_VALID_OBJECT_PRESENCE) != 0U)
        {
            packed_limits |= (uint16_t)((uint16_t)snapshot->object_presence_mask << 12);
        }
        WriteLE16(&output[46], packed_limits);
    }
    if ((validity & ROBOT_V1_TEL_VALID_STEPPER_LIMITS) != 0U)
    {
        output[48] = snapshot->stepper_limit_mask;
    }
    return ROBOT_V1_TELEMETRY_PAYLOAD_SIZE;
}

static uint32_t ReadLE32(const uint8_t *data)
{
    return (uint32_t)data[0] |
           ((uint32_t)data[1] << 8) |
           ((uint32_t)data[2] << 16) |
           ((uint32_t)data[3] << 24);
}

static int32_t ReadLEI32(const uint8_t *data)
{
    uint32_t raw = ReadLE32(data);
    int64_t signed_value = (raw <= 0x7FFFFFFFU) ?
                           (int64_t)raw :
                           ((int64_t)raw - 0x100000000LL);
    return (int32_t)signed_value;
}

static uint16_t Protocol_Crc16CcittFalse(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFFU;
    size_t i;
    uint8_t bit;

    for (i = 0U; i < length; ++i)
    {
        crc ^= (uint16_t)data[i] << 8;
        for (bit = 0U; bit < 8U; ++bit)
        {
            crc = (crc & 0x8000U) ?
                  (uint16_t)((crc << 1) ^ 0x1021U) :
                  (uint16_t)(crc << 1);
        }
    }

    return crc;
}

uint8_t Protocol_ValidateV1(const uint8_t *data, size_t length)
{
    uint16_t payload_length;
    uint16_t expected_crc;
    size_t crc_offset;

    if ((data == NULL) || (length < (ROBOT_PROTOCOL_V1_HEADER_SIZE + ROBOT_PROTOCOL_V1_CRC_SIZE)) ||
        (length > ROBOT_PROTOCOL_V1_MAX_PACKET))
    {
        return 0U;
    }

    payload_length = ReadLE16(&data[8]);
    if ((data[0] != 'B') || (data[1] != 'R') ||
        (data[2] != ROBOT_PROTOCOL_V1_VERSION) ||
        (data[3] < 1U) || (data[3] > 4U) ||
        (ReadLE16(&data[10]) != 0U) ||
        (length != (ROBOT_PROTOCOL_V1_HEADER_SIZE + payload_length + ROBOT_PROTOCOL_V1_CRC_SIZE)))
    {
        return 0U;
    }

    crc_offset = ROBOT_PROTOCOL_V1_HEADER_SIZE + payload_length;
    expected_crc = Protocol_Crc16CcittFalse(data, crc_offset);
    if (ReadLE16(&data[crc_offset]) != expected_crc)
    {
        return 0U;
    }

    if (((data[3] == ROBOT_V1_MESSAGE_ACK) && (payload_length != 8U)) ||
        ((data[3] == ROBOT_V1_MESSAGE_FAULT) && (payload_length != 10U)) ||
        ((data[3] == ROBOT_V1_MESSAGE_TELEMETRY) &&
         (payload_length != ROBOT_V1_TELEMETRY_PAYLOAD_SIZE)))
    {
        return 0U;
    }

    return 1U;
}

uint8_t Protocol_DecodeV1(const uint8_t *data,
                          size_t length,
                          Robot_ProtocolV1Packet *packet)
{
    uint16_t payload_length;

    if ((packet == NULL) || (Protocol_ValidateV1(data, length) == 0U))
    {
        return 0U;
    }

    payload_length = ReadLE16(&data[8]);
    packet->message_type = data[3];
    packet->sequence = ReadLE16(&data[4]);
    packet->command_id = ReadLE16(&data[6]);
    packet->payload_length = payload_length;
    if (payload_length > 0U)
    {
        memcpy(packet->payload, &data[ROBOT_PROTOCOL_V1_HEADER_SIZE],
               payload_length);
    }

    return 1U;
}

size_t Protocol_EncodeV1(const Robot_ProtocolV1Packet *packet,
                         uint8_t *output,
                         size_t capacity)
{
    size_t total_length;
    size_t crc_offset;
    uint16_t crc;

    if ((packet == NULL) || (output == NULL) ||
        (packet->message_type < 1U) || (packet->message_type > 4U) ||
        (packet->payload_length > ROBOT_PROTOCOL_V1_MAX_PAYLOAD) ||
        ((packet->message_type == ROBOT_V1_MESSAGE_ACK) &&
         (packet->payload_length != 8U)) ||
        ((packet->message_type == ROBOT_V1_MESSAGE_FAULT) &&
         (packet->payload_length != 10U)) ||
        ((packet->message_type == ROBOT_V1_MESSAGE_COMMAND) &&
         (Protocol_ValidateCommandV1(packet) == 0U)))
    {
        return 0U;
    }

    total_length = ROBOT_PROTOCOL_V1_HEADER_SIZE + packet->payload_length +
                   ROBOT_PROTOCOL_V1_CRC_SIZE;
    if ((capacity < total_length) || (total_length > ROBOT_PROTOCOL_V1_MAX_PACKET))
    {
        return 0U;
    }

    output[0] = 'B';
    output[1] = 'R';
    output[2] = ROBOT_PROTOCOL_V1_VERSION;
    output[3] = packet->message_type;
    WriteLE16(&output[4], packet->sequence);
    WriteLE16(&output[6], packet->command_id);
    WriteLE16(&output[8], packet->payload_length);
    WriteLE16(&output[10], 0U);

    if (packet->payload_length > 0U)
    {
        memcpy(&output[ROBOT_PROTOCOL_V1_HEADER_SIZE], packet->payload,
               packet->payload_length);
    }

    crc_offset = ROBOT_PROTOCOL_V1_HEADER_SIZE + packet->payload_length;
    crc = Protocol_Crc16CcittFalse(output, crc_offset);
    WriteLE16(&output[crc_offset], crc);
    return total_length;
}

uint8_t Protocol_ValidateCommandV1(const Robot_ProtocolV1Packet *packet)
{
    uint16_t timeout_ms;
    int32_t vx_mm_s;
    int32_t vy_mm_s;
    int32_t wz_mrad_s;

    if ((packet == NULL) ||
        (packet->message_type != ROBOT_V1_MESSAGE_COMMAND) ||
        (packet->command_id == 0U))
    {
        return 0U;
    }

    switch (packet->command_id)
    {
        case ROBOT_V1_CMD_STOP:
        case ROBOT_V1_CMD_STEPPER_CLIMB:
            return (uint8_t)(packet->payload_length == 0U);

        case ROBOT_V1_CMD_MOTION:
            if (packet->payload_length != 12U)
            {
                return 0U;
            }
            vx_mm_s = ReadLEI32(&packet->payload[0]);
            vy_mm_s = ReadLEI32(&packet->payload[4]);
            wz_mrad_s = ReadLEI32(&packet->payload[8]);
            return (uint8_t)((vx_mm_s >= -ROBOT_LINEAR_LIMIT_MM_S) &&
                             (vx_mm_s <= ROBOT_LINEAR_LIMIT_MM_S) &&
                             (vy_mm_s == 0) &&
                             (wz_mrad_s >= -ROBOT_ANGULAR_LIMIT_MRAD_S) &&
                             (wz_mrad_s <= ROBOT_ANGULAR_LIMIT_MRAD_S));

        case ROBOT_V1_CMD_SERVO_CAMERA:
        case ROBOT_V1_CMD_SERVO_SKY:
            return (uint8_t)((packet->payload_length == 2U) &&
                             (ReadLE16(packet->payload) <= 18000U));

        case ROBOT_V1_CMD_ACTUATOR:
            if ((packet->payload_length != 4U) ||
                (packet->payload[0] < 1U) || (packet->payload[0] > 6U) ||
                (packet->payload[1] < 1U) || (packet->payload[1] > 2U))
            {
                return 0U;
            }
            timeout_ms = ReadLE16(&packet->payload[2]);
            return (uint8_t)(timeout_ms > 0U);

        case ROBOT_V1_CMD_TASK_CONTROL:
            return (uint8_t)((packet->payload_length == 2U) &&
                             (packet->payload[0] >= 1U) &&
                             (packet->payload[0] <= 4U));

        case ROBOT_V1_CMD_TEST_MODE:
            return (uint8_t)((packet->payload_length == 1U) &&
                             (packet->payload[0] <= 1U));

        default:
            return 0U;
    }
}

uint8_t Protocol_CheckSequenceV1(uint8_t initialized,
                                uint16_t previous_sequence,
                                uint16_t candidate_sequence)
{
    uint16_t delta;

    if (initialized == 0U)
    {
        return ROBOT_V1_SEQUENCE_NEW;
    }

    delta = (uint16_t)(candidate_sequence - previous_sequence);
    if (delta == 0U)
    {
        return ROBOT_V1_SEQUENCE_DUPLICATE;
    }

    return (uint8_t)((delta < 0x8000U) ? ROBOT_V1_SEQUENCE_NEW :
                                          ROBOT_V1_SEQUENCE_STALE);
}

uint8_t Protocol_ParseMotionV1(const Robot_ProtocolV1Packet *packet,
                               Robot_MotionV1Command *motion)
{
    Robot_MotionV1Command parsed;

    if ((motion == NULL) || (Protocol_ValidateCommandV1(packet) == 0U) ||
        (packet->command_id != ROBOT_V1_CMD_MOTION))
    {
        return 0U;
    }

    parsed.vx_mm_s = ReadLEI32(&packet->payload[0]);
    parsed.vy_mm_s = ReadLEI32(&packet->payload[4]);
    parsed.wz_mrad_s = ReadLEI32(&packet->payload[8]);

    if ((parsed.vx_mm_s < -ROBOT_LINEAR_LIMIT_MM_S) ||
        (parsed.vx_mm_s > ROBOT_LINEAR_LIMIT_MM_S) ||
        (parsed.vy_mm_s != 0) ||
        (parsed.wz_mrad_s < -ROBOT_ANGULAR_LIMIT_MRAD_S) ||
        (parsed.wz_mrad_s > ROBOT_ANGULAR_LIMIT_MRAD_S))
    {
        return 0U;
    }

    *motion = parsed;
    return 1U;
}

uint8_t Protocol_ParseMotion(const uint8_t *data,
                             size_t length,
                             Robot_MotionCommand *command)
{
    uint16_t start;
    int16_t angular;
    int16_t linear;
    uint16_t checksum;
    uint16_t expected;

    if ((data == NULL) || (command == NULL) ||
        (length != ROBOT_CONTROL_PACKET_SIZE))
    {
        return 0U;
    }

    start = ReadLE16(&data[0]);
    angular = (int16_t)ReadLE16(&data[2]);
    linear = (int16_t)ReadLE16(&data[4]);
    checksum = ReadLE16(&data[6]);
    expected = (uint16_t)(start + (uint16_t)angular + (uint16_t)linear);

    if ((start != ROBOT_COMMAND_START) || (checksum != expected) ||
        (angular < -ROBOT_ANGULAR_LIMIT_MRAD_S) ||
        (angular > ROBOT_ANGULAR_LIMIT_MRAD_S) ||
        (linear < -ROBOT_LINEAR_LIMIT_MM_S) ||
        (linear > ROBOT_LINEAR_LIMIT_MM_S))
    {
        return 0U;
    }

    command->angular_mrad_s = angular;
    command->linear_mm_s = linear;
    return 1U;
}

uint8_t Protocol_ParseServoAngle(const uint8_t *data,
                                 size_t length,
                                 uint8_t *angle_deg)
{
    uint8_t checksum;

    if ((data == NULL) || (angle_deg == NULL) || (length != 4U))
    {
        return 0U;
    }

    checksum = (uint8_t)(data[0] + data[1] + data[2]);
    if ((data[0] != 0x53U) || (data[1] != 0x56U) ||
        (data[2] > 180U) || (data[3] != checksum))
    {
        return 0U;
    }

    *angle_deg = data[2];
    return 1U;
}

Robot_TextCommand Protocol_ParseTextCommand(const uint8_t *data, size_t length)
{
    static const struct
    {
        const char *text;
        Robot_TextCommand command;
    } table[] = {
        {"STOP", ROBOT_CMD_STOP},
        {"LEO", ROBOT_CMD_LEO},
        {"LEO_CAU_THANG", ROBOT_CMD_LEO_CAU_THANG},
        {"NANG_THAN", ROBOT_CMD_NANG_THAN},
        {"HA_THAN", ROBOT_CMD_HA_THAN},
        {"GAP_EARTH", ROBOT_CMD_GAP_EARTH},
        {"GAP_SKY", ROBOT_CMD_GAP_SKY},
        {"GAP_MUSTIKA", ROBOT_CMD_GAP_MUSTIKA},
        {"THA_EARTH", ROBOT_CMD_THA_EARTH},
        {"THA_EARTH_STACK", ROBOT_CMD_THA_EARTH_STACK},
        {"THA_SKY", ROBOT_CMD_THA_SKY},
        {"THA_MUSTIKA", ROBOT_CMD_THA_MUSTIKA},
        {"THA_SKY_HIGH", ROBOT_CMD_THA_SKY_HIGH},
        {"THA_MUSTIKA_HIGH", ROBOT_CMD_THA_MUSTIKA_HIGH},
        {"HA_SKY", ROBOT_CMD_HA_SKY},
        {"NANG_TRUOC", ROBOT_CMD_NANG_TRUOC},
        {"NANG_SAU", ROBOT_CMD_NANG_SAU},
        {"HA_TRUOC", ROBOT_CMD_HA_TRUOC},
        {"HA_SAU", ROBOT_CMD_HA_SAU},
        {"XUONG", ROBOT_CMD_XUONG},
        {"AUTO_DOWN_ARM", ROBOT_CMD_UNSUPPORTED_ACTION},
        {"AUTO_DOWN_DISARM", ROBOT_CMD_UNSUPPORTED_ACTION}
    };
    size_t i;

    if ((data == NULL) || (length == 0U) || (length > 32U))
    {
        return ROBOT_CMD_NONE;
    }

    while ((length > 0U) && ((data[length - 1U] == '\r') ||
                              (data[length - 1U] == '\n') ||
                              (data[length - 1U] == 0U)))
    {
        --length;
    }

    for (i = 0U; i < (sizeof(table) / sizeof(table[0])); ++i)
    {
        if ((strlen(table[i].text) == length) &&
            (memcmp(data, table[i].text, length) == 0))
        {
            return table[i].command;
        }
    }

    return ROBOT_CMD_NONE;
}
