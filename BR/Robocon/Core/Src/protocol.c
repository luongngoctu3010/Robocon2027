#include "protocol.h"
#include <string.h>

static uint16_t ReadLE16(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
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
        {"GAP_EARTH", ROBOT_CMD_GAP_EARTH},
        {"GAP_SKY", ROBOT_CMD_GAP_SKY},
        {"GAP_MUSTIKA", ROBOT_CMD_GAP_MUSTIKA},
        {"THA_EARTH", ROBOT_CMD_THA_EARTH},
        {"THA_SKY", ROBOT_CMD_THA_SKY},
        {"THA_MUSTIKA", ROBOT_CMD_THA_MUSTIKA},
        {"XUONG", ROBOT_CMD_UNSUPPORTED_ACTION},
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
