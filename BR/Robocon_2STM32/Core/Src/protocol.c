#include "protocol.h"
#include <stddef.h>

static uint16_t ReadLE16(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

uint8_t Protocol_ParseMotion(const uint8_t *data,
                             uint16_t length,
                             Robot_MotionCommand *command)
{
    uint16_t start;
    uint16_t checksum;
    int16_t angular;
    int16_t linear;

    if ((data == NULL) || (command == NULL) || (length != 8U))
    {
        return 0U;
    }

    start = ReadLE16(data);
    angular = (int16_t)ReadLE16(&data[2]);
    linear = (int16_t)ReadLE16(&data[4]);
    checksum = ReadLE16(&data[6]);
    if ((start != ROBOT_COMMAND_START) ||
        (checksum != (uint16_t)(start + (uint16_t)angular + (uint16_t)linear)) ||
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
