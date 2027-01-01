#ifndef ROBOT_PROTOCOL_H
#define ROBOT_PROTOCOL_H

#include <stdint.h>

#define ROBOT_COMMAND_START        0xABCDU
#define ROBOT_LINEAR_LIMIT_MM_S    600
#define ROBOT_ANGULAR_LIMIT_MRAD_S 1500

typedef struct
{
    int16_t angular_mrad_s;
    int16_t linear_mm_s;
} Robot_MotionCommand;

/* Bench-only 8-byte little-endian motion packet with additive checksum. */
uint8_t Protocol_ParseMotion(const uint8_t *data,
                             uint16_t length,
                             Robot_MotionCommand *command);

#endif
