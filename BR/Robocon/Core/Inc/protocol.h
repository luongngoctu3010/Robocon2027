#ifndef ROBOT_PROTOCOL_H
#define ROBOT_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>

#define ROBOT_CONTROL_PACKET_SIZE 8U
#define ROBOT_COMMAND_START       0xABCDU
#define ROBOT_LINEAR_LIMIT_MM_S   600
#define ROBOT_ANGULAR_LIMIT_MRAD_S 1500

typedef struct
{
    int16_t angular_mrad_s;
    int16_t linear_mm_s;
} Robot_MotionCommand;

typedef enum
{
    ROBOT_CMD_NONE = 0,
    ROBOT_CMD_STOP,
    ROBOT_CMD_LEO,
    ROBOT_CMD_LEO_CAU_THANG,
    ROBOT_CMD_NANG_THAN,
    ROBOT_CMD_GAP_EARTH,
    ROBOT_CMD_GAP_SKY,
    ROBOT_CMD_GAP_MUSTIKA,
    ROBOT_CMD_THA_EARTH,
    ROBOT_CMD_THA_SKY,
    ROBOT_CMD_THA_MUSTIKA,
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
