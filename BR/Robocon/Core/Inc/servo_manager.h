#ifndef SERVO_MANAGER_H
#define SERVO_MANAGER_H

#include <stdint.h>

void ServoManager_Init(void);
uint8_t ServoManager_SetAngle(uint8_t angle_deg);

#endif
