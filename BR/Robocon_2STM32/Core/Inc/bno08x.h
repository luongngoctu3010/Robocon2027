#ifndef ROBOT_BNO08X_H
#define ROBOT_BNO08X_H

#include <stdint.h>

void BNO08x_Init(void);
void BNO08x_Task(void);
void BNO08x_NotifyInterrupt(void);
uint8_t BNO08x_GetYawCentideg(uint16_t *yaw_centideg);
uint8_t BNO08x_GetYawRateMradS(int16_t *yaw_rate_mrad_s);
uint8_t BNO08x_IsReady(void);

#endif
