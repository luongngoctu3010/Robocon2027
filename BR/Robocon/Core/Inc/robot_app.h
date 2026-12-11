#ifndef ROBOT_APP_H
#define ROBOT_APP_H

#include <stdint.h>

void RobotApp_Init(void);
void RobotApp_Task(void);
uint8_t RobotApp_QueueControl(const uint8_t *data, uint16_t length);
uint8_t RobotApp_QueueV1Control(const uint8_t *data, uint16_t length);
uint8_t RobotApp_QueueServo(const uint8_t *data, uint16_t length);

#endif
