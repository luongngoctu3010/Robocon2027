#ifndef ROBOT_STEPPER_H
#define ROBOT_STEPPER_H

#include <stdint.h>

typedef enum
{
    STEPPER_COMMAND_OK = 0,
    STEPPER_COMMAND_BUSY,
    STEPPER_COMMAND_NOT_AT_BOTTOM,
    STEPPER_COMMAND_LIMIT_FAULT,
    STEPPER_COMMAND_TIMER_FAULT
} Stepper_CommandResult;

void Stepper_Init(void);
void Stepper_Task(void);
void Stepper_Abort(void);
Stepper_CommandResult Stepper_StartClimb(void);
Stepper_CommandResult Stepper_NangThan(void);
Stepper_CommandResult Stepper_LeoCauThang(void);
uint8_t Stepper_IsMotionActive(void);

#endif
