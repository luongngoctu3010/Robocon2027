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
Stepper_CommandResult Stepper_RaiseEarthStack(void);
Stepper_CommandResult Stepper_HaThan(void);
Stepper_CommandResult Stepper_LeoCauThang(void);
Stepper_CommandResult Stepper_NangTruoc(void);
Stepper_CommandResult Stepper_NangSau(void);
Stepper_CommandResult Stepper_HaTruoc(void);
Stepper_CommandResult Stepper_HaSau(void);
Stepper_CommandResult Stepper_Xuong(void);
uint8_t Stepper_IsMotionActive(void);
uint8_t Stepper_GetAutoDriveSpeed(int16_t *speed_normalized);
uint8_t Stepper_IsAtTop(void);
uint8_t Stepper_IsAtBottom(void);
uint8_t Stepper_IsFaulted(void);

#endif
