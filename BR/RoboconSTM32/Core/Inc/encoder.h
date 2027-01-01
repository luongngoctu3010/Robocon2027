#ifndef ROBOT_ENCODER_H
#define ROBOT_ENCODER_H

#include "main.h"
#include <stdint.h>

typedef enum
{
    ENCODER_FRONT_LEFT = 0,
    ENCODER_FRONT_RIGHT,
    ENCODER_REAR_LEFT,
    ENCODER_REAR_RIGHT,
    ENCODER_COUNT
} Encoder_Id;

void Encoder_Init(void);
void Encoder_Update(void);
int32_t Encoder_GetCount(Encoder_Id id);

#endif
