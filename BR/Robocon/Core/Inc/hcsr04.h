#ifndef ROBOT_HCSR04_H
#define ROBOT_HCSR04_H

#include <stdint.h>

void HCSR04_Init(void);
void HCSR04_SetEnabled(uint8_t enabled);
void HCSR04_Task(void);
uint8_t HCSR04_TakeSample(uint16_t *distance_cm, uint8_t *valid);
uint8_t HCSR04_GetLatestSample(uint16_t *distance_cm, uint32_t now_ms,
                               uint32_t max_age_ms);

#endif
