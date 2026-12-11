#include "servo_manager.h"
#include "main.h"

#define SERVO_MIN_ANGLE_DEG 0U
#define SERVO_MAX_ANGLE_DEG 180U
#define SERVO_MIN_PULSE_US  500U
#define SERVO_MAX_PULSE_US  2500U

extern TIM_HandleTypeDef htim12;

static uint8_t AngleToPulse(uint8_t angle_deg, uint32_t *pulse_us)
{
    if ((angle_deg > SERVO_MAX_ANGLE_DEG) || (pulse_us == NULL)) return 0U;
    *pulse_us = SERVO_MIN_PULSE_US +
                (((uint32_t)angle_deg *
                  (SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US) + 90U) / 180U);
    return 1U;
}

uint8_t ServoManager_SetAngle(uint8_t angle_deg)
{
    uint32_t pulse_us;

    if (AngleToPulse(angle_deg, &pulse_us) == 0U) return 0U;
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, pulse_us);
    return 1U;
}

uint8_t ServoManager_SetSkyAngle(uint8_t angle_deg)
{
    uint32_t pulse_us;

    if (AngleToPulse(angle_deg, &pulse_us) == 0U) return 0U;
    __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_1, pulse_us);
    return 1U;
}

void ServoManager_Init(void)
{
    if (ServoManager_SetAngle(90U) == 0U)
    {
        Error_Handler();
    }

    if (HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_2) != HAL_OK)
    {
        Error_Handler();
    }
    if ((ServoManager_SetSkyAngle(90U) == 0U) ||
        (HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_1) != HAL_OK))
        Error_Handler();
}
