#include "encoder.h"

extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;
extern TIM_HandleTypeDef htim8;

static TIM_HandleTypeDef *const encoder_timers[ENCODER_COUNT] = {
    &htim2, &htim3, &htim4, &htim8
};

static uint32_t previous_count[ENCODER_COUNT];
static int32_t accumulated_count[ENCODER_COUNT];

void Encoder_Init(void)
{
    uint32_t i;

    for (i = 0U; i < ENCODER_COUNT; ++i)
    {
        __HAL_TIM_SET_COUNTER(encoder_timers[i], 0U);
        previous_count[i] = 0U;
        accumulated_count[i] = 0;
        if (HAL_TIM_Encoder_Start(encoder_timers[i], TIM_CHANNEL_ALL) != HAL_OK)
        {
            Error_Handler();
        }
    }
}

void Encoder_Update(void)
{
    uint32_t i;

    for (i = 0U; i < ENCODER_COUNT; ++i)
    {
        uint32_t current = __HAL_TIM_GET_COUNTER(encoder_timers[i]);
        int32_t delta;

        if (i == ENCODER_FRONT_LEFT)
        {
            delta = (int32_t)(current - previous_count[i]);
        }
        else
        {
            delta = (int16_t)(uint16_t)(current - previous_count[i]);
        }

        accumulated_count[i] += delta;
        previous_count[i] = current;
    }
}

int32_t Encoder_GetCount(Encoder_Id id)
{
    if ((uint32_t)id >= ENCODER_COUNT)
    {
        return 0;
    }

    return accumulated_count[id];
}
