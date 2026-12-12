#include "uart_manager.h"

extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart3;

typedef struct __attribute__((packed))
{
    uint16_t start;
    int16_t steer;
    int16_t speed;
    uint16_t checksum;
} Hoverboard_Command;

_Static_assert(sizeof(Hoverboard_Command) == 8U, "Hoverboard command must be 8 bytes");

HAL_StatusTypeDef UART_Manager_SendMotion(int16_t steer, int16_t speed)
{
    Hoverboard_Command command;
    HAL_StatusTypeDef front_status;
    HAL_StatusTypeDef rear_status;

    command.start = 0xABCDU;
    command.steer = steer;
    command.speed = speed;
    /* Hoverboard UART protocol uses XOR; MiniPC->STM32 UDP uses additive checksum. */
    command.checksum = (uint16_t)(command.start ^ (uint16_t)steer ^ (uint16_t)speed);

    front_status = HAL_UART_Transmit(&huart1,
                                     (uint8_t *)&command,
                                     sizeof(command),
                                     5U);
    rear_status = HAL_UART_Transmit(&huart3,
                                    (uint8_t *)&command,
                                    sizeof(command),
                                    5U);

    if ((front_status != HAL_OK) || (rear_status != HAL_OK))
    {
        return HAL_ERROR;
    }

    return HAL_OK;
}
