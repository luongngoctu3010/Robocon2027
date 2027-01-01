#ifndef ROBOT_UART_MANAGER_H
#define ROBOT_UART_MANAGER_H

#include "main.h"
#include <stdint.h>

/* Hoverboard protocol uses signed normalized commands in the range -1000..1000. */
HAL_StatusTypeDef UART_Manager_SendMotion(int16_t steer, int16_t speed);

#endif
