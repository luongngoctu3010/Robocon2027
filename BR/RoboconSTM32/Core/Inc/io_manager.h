#ifndef IO_MANAGER_H
#define IO_MANAGER_H

#include "main.h"
#include <stdint.h>

/* Phân loại chân GPIO */
typedef enum
{
    IO_INPUT = 0,
    IO_OUTPUT
} IO_Direction;

/* Danh sách tín hiệu GPIO */
typedef enum
{
    /* Cylinder limit meaning: HOME = fully retracted (coil A),
     * EXTEND = fully released/extended (coil B). */
    IO_EARTH_GRIP_HOME = 0,
    IO_EARTH_GRIP_EXTEND,
    IO_EARTH_LIFT_HOME,
    IO_EARTH_LIFT_EXTEND,

    IO_SKY_GRIP_HOME,
    IO_SKY_GRIP_EXTEND,
    IO_SKY_LIFT_HOME,
    IO_SKY_LIFT_EXTEND,

    IO_MUSTIKA_GRIP_HOME,
    IO_MUSTIKA_GRIP_EXTEND,
    IO_MUSTIKA_LIFT_HOME,
    IO_MUSTIKA_LIFT_EXTEND,

    IO_LIFT1_TOP,
    IO_LIFT1_BOTTOM,
    IO_LIFT2_TOP,
    IO_LIFT2_BOTTOM,

    /* Normally-open-to-GND switches; pulled high when no piece is present. */
    IO_EARTH_OBJECT_PRESENT,
    IO_SKY_OBJECT_PRESENT,
    IO_MUSTIKA_OBJECT_PRESENT,

    IO_HCSR04_ECHO,
    IO_ESTOP_FEEDBACK1,
    IO_ESTOP_FEEDBACK2,
    IO_SAFETY_FEEDBACK,

    IO_IMU_INTERRUPT,

    IO_HOVERBOARD_FRONT_FAULT,
    IO_HOVERBOARD_REAR_FAULT,

    IO_EARTH_GRIP_COIL_A,
    IO_EARTH_GRIP_COIL_B,
    IO_EARTH_LIFT_COIL_A,
    IO_EARTH_LIFT_COIL_B,

    IO_SKY_GRIP_COIL_A,
    IO_SKY_GRIP_COIL_B,
    IO_SKY_LIFT_COIL_A,
    IO_SKY_LIFT_COIL_B,

    IO_MUSTIKA_GRIP_COIL_A,
    IO_MUSTIKA_GRIP_COIL_B,
    IO_MUSTIKA_LIFT_COIL_A,
    IO_MUSTIKA_LIFT_COIL_B,

    IO_STEPPER1_STEP,
    IO_STEPPER1_DIR,
    IO_STEPPER1_ENA,
    IO_STEPPER2_STEP,
    IO_STEPPER2_DIR,
    IO_STEPPER2_ENA,


    IO_HCSR04_TRIG,

    IO_STATUS_LED1,
    IO_FAULT_LED,
    IO_BUZZER,

    IO_SIGNAL_COUNT
} IO_Signal;

/* Hàm quản lý GPIO */
void IO_Manager_Init(void);

GPIO_PinState IO_Read(IO_Signal signal);

HAL_StatusTypeDef IO_Write(IO_Signal signal, GPIO_PinState state);

HAL_StatusTypeDef IO_Toggle(IO_Signal signal);

uint8_t IO_IsValid(IO_Signal signal);

#endif
