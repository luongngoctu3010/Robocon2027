#include "io_manager.h"

/* GPIO signal configuration */
typedef struct
{
    GPIO_TypeDef *port;
    uint16_t pin;
    IO_Direction direction;

} IO_Config;

/* GPIO mapping */
static const IO_Config io_config[IO_SIGNAL_COUNT] =
{
    /* INPUT 1-24 */

    [IO_EARTH_GRIP_HOME]       = {GPIOF, GPIO_PIN_14, IO_INPUT},
    [IO_EARTH_GRIP_EXTEND]     = {GPIOF, GPIO_PIN_1, IO_INPUT},
    [IO_EARTH_LIFT_HOME]       = {GPIOF, GPIO_PIN_2, IO_INPUT},
    [IO_EARTH_LIFT_EXTEND]     = {GPIOF, GPIO_PIN_3, IO_INPUT},

    [IO_SKY_GRIP_HOME]         = {GPIOF, GPIO_PIN_6, IO_INPUT},
    [IO_SKY_GRIP_EXTEND]       = {GPIOF, GPIO_PIN_7, IO_INPUT},
    [IO_SKY_LIFT_HOME]         = {GPIOG, GPIO_PIN_0, IO_INPUT},
    [IO_SKY_LIFT_EXTEND]       = {GPIOG, GPIO_PIN_1, IO_INPUT},

    [IO_MUSTIKA_GRIP_HOME]     = {GPIOG, GPIO_PIN_4, IO_INPUT},
    [IO_MUSTIKA_GRIP_EXTEND]   = {GPIOG, GPIO_PIN_5, IO_INPUT},
    [IO_MUSTIKA_LIFT_HOME]     = {GPIOG, GPIO_PIN_6, IO_INPUT},
    [IO_MUSTIKA_LIFT_EXTEND]   = {GPIOG, GPIO_PIN_7, IO_INPUT},

    /* User wiring order: bottom/front motor 1, top/front motor 1,
     * bottom/rear motor 2, top/rear motor 2. */
    [IO_LIFT1_BOTTOM]          = {GPIOF, GPIO_PIN_8, IO_INPUT},
    [IO_LIFT1_TOP]             = {GPIOF, GPIO_PIN_9, IO_INPUT},
    [IO_LIFT2_BOTTOM]          = {GPIOF, GPIO_PIN_10, IO_INPUT},
    [IO_LIFT2_TOP]             = {GPIOF, GPIO_PIN_11, IO_INPUT},

    /* Object switches PA8/PA11/PA12, normally-open to ground. */
    [IO_EARTH_OBJECT_PRESENT]  = {GPIOA, GPIO_PIN_8, IO_INPUT},
    [IO_SKY_OBJECT_PRESENT]    = {GPIOA, GPIO_PIN_11, IO_INPUT},
    [IO_MUSTIKA_OBJECT_PRESENT]= {GPIOA, GPIO_PIN_12, IO_INPUT},

    /* INPUT 33-44 */


    [IO_HCSR04_ECHO]           = {GPIOC, GPIO_PIN_3, IO_INPUT},
    [IO_ESTOP_FEEDBACK1]      = {E_Stop_Feedback_1_GPIO_Port, E_Stop_Feedback_1_Pin, IO_INPUT},
    [IO_ESTOP_FEEDBACK2]      = {E_Stop_Feedback_2_GPIO_Port, E_Stop_Feedback_2_Pin, IO_INPUT},
    [IO_SAFETY_FEEDBACK]      = {GPIOA, GPIO_PIN_6, IO_INPUT},

    /* INPUT 46-50 */

    [IO_IMU_INTERRUPT]        = {BNO08X_INT_GPIO_Port, BNO08X_INT_Pin, IO_INPUT},

    /* INPUT 58-59 */

    [IO_HOVERBOARD_FRONT_FAULT] = {GPIOD, GPIO_PIN_14, IO_INPUT},
    [IO_HOVERBOARD_REAR_FAULT]  = {GPIOD, GPIO_PIN_15, IO_INPUT},

    /* OUTPUT 61-84 */

    [IO_EARTH_GRIP_COIL_A]    = {GPIOE, GPIO_PIN_0, IO_OUTPUT},
    [IO_EARTH_GRIP_COIL_B]    = {GPIOE, GPIO_PIN_1, IO_OUTPUT},
    [IO_EARTH_LIFT_COIL_A]    = {GPIOE, GPIO_PIN_2, IO_OUTPUT},
    [IO_EARTH_LIFT_COIL_B]    = {GPIOE, GPIO_PIN_3, IO_OUTPUT},

    [IO_SKY_GRIP_COIL_A]      = {GPIOE, GPIO_PIN_12, IO_OUTPUT},
    [IO_SKY_GRIP_COIL_B]      = {GPIOE, GPIO_PIN_14, IO_OUTPUT},
    [IO_SKY_LIFT_COIL_A]      = {GPIOE, GPIO_PIN_15, IO_OUTPUT},
    [IO_SKY_LIFT_COIL_B]      = {GPIOB, GPIO_PIN_1, IO_OUTPUT},

    [IO_MUSTIKA_GRIP_COIL_A]  = {GPIOB, GPIO_PIN_11, IO_OUTPUT},
    [IO_MUSTIKA_GRIP_COIL_B]  = {GPIOB, GPIO_PIN_12, IO_OUTPUT},
    [IO_MUSTIKA_LIFT_COIL_A]  = {GPIOD, GPIO_PIN_10, IO_OUTPUT},
    [IO_MUSTIKA_LIFT_COIL_B]  = {GPIOD, GPIO_PIN_11, IO_OUTPUT},

    [IO_STEPPER1_STEP]        = {GPIOE, GPIO_PIN_4, IO_OUTPUT},
    [IO_STEPPER1_DIR]         = {GPIOE, GPIO_PIN_5, IO_OUTPUT},
    [IO_STEPPER1_ENA]         = {GPIOE, GPIO_PIN_6, IO_OUTPUT},

    [IO_STEPPER2_STEP]        = {GPIOE, GPIO_PIN_7, IO_OUTPUT},
    [IO_STEPPER2_DIR]         = {GPIOE, GPIO_PIN_8, IO_OUTPUT},
    [IO_STEPPER2_ENA]         = {GPIOE, GPIO_PIN_9, IO_OUTPUT},

    /* OUTPUT 86-87 */


    /* OUTPUT 89-90 */

    [IO_HCSR04_TRIG]          = {GPIOC, GPIO_PIN_2, IO_OUTPUT},

    /* OUTPUT 98-102 */

    [IO_STATUS_LED1]          = {GPIOA, GPIO_PIN_4, IO_OUTPUT},
    [IO_FAULT_LED]            = {GPIOA, GPIO_PIN_5, IO_OUTPUT},
    [IO_BUZZER]               = {GPIOD, GPIO_PIN_4, IO_OUTPUT}
};


/* Initialize manager */
void IO_Manager_Init(void)
{
    /*
     * GPIO initialization is performed by CubeMX.
     * This function is reserved for future safety initialization.
     */
}


/* Check signal validity */
uint8_t IO_IsValid(IO_Signal signal)
{
    if ((int32_t)signal < 0 || signal >= IO_SIGNAL_COUNT)
    {
        return 0;
    }

    if (io_config[signal].port == NULL)
    {
        return 0;
    }

    return 1;
}


/* Read GPIO input */
GPIO_PinState IO_Read(IO_Signal signal)
{
    if (!IO_IsValid(signal))
    {
        return GPIO_PIN_RESET;
    }

    if (io_config[signal].direction != IO_INPUT)
    {
        return GPIO_PIN_RESET;
    }

    return HAL_GPIO_ReadPin(
        io_config[signal].port,
        io_config[signal].pin
    );
}


/* Write GPIO output */
HAL_StatusTypeDef IO_Write(IO_Signal signal,
                           GPIO_PinState state)
{
    if (!IO_IsValid(signal))
    {
        return HAL_ERROR;
    }

    if (io_config[signal].direction != IO_OUTPUT)
    {
        return HAL_ERROR;
    }

    HAL_GPIO_WritePin(
        io_config[signal].port,
        io_config[signal].pin,
        state
    );

    return HAL_OK;
}


/* Toggle GPIO output */
HAL_StatusTypeDef IO_Toggle(IO_Signal signal)
{
    if (!IO_IsValid(signal))
    {
        return HAL_ERROR;
    }

    if (io_config[signal].direction != IO_OUTPUT)
    {
        return HAL_ERROR;
    }

    HAL_GPIO_TogglePin(
        io_config[signal].port,
        io_config[signal].pin
    );

    return HAL_OK;
}
