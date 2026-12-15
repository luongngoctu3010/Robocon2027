#include "actuator.h"
#include "io_manager.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static GPIO_PinState inputs[IO_SIGNAL_COUNT];
static GPIO_PinState outputs[IO_SIGNAL_COUNT];
static uint32_t fake_tick;

uint32_t HAL_GetTick(void) { return fake_tick; }

GPIO_PinState IO_Read(IO_Signal signal)
{
    return (signal >= 0 && signal < IO_SIGNAL_COUNT) ? inputs[signal] : GPIO_PIN_RESET;
}

HAL_StatusTypeDef IO_Write(IO_Signal signal, GPIO_PinState state)
{
    if (signal < 0 || signal >= IO_SIGNAL_COUNT) return HAL_ERROR;
    outputs[signal] = state;
    return HAL_OK;
}

uint8_t IO_IsValid(IO_Signal signal)
{
    return (uint8_t)(signal >= 0 && signal < IO_SIGNAL_COUNT);
}

#if (PNEUMATIC_IO_COMMISSIONED != 0U)
static void set_limit(IO_Signal signal, uint8_t active)
{
    GPIO_PinState active_level = PNEUMATIC_LIMIT_ACTIVE_LEVEL ?
                                 GPIO_PIN_SET : GPIO_PIN_RESET;
    GPIO_PinState inactive_level = PNEUMATIC_LIMIT_ACTIVE_LEVEL ?
                                   GPIO_PIN_RESET : GPIO_PIN_SET;
    inputs[signal] = active ? active_level : inactive_level;
}

static void expect_status(const char *expected)
{
    const char *status = Actuator_TakeStatus();
    assert(status != NULL);
    if (strcmp(status, expected) != 0)
        fprintf(stderr, "expected status %s, got %s\\n", expected, status);
    assert(strcmp(status, expected) == 0);
}
#endif

int main(void)
{
    memset(inputs, 0, sizeof(inputs));
    memset(outputs, 0, sizeof(outputs));
#if (PNEUMATIC_IO_COMMISSIONED == 0U)
    Actuator_Init();
    assert(Actuator_GapEarth() == ACTUATOR_START_NOT_COMMISSIONED);
    assert(Actuator_GapSky() == ACTUATOR_START_NOT_COMMISSIONED);
    assert(Actuator_GapMustika() == ACTUATOR_START_NOT_COMMISSIONED);
    assert(Actuator_IsBusy() == 0U);
    for (int i = 0; i < IO_SIGNAL_COUNT; ++i) assert(outputs[i] == GPIO_PIN_RESET);
    puts("Actuator disabled-by-default test passed");
    return 0;
#else
    /* Pick-up starts with the gripper released and the lift lowered. */
    set_limit(IO_EARTH_GRIP_EXTEND, 1U);
    set_limit(IO_EARTH_LIFT_HOME, 1U);
    /* Active-low object switch: high is required to represent an empty gripper. */
    inputs[IO_EARTH_OBJECT_PRESENT] = GPIO_PIN_SET;
    Actuator_Init();

    assert(Actuator_GapEarth() == ACTUATOR_START_OK);
    Actuator_Task();
    assert(outputs[IO_EARTH_GRIP_COIL_A] == GPIO_PIN_SET);
    assert(outputs[IO_EARTH_GRIP_COIL_B] == GPIO_PIN_RESET);
    set_limit(IO_EARTH_GRIP_HOME, 1U);
    set_limit(IO_EARTH_GRIP_EXTEND, 0U);
    Actuator_Task();
    assert(outputs[IO_EARTH_GRIP_COIL_A] == GPIO_PIN_RESET);
    assert(outputs[IO_EARTH_LIFT_COIL_A] == GPIO_PIN_RESET);
    Actuator_Task();
    assert(outputs[IO_EARTH_LIFT_COIL_B] == GPIO_PIN_SET);
    set_limit(IO_EARTH_LIFT_HOME, 0U);
    set_limit(IO_EARTH_LIFT_EXTEND, 1U);
    inputs[IO_EARTH_OBJECT_PRESENT] = GPIO_PIN_RESET;
    Actuator_Task();
    for (int sample = 0; sample < 3; ++sample)
    {
        fake_tick += 20U;
        Actuator_Task();
    }
    expect_status("ACT_DONE:GAP_GAP_EARTH");
    assert(Actuator_IsBusy() == 0U);
    assert(outputs[IO_EARTH_LIFT_COIL_B] == GPIO_PIN_RESET);

    assert(Actuator_ThaEarth() == ACTUATOR_START_OK);
    Actuator_Task();
    assert(outputs[IO_EARTH_LIFT_COIL_A] == GPIO_PIN_SET);
    set_limit(IO_EARTH_LIFT_EXTEND, 0U);
    set_limit(IO_EARTH_LIFT_HOME, 1U);
    Actuator_Task();
    assert(outputs[IO_EARTH_LIFT_COIL_A] == GPIO_PIN_RESET);
    Actuator_Task();
    assert(outputs[IO_EARTH_GRIP_COIL_B] == GPIO_PIN_SET);
    set_limit(IO_EARTH_GRIP_EXTEND, 1U);
    set_limit(IO_EARTH_GRIP_HOME, 0U);
    Actuator_Task();
    expect_status("ACT_DONE:THA_THA_EARTH");
    assert(outputs[IO_EARTH_GRIP_COIL_B] == GPIO_PIN_RESET);
    inputs[IO_EARTH_OBJECT_PRESENT] = GPIO_PIN_SET; /* empty after manual block removal */

    assert(Actuator_GapEarth() == ACTUATOR_START_OK);
    fake_tick += PNEUMATIC_STROKE_TIMEOUT_MS;
    Actuator_Task();
    expect_status("ACT_FAULT:STROKE_TIMEOUT");
    assert(Actuator_GapEarth() == ACTUATOR_START_LATCHED_FAULT);
    assert(outputs[IO_EARTH_GRIP_COIL_A] == GPIO_PIN_RESET);
    assert(outputs[IO_EARTH_GRIP_COIL_B] == GPIO_PIN_RESET);
    assert(outputs[IO_EARTH_LIFT_COIL_A] == GPIO_PIN_RESET);
    assert(outputs[IO_EARTH_LIFT_COIL_B] == GPIO_PIN_RESET);

    puts("Actuator FSM tests passed");
    return 0;
#endif
}
