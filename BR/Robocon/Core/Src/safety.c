#include "safety.h"

#define SAFETY_ALL_INPUTS_UNKNOWN \
    (SAFETY_FAULT_ESTOP_1_UNKNOWN | SAFETY_FAULT_ESTOP_2_UNKNOWN | \
     SAFETY_FAULT_SAFETY_UNKNOWN | SAFETY_FAULT_FRONT_UNKNOWN | \
     SAFETY_FAULT_REAR_UNKNOWN)

static uint16_t EvaluateOne(Safety_Observation observation,
                            uint16_t active_fault,
                            uint16_t unknown_fault)
{
    switch (observation)
    {
        case SAFETY_OBSERVATION_SAFE:
            return 0U;
        case SAFETY_OBSERVATION_FAULT:
            return active_fault;
        case SAFETY_OBSERVATION_UNKNOWN:
            return unknown_fault;
        default:
            return SAFETY_FAULT_INVALID_OBSERVATION | unknown_fault;
    }
}

uint16_t Safety_EvaluateInputs(const Safety_Inputs *inputs)
{
    if (inputs == 0)
    {
        return (uint16_t)(SAFETY_ALL_INPUTS_UNKNOWN |
                          SAFETY_FAULT_INVALID_OBSERVATION);
    }

    return (uint16_t)(
        EvaluateOne(inputs->estop_feedback_1,
                    SAFETY_FAULT_ESTOP_1_ACTIVE,
                    SAFETY_FAULT_ESTOP_1_UNKNOWN) |
        EvaluateOne(inputs->estop_feedback_2,
                    SAFETY_FAULT_ESTOP_2_ACTIVE,
                    SAFETY_FAULT_ESTOP_2_UNKNOWN) |
        EvaluateOne(inputs->safety_feedback,
                    SAFETY_FAULT_SAFETY_ACTIVE,
                    SAFETY_FAULT_SAFETY_UNKNOWN) |
        EvaluateOne(inputs->hoverboard_front_fault,
                    SAFETY_FAULT_HOVERBOARD_FRONT,
                    SAFETY_FAULT_FRONT_UNKNOWN) |
        EvaluateOne(inputs->hoverboard_rear_fault,
                    SAFETY_FAULT_HOVERBOARD_REAR,
                    SAFETY_FAULT_REAR_UNKNOWN));
}

void Safety_ManagerInit(Safety_Manager *manager)
{
    if (manager == 0)
    {
        return;
    }

    manager->observed_faults = SAFETY_ALL_INPUTS_UNKNOWN;
    manager->latched_faults = SAFETY_FAULT_RESET_REQUIRED |
                              SAFETY_ALL_INPUTS_UNKNOWN;
    manager->initialized = 1U;
    manager->latched = 1U;
}

void Safety_ManagerUpdate(Safety_Manager *manager, const Safety_Inputs *inputs)
{
    uint16_t faults;

    if ((manager == 0) || (manager->initialized == 0U))
    {
        return;
    }

    faults = Safety_EvaluateInputs(inputs);
    manager->observed_faults = faults;
    if (faults != 0U)
    {
        manager->latched = 1U;
        manager->latched_faults |= faults;
    }
}

uint8_t Safety_ManagerReset(Safety_Manager *manager,
                            const Safety_Inputs *inputs,
                            uint8_t physical_reset_confirmed)
{
    uint16_t faults;

    if ((manager == 0) || (manager->initialized == 0U) ||
        (physical_reset_confirmed == 0U))
    {
        return 0U;
    }

    faults = Safety_EvaluateInputs(inputs);
    manager->observed_faults = faults;
    if (faults != 0U)
    {
        manager->latched = 1U;
        manager->latched_faults |= faults;
        return 0U;
    }

    manager->latched = 0U;
    manager->latched_faults = 0U;
    return 1U;
}

uint8_t Safety_ManagerIsMotionPermitted(const Safety_Manager *manager)
{
    return (uint8_t)((manager != 0) && (manager->initialized != 0U) &&
                     (manager->latched == 0U) &&
                     (manager->observed_faults == 0U));
}

uint16_t Safety_ManagerGetFaults(const Safety_Manager *manager)
{
    if (manager == 0)
    {
        return (uint16_t)(SAFETY_FAULT_RESET_REQUIRED |
                          SAFETY_ALL_INPUTS_UNKNOWN);
    }
    return manager->latched_faults | manager->observed_faults;
}
