#include "safety.h"
#include <assert.h>
#include <stdio.h>

static Safety_Inputs AllSafe(void)
{
    Safety_Inputs inputs = {
        SAFETY_OBSERVATION_SAFE,
        SAFETY_OBSERVATION_SAFE,
        SAFETY_OBSERVATION_SAFE,
        SAFETY_OBSERVATION_SAFE,
        SAFETY_OBSERVATION_SAFE
    };
    return inputs;
}

static void TestBootRequiresExplicitReset(void)
{
    Safety_Manager manager;
    Safety_Inputs inputs = AllSafe();

    Safety_ManagerInit(&manager);
    assert(Safety_ManagerIsMotionPermitted(&manager) == 0U);
    Safety_ManagerUpdate(&manager, &inputs);
    assert(Safety_ManagerIsMotionPermitted(&manager) == 0U);
    assert(Safety_ManagerReset(&manager, &inputs, 0U) == 0U);
    assert(Safety_ManagerReset(&manager, &inputs, 1U) == 1U);
    assert(Safety_ManagerIsMotionPermitted(&manager) == 1U);
}

static void TestActiveFaultLatchesUntilSafeReset(void)
{
    Safety_Manager manager;
    Safety_Inputs inputs = AllSafe();

    Safety_ManagerInit(&manager);
    assert(Safety_ManagerReset(&manager, &inputs, 1U) == 1U);
    inputs.estop_feedback_2 = SAFETY_OBSERVATION_FAULT;
    Safety_ManagerUpdate(&manager, &inputs);
    assert(Safety_ManagerIsMotionPermitted(&manager) == 0U);
    assert((Safety_ManagerGetFaults(&manager) &
            SAFETY_FAULT_ESTOP_2_ACTIVE) != 0U);

    inputs.estop_feedback_2 = SAFETY_OBSERVATION_SAFE;
    Safety_ManagerUpdate(&manager, &inputs);
    assert(Safety_ManagerIsMotionPermitted(&manager) == 0U);
    assert(Safety_ManagerReset(&manager, &inputs, 1U) == 1U);
    assert(Safety_ManagerIsMotionPermitted(&manager) == 1U);
}

static void TestUnknownInputFailsClosedAndCannotReset(void)
{
    Safety_Manager manager;
    Safety_Inputs inputs = AllSafe();

    Safety_ManagerInit(&manager);
    assert(Safety_ManagerReset(&manager, &inputs, 1U) == 1U);
    inputs.hoverboard_front_fault = SAFETY_OBSERVATION_UNKNOWN;
    Safety_ManagerUpdate(&manager, &inputs);
    assert(Safety_ManagerIsMotionPermitted(&manager) == 0U);
    assert((Safety_ManagerGetFaults(&manager) &
            SAFETY_FAULT_FRONT_UNKNOWN) != 0U);
    assert(Safety_ManagerReset(&manager, &inputs, 1U) == 0U);

    inputs.hoverboard_front_fault = SAFETY_OBSERVATION_SAFE;
    assert(Safety_ManagerReset(&manager, &inputs, 1U) == 1U);
    assert(Safety_ManagerIsMotionPermitted(&manager) == 1U);
}

static void TestNullAndInvalidObservationsFailClosed(void)
{
    Safety_Manager manager;
    Safety_Inputs inputs = AllSafe();

    assert((Safety_EvaluateInputs(0) & SAFETY_FAULT_INVALID_OBSERVATION) != 0U);
    inputs.safety_feedback = (Safety_Observation)99;
    assert((Safety_EvaluateInputs(&inputs) &
            SAFETY_FAULT_INVALID_OBSERVATION) != 0U);

    Safety_ManagerInit(&manager);
    Safety_ManagerUpdate(&manager, 0);
    assert(Safety_ManagerIsMotionPermitted(&manager) == 0U);
}

int main(void)
{
    TestBootRequiresExplicitReset();
    TestActiveFaultLatchesUntilSafeReset();
    TestUnknownInputFailsClosedAndCannotReset();
    TestNullAndInvalidObservationsFailClosed();
    puts("Safety_Manager tests passed");
    return 0;
}
