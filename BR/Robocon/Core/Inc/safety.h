#ifndef BR_SAFETY_H
#define BR_SAFETY_H

#include <stdint.h>

/* Keep the software interlock closed until the physical feedback harness and
 * active levels have been measured. When enabled, provide all SAFE_LEVEL
 * values in the project build configuration (0 or 1). */
#ifndef SAFETY_IO_COMMISSIONED
#define SAFETY_IO_COMMISSIONED 0U
#endif

#if SAFETY_IO_COMMISSIONED
#ifndef SAFETY_ESTOP1_SAFE_LEVEL
#error "Define SAFETY_ESTOP1_SAFE_LEVEL after measuring E-stop feedback 1"
#endif
#ifndef SAFETY_ESTOP2_SAFE_LEVEL
#error "Define SAFETY_ESTOP2_SAFE_LEVEL after measuring E-stop feedback 2"
#endif
#ifndef SAFETY_CHAIN_SAFE_LEVEL
#error "Define SAFETY_CHAIN_SAFE_LEVEL after measuring safety-chain feedback"
#endif
#ifndef SAFETY_HOVERBOARD_FRONT_SAFE_LEVEL
#error "Define SAFETY_HOVERBOARD_FRONT_SAFE_LEVEL after measuring front fault output"
#endif
#ifndef SAFETY_HOVERBOARD_REAR_SAFE_LEVEL
#error "Define SAFETY_HOVERBOARD_REAR_SAFE_LEVEL after measuring rear fault output"
#endif
#if ((SAFETY_ESTOP1_SAFE_LEVEL != 0) && (SAFETY_ESTOP1_SAFE_LEVEL != 1)) || \
    ((SAFETY_ESTOP2_SAFE_LEVEL != 0) && (SAFETY_ESTOP2_SAFE_LEVEL != 1)) || \
    ((SAFETY_CHAIN_SAFE_LEVEL != 0) && (SAFETY_CHAIN_SAFE_LEVEL != 1)) || \
    ((SAFETY_HOVERBOARD_FRONT_SAFE_LEVEL != 0) && \
     (SAFETY_HOVERBOARD_FRONT_SAFE_LEVEL != 1)) || \
    ((SAFETY_HOVERBOARD_REAR_SAFE_LEVEL != 0) && \
     (SAFETY_HOVERBOARD_REAR_SAFE_LEVEL != 1))
#error "Safety feedback safe levels must be 0 or 1"
#endif
#endif

/*
 * Hardware adapters must normalize GPIO readings into these logical values.
 * Do not infer active levels from a pin name or CubeMX pull configuration.
 */
typedef enum
{
    SAFETY_OBSERVATION_UNKNOWN = 0,
    SAFETY_OBSERVATION_SAFE,
    SAFETY_OBSERVATION_FAULT
} Safety_Observation;

typedef struct
{
    Safety_Observation estop_feedback_1;
    Safety_Observation estop_feedback_2;
    Safety_Observation safety_feedback;
    Safety_Observation hoverboard_front_fault;
    Safety_Observation hoverboard_rear_fault;
} Safety_Inputs;

enum
{
    SAFETY_FAULT_ESTOP_1_ACTIVE       = 1U << 0,
    SAFETY_FAULT_ESTOP_2_ACTIVE       = 1U << 1,
    SAFETY_FAULT_SAFETY_ACTIVE        = 1U << 2,
    SAFETY_FAULT_HOVERBOARD_FRONT     = 1U << 3,
    SAFETY_FAULT_HOVERBOARD_REAR      = 1U << 4,
    SAFETY_FAULT_ESTOP_1_UNKNOWN      = 1U << 8,
    SAFETY_FAULT_ESTOP_2_UNKNOWN      = 1U << 9,
    SAFETY_FAULT_SAFETY_UNKNOWN       = 1U << 10,
    SAFETY_FAULT_FRONT_UNKNOWN        = 1U << 11,
    SAFETY_FAULT_REAR_UNKNOWN         = 1U << 12,
    SAFETY_FAULT_INVALID_OBSERVATION  = 1U << 14,
    SAFETY_FAULT_RESET_REQUIRED       = 1U << 15
};

typedef struct
{
    uint16_t observed_faults;
    uint16_t latched_faults;
    uint8_t initialized;
    uint8_t latched;
} Safety_Manager;

void Safety_ManagerInit(Safety_Manager *manager);
uint16_t Safety_EvaluateInputs(const Safety_Inputs *inputs);
void Safety_ManagerUpdate(Safety_Manager *manager, const Safety_Inputs *inputs);
uint8_t Safety_ManagerReset(Safety_Manager *manager,
                            const Safety_Inputs *inputs,
                            uint8_t physical_reset_confirmed);
uint8_t Safety_ManagerIsMotionPermitted(const Safety_Manager *manager);
uint16_t Safety_ManagerGetFaults(const Safety_Manager *manager);

#endif /* BR_SAFETY_H */
