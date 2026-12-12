#ifndef ROBOT_ACTUATOR_H
#define ROBOT_ACTUATOR_H

#include <stdint.h>

/* Keep valve outputs disabled until the MOSFET board, coil polarity, endpoint
 * polarity, and harness have been commissioned on a supported bench. */
#ifndef PNEUMATIC_IO_COMMISSIONED
#define PNEUMATIC_IO_COMMISSIONED 0U
#endif

#ifndef PNEUMATIC_LIMIT_ACTIVE_LEVEL
#define PNEUMATIC_LIMIT_ACTIVE_LEVEL 1U
#endif

#ifndef PNEUMATIC_STROKE_TIMEOUT_MS
#define PNEUMATIC_STROKE_TIMEOUT_MS 3000U
#endif

typedef enum
{
    ACTUATOR_START_OK = 0,
    ACTUATOR_START_BUSY,
    ACTUATOR_START_NOT_COMMISSIONED,
    ACTUATOR_START_LATCHED_FAULT,
    ACTUATOR_START_IO_ERROR
} Actuator_StartResult;

void Actuator_Init(void);
void Actuator_Task(void);
void Actuator_Abort(void);
const char *Actuator_TakeStatus(void);
uint8_t Actuator_IsBusy(void);

Actuator_StartResult Actuator_GapEarth(void);
Actuator_StartResult Actuator_GapSky(void);
Actuator_StartResult Actuator_GapMustika(void);
Actuator_StartResult Actuator_ThaEarth(void);
Actuator_StartResult Actuator_ThaSky(void);
Actuator_StartResult Actuator_ThaMustika(void);
/* Release while the piece lift is still extended, then retract the empty lift. */
Actuator_StartResult Actuator_ThaSkyHigh(void);
Actuator_StartResult Actuator_ThaMustikaHigh(void);
Actuator_StartResult Actuator_HaSky(void);

/* Logical valve IDs: 1 Earth grip, 2 Earth lift, 3 Sky grip, 4 Sky lift,
 * 5 Mustika grip, 6 Mustika lift. action: 1 retract with coil A,
 * 2 release/extend with coil B. */
Actuator_StartResult Actuator_MoveValve(uint8_t valve_id,
                                        uint8_t action,
                                        uint16_t timeout_ms);

#endif
