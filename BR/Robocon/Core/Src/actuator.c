#include "actuator.h"

#include "io_manager.h"
#include "main.h"
#include <stddef.h>
#include <stdio.h>

#define OBJECT_CONFIRM_SAMPLE_MS 20U
#define OBJECT_CONFIRM_REQUIRED_SAMPLES 3U
#define OBJECT_CONFIRM_TIMEOUT_MS 500U

typedef struct
{
    IO_Signal grip_home;
    IO_Signal grip_out;
    IO_Signal lift_home;
    IO_Signal lift_out;
    IO_Signal grip_a;
    IO_Signal grip_b;
    IO_Signal lift_a;
    IO_Signal lift_b;
    IO_Signal object_present;
    const char *name;
} Actuator_Piece;

typedef enum
{
    PHASE_IDLE = 0,
    PHASE_GRIP_CLOSE,
    PHASE_LIFT_UP,
    PHASE_LIFT_DOWN,
    PHASE_GRIP_OPEN,
    PHASE_OBJECT_VERIFY,
    PHASE_DIRECT_MOVE
} Actuator_Phase;

typedef struct
{
    IO_Signal home;
    IO_Signal extend;
    IO_Signal coil_a;
    IO_Signal coil_b;
} Actuator_Valve;

static const Actuator_Piece pieces[] = {
    {IO_EARTH_GRIP_HOME, IO_EARTH_GRIP_EXTEND,
     IO_EARTH_LIFT_HOME, IO_EARTH_LIFT_EXTEND,
     IO_EARTH_GRIP_COIL_A, IO_EARTH_GRIP_COIL_B,
     IO_EARTH_LIFT_COIL_A, IO_EARTH_LIFT_COIL_B,
     IO_EARTH_OBJECT_PRESENT, "EARTH"},
    {IO_SKY_GRIP_HOME, IO_SKY_GRIP_EXTEND,
     IO_SKY_LIFT_HOME, IO_SKY_LIFT_EXTEND,
     IO_SKY_GRIP_COIL_A, IO_SKY_GRIP_COIL_B,
     IO_SKY_LIFT_COIL_A, IO_SKY_LIFT_COIL_B,
     IO_SKY_OBJECT_PRESENT, "SKY"},
    {IO_MUSTIKA_GRIP_HOME, IO_MUSTIKA_GRIP_EXTEND,
     IO_MUSTIKA_LIFT_HOME, IO_MUSTIKA_LIFT_EXTEND,
     IO_MUSTIKA_GRIP_COIL_A, IO_MUSTIKA_GRIP_COIL_B,
     IO_MUSTIKA_LIFT_COIL_A, IO_MUSTIKA_LIFT_COIL_B,
     IO_MUSTIKA_OBJECT_PRESENT, "MUSTIKA"}
};

/* Valve IDs follow Earth grip/lift, Sky grip/lift, then Mustika grip/lift. */
static const Actuator_Valve valves[] = {
    {IO_EARTH_GRIP_HOME, IO_EARTH_GRIP_EXTEND,
     IO_EARTH_GRIP_COIL_A, IO_EARTH_GRIP_COIL_B},
    {IO_EARTH_LIFT_HOME, IO_EARTH_LIFT_EXTEND,
     IO_EARTH_LIFT_COIL_A, IO_EARTH_LIFT_COIL_B},
    {IO_SKY_GRIP_HOME, IO_SKY_GRIP_EXTEND,
     IO_SKY_GRIP_COIL_A, IO_SKY_GRIP_COIL_B},
    {IO_SKY_LIFT_HOME, IO_SKY_LIFT_EXTEND,
     IO_SKY_LIFT_COIL_A, IO_SKY_LIFT_COIL_B},
    {IO_MUSTIKA_GRIP_HOME, IO_MUSTIKA_GRIP_EXTEND,
     IO_MUSTIKA_GRIP_COIL_A, IO_MUSTIKA_GRIP_COIL_B},
    {IO_MUSTIKA_LIFT_HOME, IO_MUSTIKA_LIFT_EXTEND,
     IO_MUSTIKA_LIFT_COIL_A, IO_MUSTIKA_LIFT_COIL_B}
};

static Actuator_Phase phase;
static const Actuator_Piece *active_piece;
static uint32_t phase_started_ms;
static uint8_t drop_operation;
/* 0: lower then open; 1: open then lower; 2: open and leave lift extended. */
static uint8_t release_mode;
static uint8_t fault_latched;
static uint8_t direct_valve_index;
static uint8_t direct_valve_extend;
static uint16_t stroke_timeout_ms;
static uint32_t object_sample_tick;
static uint16_t object_present_samples;
static char pending_status[48];
static char reported_status[48];
static const char *completion_name;

/* NO switch wired to GND with pull-up: low means the piece is present. */
static uint8_t ObjectPresent(IO_Signal signal)
{
    return (uint8_t)(IO_Read(signal) == GPIO_PIN_RESET);
}

static uint8_t LimitActive(IO_Signal signal)
{
    GPIO_PinState level = IO_Read(signal);
    return (uint8_t)(level == (PNEUMATIC_LIMIT_ACTIVE_LEVEL ? GPIO_PIN_SET : GPIO_PIN_RESET));
}

static void AllValvesOff(void)
{
    size_t i;
    for (i = 0U; i < (sizeof(pieces) / sizeof(pieces[0])); ++i)
    {
        (void)IO_Write(pieces[i].grip_a, GPIO_PIN_RESET);
        (void)IO_Write(pieces[i].grip_b, GPIO_PIN_RESET);
        (void)IO_Write(pieces[i].lift_a, GPIO_PIN_RESET);
        (void)IO_Write(pieces[i].lift_b, GPIO_PIN_RESET);
    }
}

static void SetStatus(const char *status)
{
    size_t i = 0U;
    if (status == NULL) return;
    while ((status[i] != '\0') && (i < (sizeof(pending_status) - 1U)))
    {
        pending_status[i] = status[i];
        ++i;
    }
    pending_status[i] = '\0';
}

static void LatchFault(const char *reason)
{
    AllValvesOff();
    phase = PHASE_IDLE;
    active_piece = NULL;
    completion_name = NULL;
    release_mode = 0U;
    fault_latched = 1U;
    SetStatus(reason);
}

static void SetCompletionStatus(void)
{
    const char *prefix = drop_operation ? "ACT_DONE:THA_" : "ACT_DONE:GAP_";
    size_t i = 0U;
    while ((prefix[i] != '\0') && (i < sizeof(pending_status) - 1U))
    {
        pending_status[i] = prefix[i];
        ++i;
    }
    {
        size_t j = 0U;
        const char *name = (completion_name != NULL) ? completion_name : active_piece->name;
        while ((name[j] != '\0') && (i < sizeof(pending_status) - 1U))
            pending_status[i++] = name[j++];
    }
    pending_status[i] = '\0';
}

static Actuator_StartResult Start(const Actuator_Piece *piece, uint8_t drop,
                                  uint8_t mode, const char *status_name)
{
    if (fault_latched != 0U) return ACTUATOR_START_LATCHED_FAULT;
    if (phase != PHASE_IDLE) return ACTUATOR_START_BUSY;
#if (PNEUMATIC_IO_COMMISSIONED == 0U)
    (void)piece;
    (void)drop;
    (void)mode;
    (void)status_name;
    return ACTUATOR_START_NOT_COMMISSIONED;
#else
    if ((piece == NULL) ||
        (IO_IsValid(piece->grip_home) == 0U) ||
        (IO_IsValid(piece->grip_out) == 0U) ||
        (IO_IsValid(piece->lift_home) == 0U) ||
        (IO_IsValid(piece->lift_out) == 0U) ||
        (IO_IsValid(piece->object_present) == 0U))
    {
        return ACTUATOR_START_IO_ERROR;
    }
    if ((LimitActive(piece->grip_home) != 0U && LimitActive(piece->grip_out) != 0U) ||
        (LimitActive(piece->lift_home) != 0U && LimitActive(piece->lift_out) != 0U))
    {
        LatchFault("ACT_FAULT:LIMIT_CONTRADICTION");
        return ACTUATOR_START_LATCHED_FAULT;
    }
    if (drop != 0U)
    {
        /* A = retract: a carried piece starts with grip retracted and lift
         * extended. Dropping first lowers the lift, then releases the grip. */
        if ((LimitActive(piece->grip_home) == 0U) || (LimitActive(piece->lift_out) == 0U))
            return ACTUATOR_START_IO_ERROR;
        phase = (mode != 0U) ? PHASE_GRIP_OPEN : PHASE_LIFT_DOWN;
    }
    else
    {
        /* Pick-up starts with an empty gripper, released grip and lowered lift. */
        if ((ObjectPresent(piece->object_present) != 0U) ||
            (LimitActive(piece->grip_out) == 0U) || (LimitActive(piece->lift_home) == 0U))
            return ACTUATOR_START_IO_ERROR;
        phase = PHASE_GRIP_CLOSE;
    }
    AllValvesOff();
    active_piece = piece;
    drop_operation = drop;
    release_mode = mode;
    completion_name = (status_name != NULL) ? status_name : piece->name;
    stroke_timeout_ms = PNEUMATIC_STROKE_TIMEOUT_MS;
    phase_started_ms = HAL_GetTick();
    return ACTUATOR_START_OK;
#endif
}

Actuator_StartResult Actuator_MoveValve(uint8_t valve_id,
                                        uint8_t action,
                                        uint16_t timeout_ms)
{
    if ((valve_id < 1U) || (valve_id > (sizeof(valves) / sizeof(valves[0]))) ||
        ((action != 1U) && (action != 2U)) || (timeout_ms == 0U))
        return ACTUATOR_START_IO_ERROR;
    if (fault_latched != 0U) return ACTUATOR_START_LATCHED_FAULT;
    if (phase != PHASE_IDLE) return ACTUATOR_START_BUSY;
#if (PNEUMATIC_IO_COMMISSIONED == 0U)
    return ACTUATOR_START_NOT_COMMISSIONED;
#else
    const Actuator_Valve *valve;
    uint8_t home_active;
    uint8_t extend_active;
    uint8_t target_active;

    valve = &valves[valve_id - 1U];
    if ((IO_IsValid(valve->home) == 0U) ||
        (IO_IsValid(valve->extend) == 0U) ||
        (IO_IsValid(valve->coil_a) == 0U) ||
        (IO_IsValid(valve->coil_b) == 0U))
        return ACTUATOR_START_IO_ERROR;

    home_active = LimitActive(valve->home);
    extend_active = LimitActive(valve->extend);
    if ((home_active != 0U) && (extend_active != 0U))
    {
        LatchFault("ACT_FAULT:LIMIT_CONTRADICTION");
        return ACTUATOR_START_LATCHED_FAULT;
    }
    /* action 1 = retract (coil A); action 2 = release/extend (coil B). */
    target_active = (action == 1U) ? home_active : extend_active;
    if (target_active != 0U) return ACTUATOR_START_IO_ERROR;

    AllValvesOff();
    active_piece = NULL;
    direct_valve_index = (uint8_t)(valve_id - 1U);
    direct_valve_extend = (uint8_t)(action == 2U);
    stroke_timeout_ms = timeout_ms;
    phase_started_ms = HAL_GetTick();
    phase = PHASE_DIRECT_MOVE;
    return ACTUATOR_START_OK;
#endif
}

void Actuator_Init(void)
{
    phase = PHASE_IDLE;
    active_piece = NULL;
    completion_name = NULL;
    release_mode = 0U;
    drop_operation = 0U;
    fault_latched = 0U;
    direct_valve_index = 0U;
    direct_valve_extend = 0U;
    stroke_timeout_ms = PNEUMATIC_STROKE_TIMEOUT_MS;
    object_sample_tick = 0U;
    object_present_samples = 0U;
    pending_status[0] = '\0';
    reported_status[0] = '\0';
    AllValvesOff();
}

void Actuator_Abort(void)
{
    uint8_t was_busy = (uint8_t)(phase != PHASE_IDLE);
    AllValvesOff();
    phase = PHASE_IDLE;
    active_piece = NULL;
    completion_name = NULL;
    release_mode = 0U;
    if (was_busy != 0U) SetStatus("ACT_ABORTED");
}

uint8_t Actuator_IsBusy(void)
{
    return (uint8_t)(phase != PHASE_IDLE);
}

const char *Actuator_TakeStatus(void)
{
    size_t i;
    if (pending_status[0] == '\0') return NULL;
    for (i = 0U; i < sizeof(reported_status); ++i)
    {
        reported_status[i] = pending_status[i];
        if (pending_status[i] == '\0') break;
    }
    pending_status[0] = '\0';
    return reported_status;
}

static uint8_t Energize(IO_Signal on, IO_Signal opposite)
{
    if (IO_Write(opposite, GPIO_PIN_RESET) != HAL_OK) return 0U;
    if (IO_Write(on, GPIO_PIN_SET) != HAL_OK)
    {
        (void)IO_Write(opposite, GPIO_PIN_RESET);
        return 0U;
    }
    return 1U;
}

void Actuator_Task(void)
{
    IO_Signal home = IO_SIGNAL_COUNT;
    IO_Signal out = IO_SIGNAL_COUNT;
    IO_Signal coil_on = IO_SIGNAL_COUNT;
    IO_Signal coil_off = IO_SIGNAL_COUNT;
    uint8_t reached;

    if (phase == PHASE_IDLE) return;
    if (((phase != PHASE_DIRECT_MOVE) && (active_piece == NULL)) ||
        ((uint32_t)(HAL_GetTick() - phase_started_ms) >= stroke_timeout_ms))
    {
        LatchFault("ACT_FAULT:STROKE_TIMEOUT");
        return;
    }

    if (phase == PHASE_OBJECT_VERIFY)
    {
        uint32_t now = HAL_GetTick();
        if ((uint32_t)(now - object_sample_tick) < OBJECT_CONFIRM_SAMPLE_MS) return;
        object_sample_tick = now;
        if (ObjectPresent(active_piece->object_present) != 0U)
        {
            if (object_present_samples < OBJECT_CONFIRM_REQUIRED_SAMPLES)
                ++object_present_samples;
        }
        else
        {
            object_present_samples = 0U;
        }
        if (object_present_samples >= OBJECT_CONFIRM_REQUIRED_SAMPLES)
        {
            SetCompletionStatus();
            phase = PHASE_IDLE;
            active_piece = NULL;
            completion_name = NULL;
            release_mode = 0U;
        }
        else if ((uint32_t)(now - phase_started_ms) >= OBJECT_CONFIRM_TIMEOUT_MS)
        {
            (void)snprintf(pending_status, sizeof(pending_status),
                           "ACT_REJECTED:NO_%s_OBJECT", active_piece->name);
            phase = PHASE_IDLE;
            active_piece = NULL;
            completion_name = NULL;
            release_mode = 0U;
        }
        return;
    }

    switch (phase)
    {
        case PHASE_GRIP_CLOSE:
            home = active_piece->grip_home; out = active_piece->grip_out;
            coil_on = active_piece->grip_a; coil_off = active_piece->grip_b;
            break;
        case PHASE_LIFT_UP:
            home = active_piece->lift_home; out = active_piece->lift_out;
            coil_on = active_piece->lift_b; coil_off = active_piece->lift_a;
            break;
        case PHASE_LIFT_DOWN:
            home = active_piece->lift_home; out = active_piece->lift_out;
            coil_on = active_piece->lift_a; coil_off = active_piece->lift_b;
            break;
        case PHASE_GRIP_OPEN:
            home = active_piece->grip_home; out = active_piece->grip_out;
            coil_on = active_piece->grip_b; coil_off = active_piece->grip_a;
            break;
        case PHASE_DIRECT_MOVE:
            home = valves[direct_valve_index].home;
            out = valves[direct_valve_index].extend;
            coil_on = direct_valve_extend ? valves[direct_valve_index].coil_b :
                                             valves[direct_valve_index].coil_a;
            coil_off = direct_valve_extend ? valves[direct_valve_index].coil_a :
                                              valves[direct_valve_index].coil_b;
            break;
        default:
            LatchFault("ACT_FAULT:BAD_PHASE"); return;
    }

    if ((LimitActive(home) != 0U) && (LimitActive(out) != 0U))
    {
        LatchFault("ACT_FAULT:LIMIT_CONTRADICTION");
        return;
    }
    reached = (uint8_t)((phase == PHASE_LIFT_UP || phase == PHASE_GRIP_OPEN ||
                         (phase == PHASE_DIRECT_MOVE && direct_valve_extend != 0U)) ?
                        LimitActive(out) : LimitActive(home));
    if (reached != 0U)
    {
        (void)IO_Write(coil_on, GPIO_PIN_RESET);
        (void)IO_Write(coil_off, GPIO_PIN_RESET);
        phase_started_ms = HAL_GetTick();
        if (phase == PHASE_DIRECT_MOVE)
        {
            (void)snprintf(pending_status, sizeof(pending_status),
                           "ACT_DONE:VALVE_%u_%s",
                           (unsigned int)(direct_valve_index + 1U),
                           direct_valve_extend ? "EXTEND" : "RETRACT");
            phase = PHASE_IDLE;
            active_piece = NULL;
        }
        else if (phase == PHASE_GRIP_CLOSE) phase = PHASE_LIFT_UP;
        else if (phase == PHASE_LIFT_UP)
        {
            phase = PHASE_OBJECT_VERIFY;
            phase_started_ms = HAL_GetTick();
            object_sample_tick = phase_started_ms - OBJECT_CONFIRM_SAMPLE_MS;
            object_present_samples = 0U;
        }
        else if ((phase == PHASE_LIFT_DOWN) && (release_mode == 0U))
            phase = PHASE_GRIP_OPEN;
        else if ((phase == PHASE_GRIP_OPEN) && (release_mode == 1U))
            phase = PHASE_LIFT_DOWN;
        else
        {
            SetCompletionStatus();
            phase = PHASE_IDLE;
            active_piece = NULL;
            completion_name = NULL;
            release_mode = 0U;
        }
        return;
    }
    if (Energize(coil_on, coil_off) == 0U)
    {
        LatchFault("ACT_FAULT:IO_WRITE");
        return;
    }
}

Actuator_StartResult Actuator_GapEarth(void) { return Start(&pieces[0], 0U, 0U, "GAP_EARTH"); }
Actuator_StartResult Actuator_GapSky(void) { return Start(&pieces[1], 0U, 0U, "GAP_SKY"); }
Actuator_StartResult Actuator_GapMustika(void) { return Start(&pieces[2], 0U, 0U, "GAP_MUSTIKA"); }
Actuator_StartResult Actuator_ThaEarth(void) { return Start(&pieces[0], 1U, 0U, "THA_EARTH"); }
Actuator_StartResult Actuator_ThaSky(void) { return Start(&pieces[1], 1U, 0U, "THA_SKY"); }
Actuator_StartResult Actuator_ThaMustika(void) { return Start(&pieces[2], 1U, 0U, "THA_MUSTIKA"); }
Actuator_StartResult Actuator_ThaSkyHigh(void) { return Start(&pieces[1], 1U, 2U, "THA_SKY_HIGH"); }
Actuator_StartResult Actuator_ThaMustikaHigh(void) { return Start(&pieces[2], 1U, 1U, "THA_MUSTIKA_HIGH"); }
Actuator_StartResult Actuator_HaSky(void)
{
    return Actuator_MoveValve(4U, 1U, PNEUMATIC_STROKE_TIMEOUT_MS);
}
