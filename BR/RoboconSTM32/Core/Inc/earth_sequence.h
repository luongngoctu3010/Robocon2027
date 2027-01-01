#ifndef EARTH_SEQUENCE_H
#define EARTH_SEQUENCE_H

#include <stdint.h>

/* Bits correspond to PE0..PE3. Each valve has exactly one coil selected. */
#define EARTH_STEP_MS 1000U

typedef enum { EARTH_IDLE, EARTH_PICK, EARTH_PLACE, EARTH_PREP, EARTH_GRAB } Earth_Operation;
typedef struct {
    Earth_Operation operation;
    uint8_t step;
    uint8_t busy;
    uint32_t step_started_ms;
} Earth_Sequence;

/* Grip close/open = 1/2, lift down/up = 4/8. */
static inline uint8_t Earth_SequenceMask(Earth_Operation op, uint8_t step)
{
    static const uint8_t pick[4] = { 10U, 6U, 5U, 9U };
    static const uint8_t place[4] = { 5U, 6U, 10U, 9U };
    if (op == EARTH_PREP) return step == 0U ? 5U : step == 1U ? 6U : 0U;
    if (op == EARTH_GRAB) return step == 0U ? 5U : step == 1U ? 9U : 0U;
    if (step >= 4U) return 0U;
    if (op == EARTH_PICK) return pick[step];
    if (op == EARTH_PLACE) return place[step];
    return 0U;
}

static inline uint8_t Earth_SequenceStart(Earth_Sequence *seq,
                                           Earth_Operation op, uint32_t now)
{
    if (seq->busy || (op != EARTH_PICK && op != EARTH_PLACE &&
                      op != EARTH_PREP && op != EARTH_GRAB)) return 0U;
    seq->operation = op;
    seq->step = 0U;
    seq->busy = 1U;
    seq->step_started_ms = now;
    return 1U;
}

/* Returns 1 when the output must change, 2 when the final dwell ends. */
static inline uint8_t Earth_SequenceTick(Earth_Sequence *seq, uint32_t now)
{
    if (!seq->busy || (uint32_t)(now - seq->step_started_ms) < EARTH_STEP_MS)
        return 0U;
    if (seq->step == ((seq->operation == EARTH_PREP || seq->operation == EARTH_GRAB) ? 1U : 3U)) {
        seq->busy = 0U;
        return 2U;
    }
    ++seq->step;
    seq->step_started_ms = now;
    return 1U;
}

static inline void Earth_SequenceAbort(Earth_Sequence *seq)
{
    seq->operation = EARTH_IDLE;
    seq->step = 0U;
    seq->busy = 0U;
}
#endif
