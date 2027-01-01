#include "earth_sequence.h"
#include <assert.h>
#include <stdint.h>
#include <stdio.h>

static void check_sequence(Earth_Operation op, const uint8_t expected[4],
                           uint32_t start)
{
    Earth_Sequence seq = {0};
    unsigned i;
    assert(Earth_SequenceStart(&seq, op, start));
    assert(!Earth_SequenceStart(&seq, op, start));
    for (i = 0; i < 4; ++i) {
        uint8_t mask = Earth_SequenceMask(seq.operation, seq.step);
        assert(mask == expected[i]);
        assert((mask & 3U) != 3U && (mask & 12U) != 12U);
        assert(Earth_SequenceTick(&seq, start + 999U) == 0U);
        start += 1000U;
        assert(Earth_SequenceTick(&seq, start) == (i == 3 ? 2U : 1U));
    }
    assert(!seq.busy);
    Earth_SequenceAbort(&seq);
    assert(seq.operation == EARTH_IDLE && !seq.busy);
}

int main(void)
{
    static const uint8_t pick[] = {10U, 6U, 5U, 9U};
    static const uint8_t place[] = {5U, 6U, 10U, 9U};
    check_sequence(EARTH_PICK, pick, 0U);
    check_sequence(EARTH_PLACE, place, UINT32_MAX - 500U);
    {
        Earth_Sequence seq = {0};
        assert(Earth_SequenceStart(&seq, EARTH_PREP, 0));
        assert(Earth_SequenceMask(EARTH_PREP, 0) == 5U);
        assert(Earth_SequenceTick(&seq, 1000) == 1U);
        assert(Earth_SequenceMask(EARTH_PREP, 1) == 6U);
        assert(Earth_SequenceTick(&seq, 2000) == 2U);
        assert(Earth_SequenceStart(&seq, EARTH_GRAB, 2000));
        assert(Earth_SequenceMask(EARTH_GRAB, 0) == 5U);
        assert(Earth_SequenceTick(&seq, 3000) == 1U);
        assert(Earth_SequenceMask(EARTH_GRAB, 1) == 9U);
        assert(Earth_SequenceTick(&seq, 4000) == 2U);
    }
    puts("Earth sequence tests passed");
    return 0;
}
