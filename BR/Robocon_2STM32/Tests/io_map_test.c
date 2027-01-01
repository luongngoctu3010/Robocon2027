#include "BR_IO_Map.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static int same_pin(const BR_IO_PinRecord *a, const BR_IO_PinRecord *b)
{
    return a->port == b->port && a->pin == b->pin;
}

int main(void)
{
    size_t i, j;
    size_t confirmed = 0U, proposed = 0U, conflicts = 0U, unassigned = 0U;
    int conflict_pc14 = 0, conflict_pc15 = 0, conflict_pa0 = 0;
    int reserve_unassigned = 0;
    assert(BR_IO_PinMapCount == 105U);
    for (i = 0U; i < BR_IO_PinMapCount; ++i)
    {
        const BR_IO_PinRecord *r = &BR_IO_PinMap[i];
        assert(r->signal != NULL && r->signal[0] != '\0');
        assert(r->current_owner != NULL);
        assert(r->note != NULL);
        switch (r->status)
        {
            case BR_IO_CONFIRMED: ++confirmed; break;
            case BR_IO_PROPOSED:
                ++proposed;
                break;
            case BR_IO_CONFLICT:
                ++conflicts;
                if (r->port == 'C' && r->pin == 14U) conflict_pc14 = 1;
                if (r->port == 'C' && r->pin == 15U) conflict_pc15 = 1;
                if (r->port == 'A' && r->pin == 0U) conflict_pa0 = 1;
                break;
            case BR_IO_UNASSIGNED:
                ++unassigned;
                assert(r->port == 'X');
                assert(r->pin == 0U);
                if (strcmp(r->signal, "INPUT_60_RESERVED") == 0) reserve_unassigned = 1;
                break;
            default: assert(0 && "invalid IO status");
        }
        if (r->port != 'X')
        {
            assert(r->pin <= 15U);
            for (j = i + 1U; j < BR_IO_PinMapCount; ++j)
            {
                assert(BR_IO_PinMap[j].port == 'X' || !same_pin(r, &BR_IO_PinMap[j]));
            }
        }
    }
    assert(confirmed + proposed + conflicts + unassigned == 105U);
    assert(unassigned == 35U); /* legacy workbook signals with no active allocation */
    assert(conflicts == 0U);
    assert(!conflict_pc14 && !conflict_pc15 && !conflict_pa0);
    assert(proposed == 0U);
    assert(reserve_unassigned);
    printf("IO map: %zu rows (%zu active allocations, %zu proposed, %zu conflicts, %zu unassigned)\n",
           BR_IO_PinMapCount, confirmed, proposed, conflicts, unassigned);
    return 0;
}
