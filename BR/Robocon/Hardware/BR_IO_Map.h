#ifndef BR_IO_MAP_H
#define BR_IO_MAP_H

#include <stddef.h>
#include <stdint.h>

/* Inventory metadata only: this module does not configure GPIO or drive pins. */
typedef enum
{
    BR_IO_CONFIRMED = 0,
    BR_IO_PROPOSED,
    BR_IO_UNASSIGNED,
    BR_IO_CONFLICT
} BR_IO_Status;

typedef struct
{
    const char *signal;
    char port;
    uint8_t pin;
    BR_IO_Status status;
    const char *current_owner;
    const char *note;
} BR_IO_PinRecord;

extern const BR_IO_PinRecord BR_IO_PinMap[];
extern const size_t BR_IO_PinMapCount;

#endif
