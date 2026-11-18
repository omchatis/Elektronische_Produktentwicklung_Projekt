#ifndef BOARD_TIMEBASE_H
#define BOARD_TIMEBASE_H

#include <stdbool.h>
#include <stdint.h>

/* Start the 1 ms SysTick timebase. Call before any timed bus operation. */
bool timebase_initialize(void);

/* Milliseconds since reset. Subtract timestamps using unsigned arithmetic. */
uint32_t timebase_millis(void);

/* Keep the CPU awake while a debugger is attached for background SRAM reads.
 * Otherwise sleep until an interrupt, usually the next SysTick. */
void timebase_idle(void);

#endif
