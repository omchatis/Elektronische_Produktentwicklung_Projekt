#ifndef APP_LASER_CONTROL_H
#define APP_LASER_CONTROL_H

#include <stdbool.h>

#include "board/laser_board.h"

typedef enum
{
    LASER_INITIALIZING,
    LASER_OFF,
    LASER_ON
} laser_state_t;

typedef struct
{
    bool enable_requested; /* Set true/false in the debugger, then resume. */
    bool output_enabled; /* GPIO output latch, not optical feedback. */
    laser_state_t state;
} laser_debug_t;

typedef struct
{
    const laser_board_t *board;
    volatile laser_debug_t *debug;
    bool initialized;
} laser_control_t;

/* Bind one initialized board output and debug record. Always starts off,
 * clearing any earlier request. Call after laser_board_initialize(). */
void laser_control_begin(laser_control_t *laser, const laser_board_t *board,
                         volatile laser_debug_t *debug);

/* Apply the request in the foreground loop without delays or bus transfers.
 * A debugger halt leaves the output at its last level. */
void laser_control_service(laser_control_t *laser);

#endif
