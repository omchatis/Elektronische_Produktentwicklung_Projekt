#include "app/laser_control.h"

void laser_control_begin(laser_control_t *laser, const laser_board_t *board,
                         volatile laser_debug_t *debug)
{
    laser->board = board;
    laser->debug = debug;
    laser_board_set_enabled(board, false);
    debug->enable_requested = false;
    debug->output_enabled = false;
    debug->state = LASER_OFF;
    laser->initialized = true;
}

void laser_control_service(laser_control_t *laser)
{
    if (!laser->initialized)
    {
        return;
    }

    volatile laser_debug_t *debug = laser->debug;
    bool enabled = debug->enable_requested;
    laser_board_set_enabled(laser->board, enabled);
    bool output_enabled = laser_board_is_enabled(laser->board);
    debug->output_enabled = output_enabled;
    if (output_enabled)
    {
        debug->state = LASER_ON;
    }
    else
    {
        debug->state = LASER_OFF;
    }
}
