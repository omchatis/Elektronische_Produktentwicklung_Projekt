#ifndef BOARD_LASER_BOARD_H
#define BOARD_LASER_BOARD_H

#include <stdbool.h>
#include <stdint.h>

#include "drivers/stm32_gpio.h"

/* One active-high laser switch. The board owns the GPIO configuration. */
typedef struct
{
    stm32_gpio_pin_t pin;
} laser_board_t;

extern const laser_board_t board_laser1;

/* Configure PB4 with its output low. Does not require the timebase. */
void laser_board_initialize(void);

/* Switch the selected output without changing other GPIO pins. */
void laser_board_set_enabled(const laser_board_t *laser, bool enabled);

/* Read the output latch. This does not measure laser light or load current. */
bool laser_board_is_enabled(const laser_board_t *laser);

#endif
