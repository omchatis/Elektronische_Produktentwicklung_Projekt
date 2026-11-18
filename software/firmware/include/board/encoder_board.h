#ifndef BOARD_ENCODER_BOARD_H
#define BOARD_ENCODER_BOARD_H

#include "drivers/stm32_spi.h"

extern stm32_spi_device_t board_encoder1;

/* Initialize Encoder 1's SPI1 wiring after starting the timebase. */
void encoder_board_initialize(void);

#endif
