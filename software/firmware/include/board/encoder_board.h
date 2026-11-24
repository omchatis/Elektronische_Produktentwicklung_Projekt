#ifndef BOARD_ENCODER_BOARD_H
#define BOARD_ENCODER_BOARD_H

#include "drivers/stm32_spi.h"

extern stm32_spi_device_t board_encoder1;
extern stm32_spi_device_t board_encoder2;

/* Initialize Encoder 1 on SPI1 and Encoder 2 on SPI2 after starting the timebase. */
void encoder_board_initialize(void);

#endif
