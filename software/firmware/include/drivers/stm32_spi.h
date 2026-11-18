#ifndef DRIVERS_STM32_SPI_H
#define DRIVERS_STM32_SPI_H

#include <stdbool.h>
#include <stdint.h>

#include "stm32g4xx.h"

typedef enum
{
    SPI_ERROR_NONE,
    SPI_ERROR_TIMEOUT,
    SPI_ERROR_PERIPHERAL
} stm32_spi_error_t;

typedef struct
{
    stm32_spi_error_t error;
    uint32_t status;
    uint16_t transmitted;
} stm32_spi_diagnostic_t;

typedef struct
{
    SPI_TypeDef *registers;
    uint32_t control;
    uint32_t timeout_ms;
    uint32_t select_delay_cycles;
    stm32_spi_diagnostic_t diagnostic;
} stm32_spi_bus_t;

typedef struct
{
    stm32_spi_bus_t *bus;
    GPIO_TypeDef *select_port;
    uint32_t select_mask;
} stm32_spi_device_t;

/* Board code supplies the peripheral clock and pins first. Configure 16-bit,
 * full-duplex SPI and enable DWT timing for chip-select setup and hold times. */
void stm32_spi_initialize(stm32_spi_bus_t *bus);

/* Exchange one MSB-first frame with a separate chip-select pulse. This call
 * polls with a bounded timeout and runs in foreground with SysTick active. */
bool stm32_spi_exchange(stm32_spi_device_t *device, uint16_t transmitted,
                         uint16_t *received);

#endif
