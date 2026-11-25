#ifndef DRIVERS_STM32_I2C_H
#define DRIVERS_STM32_I2C_H

#include <stdbool.h>
#include <stdint.h>

#include "drivers/stm32_gpio.h"

typedef enum
{
    I2C_ERROR_NONE,
    I2C_ERROR_PERIPHERAL,
    I2C_ERROR_WAIT_TIMEOUT,
    I2C_ERROR_BUS_BUSY,
    I2C_ERROR_LINES_LOW,
    I2C_ERROR_INVALID_TRANSFER,
    I2C_ERROR_UNEXPECTED_STOP
} stm32_i2c_error_t;

typedef struct
{
    stm32_i2c_error_t error;
    uint8_t address;
    bool read;
    uint8_t byte_index; /* Equals the byte count while waiting for STOP. */
    uint32_t waiting_for;
    uint32_t isr;
    bool scl_high; /* Pin levels are captured on a hardware error. */
    bool sda_high;
} stm32_i2c_diagnostic_t;

typedef struct
{
    I2C_TypeDef *registers;
    stm32_gpio_pin_t scl;
    stm32_gpio_pin_t sda;
    uint32_t reset_mask; /* I2C reset bit in RCC->APB1RSTR1 (STM32G431). */
    uint32_t timing;
    uint32_t timeout_ms;
    stm32_i2c_diagnostic_t diagnostic;
} stm32_i2c_bus_t;

/* Board setup supplies the clocks and GPIO alternate functions first.
 * Reset leaves I2C disabled until the first transfer sees both lines high. */
void stm32_i2c_reset(stm32_i2c_bus_t *bus);

/* Single-controller, 7-bit transactions with a STOP. Call from foreground
 * with SysTick active. A failed transfer can spend up to 1 additional ms
 * waiting for STOP before resetting the local peripheral. */
bool stm32_i2c_write(stm32_i2c_bus_t *bus, uint8_t address,
                    const uint8_t *data, uint8_t count);
bool stm32_i2c_read(stm32_i2c_bus_t *bus, uint8_t address,
                   uint8_t *data, uint8_t count);

#endif
