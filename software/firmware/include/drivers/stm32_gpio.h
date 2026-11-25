#ifndef DRIVERS_STM32_GPIO_H
#define DRIVERS_STM32_GPIO_H

#include <stdbool.h>
#include <stdint.h>

#include "stm32g4xx.h"

/* A board owns the pin assignments and enables the port clock before use. */
typedef struct
{
    GPIO_TypeDef *port;
    uint8_t index;
} stm32_gpio_pin_t;

typedef enum
{
    STM32_GPIO_INPUT = 0,
    STM32_GPIO_OUTPUT = 1,
    STM32_GPIO_ALTERNATE = 2
} stm32_gpio_mode_t;

typedef struct
{
    stm32_gpio_mode_t mode;
    uint8_t alternate_function;
    bool open_drain;
    bool medium_speed;
    bool pull_down;
} stm32_gpio_config_t;

/* Configure one pin (0 through 15). For an output, preload its latch with
 * stm32_gpio_write() first so switching modes cannot cause a pulse. */
void stm32_gpio_configure(stm32_gpio_pin_t pin, stm32_gpio_config_t config);

/* BSRR changes only the selected pin and does not read the output latch. */
void stm32_gpio_write(stm32_gpio_pin_t pin, bool high);
bool stm32_gpio_read(stm32_gpio_pin_t pin);
bool stm32_gpio_output_high(stm32_gpio_pin_t pin);

#endif
