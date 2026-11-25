#include "drivers/stm32_gpio.h"

enum
{
    PINS_PER_AF_REGISTER = 8,
    AF_BITS_PER_PIN = GPIO_AFRL_AFSEL1_Pos,
    MODE_BITS_PER_PIN = GPIO_MODER_MODE1_Pos
};

void stm32_gpio_configure(stm32_gpio_pin_t pin, stm32_gpio_config_t config)
{
    GPIO_TypeDef *port = pin.port;
    uint32_t pin_mask = 1UL << pin.index;
    uint32_t field_position = pin.index * MODE_BITS_PER_PIN;

    uint32_t output_types = port->OTYPER & ~pin_mask;
    if (config.open_drain)
    {
        output_types |= pin_mask;
    }
    port->OTYPER = output_types;

    uint32_t speeds = port->OSPEEDR & ~(GPIO_OSPEEDR_OSPEED0 << field_position);
    if (config.medium_speed)
    {
        speeds |= GPIO_OSPEEDR_OSPEED0_0 << field_position;
    }
    port->OSPEEDR = speeds;

    uint32_t pulls = port->PUPDR & ~(GPIO_PUPDR_PUPD0 << field_position);
    if (config.pull_down)
    {
        pulls |= GPIO_PUPDR_PUPD0_1 << field_position;
    }
    port->PUPDR = pulls;

    if (config.mode == STM32_GPIO_ALTERNATE)
    {
        uint32_t af_register = pin.index / PINS_PER_AF_REGISTER;
        uint32_t af_position = (pin.index % PINS_PER_AF_REGISTER) * AF_BITS_PER_PIN;
        uint32_t af_mask = GPIO_AFRL_AFSEL0 << af_position;
        uint32_t functions = port->AFR[af_register] & ~af_mask;
        functions |= (uint32_t)config.alternate_function << af_position;
        port->AFR[af_register] = functions;
    }

    /* Apply the mode last, after the output latch and alternate function
     * are ready. Other pins can already be in use on this port. */
    uint32_t modes = port->MODER & ~(GPIO_MODER_MODE0 << field_position);
    modes |= (uint32_t)config.mode << field_position;
    port->MODER = modes;
}

void stm32_gpio_write(stm32_gpio_pin_t pin, bool high)
{
    uint32_t write_mask = GPIO_BSRR_BS0 << pin.index;
    if (!high)
    {
        write_mask <<= GPIO_BSRR_BR0_Pos;
    }
    pin.port->BSRR = write_mask;
}

bool stm32_gpio_read(stm32_gpio_pin_t pin)
{
    uint32_t mask = GPIO_IDR_ID0 << pin.index;
    return (pin.port->IDR & mask) != 0U;
}

bool stm32_gpio_output_high(stm32_gpio_pin_t pin)
{
    uint32_t mask = GPIO_ODR_OD0 << pin.index;
    return (pin.port->ODR & mask) != 0U;
}
