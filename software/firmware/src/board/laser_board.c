#include "board/laser_board.h"

const laser_board_t board_laser1 = {
    .pin = {GPIOB, 4},
};

void laser_board_initialize(void)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOBEN;
    (void)RCC->AHB2ENR;

    /* Schematic sheet 3: PB4 (LASER_C) drives Q2 through R11. High turns
     * the low-side switch on. Preload low before selecting output mode so
     * initialization cannot produce an on pulse. R12 pulls the gate low
     * while the MCU pin is not driving it, including during reset. */
    laser_board_set_enabled(&board_laser1, false);
    const stm32_gpio_config_t output = {.mode = STM32_GPIO_OUTPUT};
    stm32_gpio_configure(board_laser1.pin, output);
}

void laser_board_set_enabled(const laser_board_t *laser, bool enabled)
{
    stm32_gpio_write(laser->pin, enabled);
}

bool laser_board_is_enabled(const laser_board_t *laser)
{
    return stm32_gpio_output_high(laser->pin);
}
