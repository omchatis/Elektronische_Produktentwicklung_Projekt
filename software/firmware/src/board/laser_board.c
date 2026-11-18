#include "board/laser_board.h"

const laser_board_t board_laser1 = {
    .port = GPIOB,
    .pin_mask = GPIO_BSRR_BS4,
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
    GPIOB->OTYPER &= ~GPIO_OTYPER_OT4;
    GPIOB->OSPEEDR &= ~GPIO_OSPEEDR_OSPEED4;
    GPIOB->PUPDR &= ~GPIO_PUPDR_PUPD4;
    GPIOB->MODER = (GPIOB->MODER & ~GPIO_MODER_MODE4) | GPIO_MODER_MODE4_0;
}

void laser_board_set_enabled(const laser_board_t *laser, bool enabled)
{
    if (enabled)
    {
        laser->port->BSRR = laser->pin_mask;
    }
    else
    {
        /* BSRR's upper half clears only the selected output latch bits. */
        laser->port->BSRR = laser->pin_mask << GPIO_BSRR_BR0_Pos;
    }
}

bool laser_board_is_enabled(const laser_board_t *laser)
{
    bool output_high = (laser->port->ODR & laser->pin_mask) != 0U;
    return output_high;
}
