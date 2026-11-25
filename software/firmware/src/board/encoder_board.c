#include "board/encoder_board.h"

enum
{
    ENCODER_SPI_AF = 5,
    /* Two tick transitions allow at least 1 ms even near a tick boundary. */
    ENCODER_SPI_TIMEOUT_MS = 2,
    MICROSECONDS_PER_SECOND = 1000000,
    /* Mode 1 uses an idle-low clock and samples on falling edges.
     * BR=100 divides either 16 MHz APB clock by 32 for a 500 kHz SCK. */
    ENCODER_SPI_CONTROL = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI |
                          SPI_CR1_CPHA | SPI_CR1_BR_2
};

typedef struct
{
    stm32_gpio_pin_t sck;
    stm32_gpio_pin_t miso;
    stm32_gpio_pin_t mosi;
    volatile uint32_t *clock_register;
    uint32_t clock_mask;
} encoder_wiring_t;

static stm32_spi_bus_t encoder1_bus = {
    .registers = SPI1,
    .reset_register = &RCC->APB2RSTR,
    .reset_mask = RCC_APB2RSTR_SPI1RST,
    .control = ENCODER_SPI_CONTROL,
    .timeout_ms = ENCODER_SPI_TIMEOUT_MS,
};

static stm32_spi_bus_t encoder2_bus = {
    .registers = SPI2,
    .reset_register = &RCC->APB1RSTR1,
    .reset_mask = RCC_APB1RSTR1_SPI2RST,
    .control = ENCODER_SPI_CONTROL,
    .timeout_ms = ENCODER_SPI_TIMEOUT_MS,
};

/* Schematic sheet 3, ENC1 and ENC2. Chip select is software-controlled. */
stm32_spi_device_t board_encoder1 = {
    .bus = &encoder1_bus,
    .select = {GPIOA, 4},
};

stm32_spi_device_t board_encoder2 = {
    .bus = &encoder2_bus,
    .select = {GPIOB, 12},
};

static const encoder_wiring_t encoder1_wiring = {
    .sck = {GPIOA, 5},
    .miso = {GPIOA, 6},
    .mosi = {GPIOA, 7},
    .clock_register = &RCC->APB2ENR,
    .clock_mask = RCC_APB2ENR_SPI1EN,
};

static const encoder_wiring_t encoder2_wiring = {
    .sck = {GPIOB, 13},
    .miso = {GPIOB, 14},
    .mosi = {GPIOB, 15},
    .clock_register = &RCC->APB1ENR1,
    .clock_mask = RCC_APB1ENR1_SPI2EN,
};

static void initialize_encoder(stm32_spi_device_t *device, const encoder_wiring_t *wiring)
{
    /* Preload CSn high so configuring SPI does not select the sensor. */
    stm32_gpio_write(device->select, true);
    const stm32_gpio_config_t chip_select = {
        .mode = STM32_GPIO_OUTPUT,
        .medium_speed = true,
    };
    stm32_gpio_configure(device->select, chip_select);

    const stm32_gpio_config_t spi_output = {
        .mode = STM32_GPIO_ALTERNATE,
        .alternate_function = ENCODER_SPI_AF,
        .medium_speed = true,
    };
    stm32_gpio_configure(wiring->sck, spi_output);
    stm32_gpio_configure(wiring->mosi, spi_output);

    /* A disconnected MISO reads zero. The missing OCF bit makes that
     * sensor response invalid even though the SPI parity is correct. */
    const stm32_gpio_config_t spi_input = {
        .mode = STM32_GPIO_ALTERNATE,
        .alternate_function = ENCODER_SPI_AF,
        .pull_down = true,
    };
    stm32_gpio_configure(wiring->miso, spi_input);

    *wiring->clock_register |= wiring->clock_mask;
    (void)*wiring->clock_register;
    device->bus->select_delay_cycles = SystemCoreClock / MICROSECONDS_PER_SECOND;
    stm32_spi_initialize(device->bus);
}

void encoder_board_initialize(void)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOBEN;
    (void)RCC->AHB2ENR;
    initialize_encoder(&board_encoder1, &encoder1_wiring);
    initialize_encoder(&board_encoder2, &encoder2_wiring);
}
