#include "board/encoder_board.h"

enum
{
    ENCODER1_SPI_AF = 5,
    ENCODER1_SPI_TIMEOUT_MS = 1,
    ENCODER2_SPI_AF = 5,
    ENCODER2_SPI_TIMEOUT_MS = 1
};

static stm32_spi_bus_t encoder1_bus = {
    .registers = SPI1,
    /* Mode 1: idle-low clock, capture on falling edges. APB2 is 16 MHz
     * at the current reset clock. BR=011 divides by 16 for a 1 MHz SCK. */
    .control = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI |
               SPI_CR1_CPHA | SPI_CR1_BR_1 | SPI_CR1_BR_0,
    .timeout_ms = ENCODER1_SPI_TIMEOUT_MS,
};

stm32_spi_device_t board_encoder1 = {
    .bus = &encoder1_bus,
    .select_port = GPIOA,
    .select_mask = GPIO_BSRR_BS4,
};

static stm32_spi_bus_t encoder2_bus = {
    .registers = SPI2,
    /* APB1 is also 16 MHz at reset. Use mode 1 and divide by 16 so
     * Encoder 2 has the same 1 MHz clock and frame timing as Encoder 1. */
    .control = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI |
               SPI_CR1_CPHA | SPI_CR1_BR_1 | SPI_CR1_BR_0,
    .timeout_ms = ENCODER2_SPI_TIMEOUT_MS,
};

stm32_spi_device_t board_encoder2 = {
    .bus = &encoder2_bus,
    .select_port = GPIOB,
    .select_mask = GPIO_BSRR_BS12,
};

static void initialize_encoder1(void)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN;
    (void)RCC->AHB2ENR;

    /* Encoder 1 is PA4 CSn, PA5 SCK, PA6 MISO, PA7 MOSI (schematic sheet
     * 3). Preload CSn high before enabling its output to avoid false frames. */
    GPIOA->BSRR = GPIO_BSRR_BS4;
    GPIOA->OTYPER &= ~(GPIO_OTYPER_OT4 | GPIO_OTYPER_OT5 | GPIO_OTYPER_OT6 | GPIO_OTYPER_OT7);
    GPIOA->OSPEEDR = (GPIOA->OSPEEDR & ~(GPIO_OSPEEDR_OSPEED4 | GPIO_OSPEEDR_OSPEED5 |
                                     GPIO_OSPEEDR_OSPEED7)) |
                     GPIO_OSPEEDR_OSPEED4_0 | GPIO_OSPEEDR_OSPEED5_0 | GPIO_OSPEEDR_OSPEED7_0;
    GPIOA->MODER = (GPIOA->MODER & ~GPIO_MODER_MODE4) | GPIO_MODER_MODE4_0;
    GPIOA->PUPDR &= ~(GPIO_PUPDR_PUPD4 | GPIO_PUPDR_PUPD5 | GPIO_PUPDR_PUPD6 | GPIO_PUPDR_PUPD7);
    /* A disconnected MISO reads low. The sensor OCF diagnostic then rejects
     * that response instead of reporting a plausible zero-degree angle. */
    GPIOA->PUPDR |= GPIO_PUPDR_PUPD6_1;

    uint32_t alternate_functions = GPIOA->AFR[0];
    alternate_functions &= ~(GPIO_AFRL_AFSEL5 | GPIO_AFRL_AFSEL6 | GPIO_AFRL_AFSEL7);
    alternate_functions |= ENCODER1_SPI_AF << GPIO_AFRL_AFSEL5_Pos;
    alternate_functions |= ENCODER1_SPI_AF << GPIO_AFRL_AFSEL6_Pos;
    alternate_functions |= ENCODER1_SPI_AF << GPIO_AFRL_AFSEL7_Pos;
    GPIOA->AFR[0] = alternate_functions;
    GPIOA->MODER = (GPIOA->MODER & ~(GPIO_MODER_MODE5 | GPIO_MODER_MODE6 | GPIO_MODER_MODE7)) |
                   GPIO_MODER_MODE5_1 | GPIO_MODER_MODE6_1 | GPIO_MODER_MODE7_1;

    RCC->APB2ENR |= RCC_APB2ENR_SPI1EN;
    (void)RCC->APB2ENR;
    encoder1_bus.select_delay_cycles = SystemCoreClock / 1000000U;
    stm32_spi_initialize(&encoder1_bus);
}

static void initialize_encoder2(void)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOBEN;
    (void)RCC->AHB2ENR;

    /* Schematic sheet 3: PB12 CSn, PB13 SCK, PB14 MISO, PB15 MOSI.
     * Keep CSn high while configuring SPI2 to avoid an incomplete frame. */
    GPIOB->BSRR = GPIO_BSRR_BS12;
    GPIOB->OTYPER &= ~(GPIO_OTYPER_OT12 | GPIO_OTYPER_OT13 |
                       GPIO_OTYPER_OT14 | GPIO_OTYPER_OT15);
    GPIOB->OSPEEDR = (GPIOB->OSPEEDR & ~(GPIO_OSPEEDR_OSPEED12 |
                                       GPIO_OSPEEDR_OSPEED13 | GPIO_OSPEEDR_OSPEED15)) |
                      GPIO_OSPEEDR_OSPEED12_0 | GPIO_OSPEEDR_OSPEED13_0 |
                      GPIO_OSPEEDR_OSPEED15_0;
    GPIOB->MODER = (GPIOB->MODER & ~GPIO_MODER_MODE12) | GPIO_MODER_MODE12_0;
    GPIOB->PUPDR &= ~(GPIO_PUPDR_PUPD12 | GPIO_PUPDR_PUPD13 |
                      GPIO_PUPDR_PUPD14 | GPIO_PUPDR_PUPD15);
    /* Pull disconnected MISO low so missing-sensor responses fail the
     * OCF diagnostic instead of looking like valid angle samples. */
    GPIOB->PUPDR |= GPIO_PUPDR_PUPD14_1;

    uint32_t alternate_functions = GPIOB->AFR[1];
    alternate_functions &= ~(GPIO_AFRH_AFSEL13 | GPIO_AFRH_AFSEL14 | GPIO_AFRH_AFSEL15);
    alternate_functions |= ENCODER2_SPI_AF << GPIO_AFRH_AFSEL13_Pos;
    alternate_functions |= ENCODER2_SPI_AF << GPIO_AFRH_AFSEL14_Pos;
    alternate_functions |= ENCODER2_SPI_AF << GPIO_AFRH_AFSEL15_Pos;
    GPIOB->AFR[1] = alternate_functions;
    GPIOB->MODER = (GPIOB->MODER & ~(GPIO_MODER_MODE13 | GPIO_MODER_MODE14 |
                                   GPIO_MODER_MODE15)) |
                   GPIO_MODER_MODE13_1 | GPIO_MODER_MODE14_1 | GPIO_MODER_MODE15_1;

    /* SPI2 is on APB1, unlike SPI1 on APB2. Its clock must be enabled
     * before the shared transport can initialize its registers. */
    RCC->APB1ENR1 |= RCC_APB1ENR1_SPI2EN;
    (void)RCC->APB1ENR1;
    encoder2_bus.select_delay_cycles = SystemCoreClock / 1000000U;
    stm32_spi_initialize(&encoder2_bus);
}

void encoder_board_initialize(void)
{
    initialize_encoder1();
    initialize_encoder2();
}
