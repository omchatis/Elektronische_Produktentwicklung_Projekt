#include "board/motor_board.h"

enum
{
    /* HSI16 kernel clock, about 90 kHz SCL with the board pull-ups. */
    MOTOR_I2C_TIMING = 0x30511216U,
    MOTOR_I2C_TIMEOUT_MS = 5,
    EXTI_CONFIG_PINS_8_TO_11 = 2,
    EXTI_CONFIG_PINS_12_TO_15 = 3,
    MOTOR_FG_LINES = EXTI_IMR1_IM11 | EXTI_IMR1_IM12
};

struct motor_board
{
    stm32_i2c_bus_t i2c;
    stm32_gpio_pin_t speed;
    stm32_gpio_pin_t direction;
    stm32_gpio_pin_t fg;
    uint32_t i2c_clock_enable;
    uint32_t i2c_clock_select_mask;
    uint32_t i2c_hsi16_select;
    uint32_t fg_line_mask;
    uint8_t i2c_alternate_function;
    volatile uint32_t fg_edges;
};

/* Pin assignments and external pull-ups are from schematic sheet 3. */
motor_board_t board_motor1 = {
    .i2c = {
        .registers = I2C2,
        .scl = {GPIOA, 9},
        .sda = {GPIOA, 8},
        .reset_mask = RCC_APB1RSTR1_I2C2RST,
        .timing = MOTOR_I2C_TIMING,
        .timeout_ms = MOTOR_I2C_TIMEOUT_MS,
    },
    .speed = {GPIOA, 0},
    .direction = {GPIOC, 6},
    .fg = {GPIOC, 11},
    .i2c_clock_enable = RCC_APB1ENR1_I2C2EN,
    .i2c_clock_select_mask = RCC_CCIPR_I2C2SEL,
    .i2c_hsi16_select = RCC_CCIPR_I2C2SEL_1,
    .fg_line_mask = EXTI_IMR1_IM11,
    .i2c_alternate_function = 4,
};

motor_board_t board_motor2 = {
    .i2c = {
        .registers = I2C3,
        .scl = {GPIOC, 8},
        .sda = {GPIOC, 9},
        .reset_mask = RCC_APB1RSTR1_I2C3RST,
        .timing = MOTOR_I2C_TIMING,
        .timeout_ms = MOTOR_I2C_TIMEOUT_MS,
    },
    .speed = {GPIOA, 1},
    .direction = {GPIOC, 7},
    .fg = {GPIOC, 12},
    .i2c_clock_enable = RCC_APB1ENR1_I2C3EN,
    .i2c_clock_select_mask = RCC_CCIPR_I2C3SEL,
    .i2c_hsi16_select = RCC_CCIPR_I2C3SEL_1,
    .fg_line_mask = EXTI_IMR1_IM12,
    .i2c_alternate_function = 8,
};

static void initialize_outputs(const motor_board_t *motor)
{
    /* Configure low latches before switching SPEED and DIR to outputs. */
    stm32_gpio_write(motor->speed, false);
    stm32_gpio_write(motor->direction, false);

    const stm32_gpio_config_t output = {.mode = STM32_GPIO_OUTPUT};
    stm32_gpio_configure(motor->speed, output);
    stm32_gpio_configure(motor->direction, output);
}

void motor_board_initialize_outputs(void)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOCEN;
    (void)RCC->AHB2ENR;
    initialize_outputs(&board_motor1);
    initialize_outputs(&board_motor2);
}

static void initialize_i2c(motor_board_t *motor)
{
    /* The external pull-ups supply the high level on these open-drain lines. */
    const stm32_gpio_config_t pins = {
        .mode = STM32_GPIO_ALTERNATE,
        .alternate_function = motor->i2c_alternate_function,
        .open_drain = true,
    };
    stm32_gpio_configure(motor->i2c.scl, pins);
    stm32_gpio_configure(motor->i2c.sda, pins);

    /* Select HSI16 independently of the APB clock, then enable register access. */
    uint32_t sources = RCC->CCIPR & ~motor->i2c_clock_select_mask;
    sources |= motor->i2c_hsi16_select;
    RCC->CCIPR = sources;
    RCC->APB1ENR1 |= motor->i2c_clock_enable;
    (void)RCC->APB1ENR1;
    stm32_i2c_reset(&motor->i2c);
}

static void initialize_fg_interrupt(void)
{
    /* PC11 and PC12 use external pull-ups. Leave both lines masked until
     * their controllers are about to send a drive command. */
    const stm32_gpio_config_t input = {.mode = STM32_GPIO_INPUT};
    stm32_gpio_configure(board_motor1.fg, input);
    stm32_gpio_configure(board_motor2.fg, input);

    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
    (void)RCC->APB2ENR;
    EXTI->IMR1 &= ~MOTOR_FG_LINES;

    uint32_t selection = SYSCFG->EXTICR[EXTI_CONFIG_PINS_8_TO_11];
    selection &= ~SYSCFG_EXTICR3_EXTI11;
    selection |= SYSCFG_EXTICR3_EXTI11_PC;
    SYSCFG->EXTICR[EXTI_CONFIG_PINS_8_TO_11] = selection;

    selection = SYSCFG->EXTICR[EXTI_CONFIG_PINS_12_TO_15];
    selection &= ~SYSCFG_EXTICR4_EXTI12;
    selection |= SYSCFG_EXTICR4_EXTI12_PC;
    SYSCFG->EXTICR[EXTI_CONFIG_PINS_12_TO_15] = selection;

    EXTI->RTSR1 &= ~MOTOR_FG_LINES;
    EXTI->FTSR1 |= MOTOR_FG_LINES;
    /* PR1 is write-one-to-clear. Pending bits on other lines stay intact. */
    EXTI->PR1 = MOTOR_FG_LINES;
    NVIC_ClearPendingIRQ(EXTI15_10_IRQn);

    /* SysTick must be able to preempt FG capture to keep bus deadlines moving. */
    uint32_t lowest_priority = (1U << __NVIC_PRIO_BITS) - 1U;
    NVIC_SetPriority(EXTI15_10_IRQn, lowest_priority);
    NVIC_EnableIRQ(EXTI15_10_IRQn);
}

void motor_board_initialize(void)
{
    initialize_i2c(&board_motor1);
    initialize_i2c(&board_motor2);
    initialize_fg_interrupt();
}

stm32_i2c_bus_t *motor_board_i2c(motor_board_t *motor)
{
    return &motor->i2c;
}

void motor_board_set_speed_pin(const motor_board_t *motor, bool high)
{
    stm32_gpio_write(motor->speed, high);
}

bool motor_board_speed_pin_high(const motor_board_t *motor)
{
    return stm32_gpio_read(motor->speed);
}

void motor_board_arm_fg(motor_board_t *motor)
{
    /* Clear any edge accumulated while the line was masked. PR1 is W1C. */
    EXTI->PR1 = motor->fg_line_mask;
    EXTI->IMR1 |= motor->fg_line_mask;
}

void motor_board_disarm_fg(const motor_board_t *motor)
{
    EXTI->IMR1 &= ~motor->fg_line_mask;
}

uint32_t motor_board_fg_edges(const motor_board_t *motor)
{
    return motor->fg_edges;
}

void EXTI15_10_IRQHandler(void)
{
    uint32_t active_lines = EXTI->IMR1 & MOTOR_FG_LINES;
    uint32_t pending = EXTI->PR1 & active_lines;
    EXTI->PR1 = pending;

    if ((pending & EXTI_PR1_PIF11) != 0U)
    {
        ++board_motor1.fg_edges;
    }
    if ((pending & EXTI_PR1_PIF12) != 0U)
    {
        ++board_motor2.fg_edges;
    }
}

bool motor_board_debugger_attached(void)
{
    return (CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk) != 0U;
}

void motor_board_debug_break(void)
{
    __BKPT(0);
}
