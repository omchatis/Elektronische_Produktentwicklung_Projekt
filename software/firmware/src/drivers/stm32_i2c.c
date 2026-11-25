#include "drivers/stm32_i2c.h"

#include <stddef.h>

#include "board/timebase.h"

enum
{
    STOP_GRACE_MS = 1
};

void stm32_i2c_reset(stm32_i2c_bus_t *bus)
{
    /* Reset only this controller, including any pending START and stale
     * FIFO or status state. TIMINGR is writable while the controller is off. */
    RCC->APB1RSTR1 |= bus->reset_mask;
    (void)RCC->APB1RSTR1;
    RCC->APB1RSTR1 &= ~bus->reset_mask;
    (void)RCC->APB1RSTR1;
    bus->registers->TIMINGR = bus->timing;
}

static void record_error(stm32_i2c_bus_t *bus, stm32_i2c_error_t error,
                         uint32_t waiting_for, uint32_t status)
{
    /* Capture the peripheral and pins before cleanup changes them. */
    bus->diagnostic.error = error;
    bus->diagnostic.isr = status;
    bus->diagnostic.waiting_for = waiting_for;
    bus->diagnostic.scl_high = stm32_gpio_read(bus->scl);
    bus->diagnostic.sda_high = stm32_gpio_read(bus->sda);
}

static bool wait_for_flag(stm32_i2c_bus_t *bus, uint32_t flag, uint32_t started_ms)
{
    const uint32_t errors = I2C_ISR_NACKF | I2C_ISR_ARLO | I2C_ISR_OVR;
    uint32_t status;
    do
    {
        status = bus->registers->ISR;
        if ((status & errors) != 0U)
        {
            record_error(bus, I2C_ERROR_PERIPHERAL, flag, status);
            return false;
        }
        if ((status & I2C_ISR_BERR) != 0U)
        {
            /* ES0431: BERR can be spurious in controller mode. The transfer
             * continues, and missing progress is still caught by the deadline. */
            bus->registers->ICR = I2C_ICR_BERRCF;
        }
        if ((status & flag) != 0U)
        {
            return true;
        }
        if ((status & I2C_ISR_STOPF) != 0U)
        {
            record_error(bus, I2C_ERROR_UNEXPECTED_STOP, flag, status);
            return false;
        }
    } while (!timebase_elapsed(started_ms, bus->timeout_ms));

    record_error(bus, I2C_ERROR_WAIT_TIMEOUT, flag, status);
    return false;
}

static bool prepare_bus(stm32_i2c_bus_t *bus, uint32_t started_ms)
{
    I2C_TypeDef *i2c = bus->registers;
    while ((i2c->ISR & I2C_ISR_BUSY) != 0U)
    {
        if (timebase_elapsed(started_ms, bus->timeout_ms))
        {
            record_error(bus, I2C_ERROR_BUS_BUSY, I2C_ISR_BUSY, i2c->ISR);
            stm32_i2c_reset(bus);
            return false;
        }
    }

    /* A sleeping target can remove power from the pull-ups. A wedged target
     * can hold a line low even when the controller's BUSY flag is clear. */
    bool scl_high = stm32_gpio_read(bus->scl);
    bool sda_high = stm32_gpio_read(bus->sda);
    if (!scl_high || !sda_high)
    {
        record_error(bus, I2C_ERROR_LINES_LOW, 0, i2c->ISR);
        return false;
    }

    i2c->CR1 |= I2C_CR1_PE;
    return true;
}

static void recover_transfer(stm32_i2c_bus_t *bus)
{
    I2C_TypeDef *i2c = bus->registers;
    uint32_t status = i2c->ISR;
    bool bus_busy = (status & I2C_ISR_BUSY) != 0U;
    bool owns_bus = (status & I2C_ISR_ARLO) == 0U;
    /* Arbitration loss relinquishes the bus. AUTOEND handles a NACK. */
    bool stop_pending = (status & (I2C_ISR_NACKF | I2C_ISR_STOPF)) != 0U;
    if (bus_busy && owns_bus)
    {
        if (!stop_pending)
        {
            /* Write STOP without replaying a pending START bit. */
            uint32_t control = i2c->CR2 & ~I2C_CR2_START;
            i2c->CR2 = control | I2C_CR2_STOP;
        }
        uint32_t started_ms = timebase_millis();
        while ((i2c->ISR & I2C_ISR_BUSY) != 0U)
        {
            if (timebase_elapsed(started_ms, STOP_GRACE_MS))
            {
                break;
            }
        }
    }

    /* Preserve the failure snapshot while releasing the local controller.
     * A target physically holding either line low still needs to release it. */
    stm32_i2c_reset(bus);
}

/* Exactly one buffer is supplied. RX data implies a read transaction. */
static bool transfer(stm32_i2c_bus_t *bus, uint8_t address,
                     const uint8_t *tx_data, uint8_t *rx_data, uint8_t count)
{
    bool read = rx_data != NULL;
    bus->diagnostic = (stm32_i2c_diagnostic_t){
        .address = address,
        .read = read,
    };
    if (address > 0x7FU || count == 0U || (tx_data == NULL && rx_data == NULL))
    {
        bus->diagnostic.error = I2C_ERROR_INVALID_TRANSFER;
        return false;
    }

    /* One deadline covers bus idle, every byte, and STOP. */
    uint32_t started_ms = timebase_millis();
    bool ready = prepare_bus(bus, started_ms);
    if (!ready)
    {
        return false;
    }

    I2C_TypeDef *i2c = bus->registers;
    /* Ones in ICR clear stale flags. AUTOEND generates STOP after NBYTES. */
    i2c->ICR = I2C_ICR_STOPCF | I2C_ICR_NACKCF | I2C_ICR_BERRCF |
               I2C_ICR_ARLOCF | I2C_ICR_OVRCF;
    uint32_t address_field = (uint32_t)address << 1;
    uint32_t count_field = (uint32_t)count << I2C_CR2_NBYTES_Pos;
    uint32_t direction_field = read ? I2C_CR2_RD_WRN : 0U;
    i2c->CR2 = address_field | count_field | direction_field | I2C_CR2_AUTOEND | I2C_CR2_START;

    uint32_t byte_ready_flag = read ? I2C_ISR_RXNE : I2C_ISR_TXIS;
    for (uint8_t i = 0; i < count; ++i)
    {
        bus->diagnostic.byte_index = i;
        bool byte_ready = wait_for_flag(bus, byte_ready_flag, started_ms);
        if (!byte_ready)
        {
            recover_transfer(bus);
            return false;
        }

        if (read)
        {
            rx_data[i] = (uint8_t)i2c->RXDR;
        }
        else
        {
            i2c->TXDR = tx_data[i];
        }
    }

    bus->diagnostic.byte_index = count;
    bool stop_detected = wait_for_flag(bus, I2C_ISR_STOPF, started_ms);
    if (!stop_detected)
    {
        recover_transfer(bus);
        return false;
    }

    i2c->ICR = I2C_ICR_STOPCF;
    return true;
}

bool stm32_i2c_write(stm32_i2c_bus_t *bus, uint8_t address,
                    const uint8_t *data, uint8_t count)
{
    bool transferred = transfer(bus, address, data, NULL, count);
    return transferred;
}

bool stm32_i2c_read(stm32_i2c_bus_t *bus, uint8_t address,
                   uint8_t *data, uint8_t count)
{
    bool transferred = transfer(bus, address, NULL, data, count);
    return transferred;
}
