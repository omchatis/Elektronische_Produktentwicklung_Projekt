#include "drivers/stm32_spi.h"

#include <stddef.h>

#include "board/timebase.h"

static void configure_peripheral(const stm32_spi_bus_t *bus)
{
    bus->registers->CR1 = 0;
    bus->registers->CR2 = SPI_CR2_DS;
    bus->registers->CR1 = bus->control | SPI_CR1_SPE;
}

void stm32_spi_initialize(stm32_spi_bus_t *bus)
{
    /* The cycle counter provides setup and hold timing below one SysTick. */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    configure_peripheral(bus);
}

static bool wait_select_delay(stm32_spi_bus_t *bus, uint32_t started_ms)
{
    uint32_t started_cycles = DWT->CYCCNT;
    while ((uint32_t)(DWT->CYCCNT - started_cycles) < bus->select_delay_cycles)
    {
        /* A debugger can disable CYCCNT. Use the independent SysTick
         * deadline so stalled select timing cannot block the application. */
        if (timebase_elapsed(started_ms, bus->timeout_ms))
        {
            bus->diagnostic.error = SPI_ERROR_SELECT_TIMING;
            bus->diagnostic.status = bus->registers->SR;
            return false;
        }
    }
    return true;
}

static bool wait_for_status(stm32_spi_bus_t *bus, uint32_t mask, bool set,
                             uint32_t started_ms)
{
    do
    {
        uint32_t status = bus->registers->SR;
        bus->diagnostic.status = status;
        if ((status & (SPI_SR_OVR | SPI_SR_MODF | SPI_SR_FRE)) != 0U)
        {
            bus->diagnostic.error = SPI_ERROR_PERIPHERAL;
            return false;
        }

        bool flag_set = (status & mask) != 0U;
        if (flag_set == set)
        {
            return true;
        }
    } while (!timebase_elapsed(started_ms, bus->timeout_ms));

    bus->diagnostic.error = SPI_ERROR_TIMEOUT;
    return false;
}

static void abort_exchange(stm32_spi_device_t *device)
{
    stm32_spi_bus_t *bus = device->bus;
    /* Deselect before resetting SPI. A reset clears the FIFOs even if an
     * interrupted transfer left BSY set. The next exchange observes CSn idle. */
    stm32_gpio_write(device->select, true);
    __DSB();
    *bus->reset_register |= bus->reset_mask;
    (void)*bus->reset_register;
    *bus->reset_register &= ~bus->reset_mask;
    (void)*bus->reset_register;
    configure_peripheral(bus);
}

bool stm32_spi_exchange(stm32_spi_device_t *device, uint16_t transmitted,
                         uint16_t *received)
{
    stm32_spi_bus_t *bus = device->bus;
    bus->diagnostic = (stm32_spi_diagnostic_t){.transmitted = transmitted};
    if (received == NULL)
    {
        bus->diagnostic.error = SPI_ERROR_INVALID_TRANSFER;
        return false;
    }

    uint32_t started_ms = timebase_millis();
    bool select_idle = wait_select_delay(bus, started_ms);
    if (!select_idle)
    {
        return false;
    }

    bool ready = wait_for_status(bus, SPI_SR_TXE, true, started_ms);
    if (!ready)
    {
        abort_exchange(device);
        return false;
    }

    stm32_gpio_write(device->select, false);
    __DSB();
    bool select_ready = wait_select_delay(bus, started_ms);
    if (!select_ready)
    {
        abort_exchange(device);
        return false;
    }

    /* A halfword access matches DS=16 and the default 16-bit RX threshold. */
    *(volatile uint16_t *)&bus->registers->DR = transmitted;
    bool received_frame = wait_for_status(bus, SPI_SR_RXNE, true, started_ms);
    if (!received_frame)
    {
        abort_exchange(device);
        return false;
    }
    uint16_t response = *(volatile uint16_t *)&bus->registers->DR;

    bool finished = wait_for_status(bus, SPI_SR_BSY, false, started_ms);
    if (!finished)
    {
        abort_exchange(device);
        return false;
    }

    bool hold_finished = wait_select_delay(bus, started_ms);
    if (!hold_finished)
    {
        abort_exchange(device);
        return false;
    }
    stm32_gpio_write(device->select, true);
    __DSB();
    *received = response;
    return true;
}
