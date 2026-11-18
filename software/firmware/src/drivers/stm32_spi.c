#include "drivers/stm32_spi.h"

#include "board/timebase.h"

void stm32_spi_initialize(stm32_spi_bus_t *bus)
{
    /* The G431 Cortex-M4 cycle counter gives clock-aware sub-microsecond
     * timing without extending the application's millisecond scheduler. */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    bus->registers->CR1 = 0;
    bus->registers->CR2 = SPI_CR2_DS;
    bus->registers->CR1 = bus->control | SPI_CR1_SPE;
}

static void select_delay(const stm32_spi_bus_t *bus)
{
    uint32_t started = DWT->CYCCNT;
    while ((uint32_t)(DWT->CYCCNT - started) < bus->select_delay_cycles)
    {
        /* The board sets a one-microsecond setup, hold, and deselect time. */
    }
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
    } while ((uint32_t)(timebase_millis() - started_ms) < bus->timeout_ms);

    bus->diagnostic.error = SPI_ERROR_TIMEOUT;
    return false;
}

static void abort_exchange(stm32_spi_device_t *device)
{
    stm32_spi_bus_t *bus = device->bus;
    /* End an incomplete frame at CSn. The sensor's next error response is
     * handled by its device driver. Drain both 16-bit RX FIFO slots. */
    bus->registers->CR1 = 0;
    device->select_port->BSRR = device->select_mask;
    (void)*(volatile uint16_t *)&bus->registers->DR;
    (void)*(volatile uint16_t *)&bus->registers->DR;
    (void)bus->registers->SR;
    bus->registers->CR2 = SPI_CR2_DS;
    bus->registers->CR1 = bus->control | SPI_CR1_SPE;
    select_delay(bus);
}

bool stm32_spi_exchange(stm32_spi_device_t *device, uint16_t transmitted,
                         uint16_t *received)
{
    stm32_spi_bus_t *bus = device->bus;
    bus->diagnostic = (stm32_spi_diagnostic_t){.transmitted = transmitted};
    uint32_t started_ms = timebase_millis();
    bool ready = wait_for_status(bus, SPI_SR_TXE, true, started_ms);
    if (!ready)
    {
        abort_exchange(device);
        return false;
    }

    device->select_port->BSRR = device->select_mask << 16;
    __DSB();
    select_delay(bus);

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

    select_delay(bus);
    device->select_port->BSRR = device->select_mask;
    __DSB();
    select_delay(bus);
    *received = response;
    return true;
}
