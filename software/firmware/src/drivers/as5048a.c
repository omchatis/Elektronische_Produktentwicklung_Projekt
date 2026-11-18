#include "drivers/as5048a.h"

/* AS5048A datasheet DS000298, SPI register map. */
enum
{
    REG_NOP = 0x0000,
    REG_ClearErrorFlag = 0x0001,
    REG_DiagnosticsAGC = 0x3FFD,
    REG_Magnitude = 0x3FFE,
    REG_Angle = 0x3FFF,
    FRAME_READ = 1U << 14,
    FRAME_EF = 1U << 14,
    FRAME_PARITY = 1U << 15,
    FRAME_DATA = 0x3FFF,
    ERROR_FLAGS = 0x07
};

static bool even_parity(uint16_t frame)
{
    /* XOR folding counts parity across all 16 bits, including PAR and EF. */
    frame ^= frame >> 8;
    frame ^= frame >> 4;
    frame ^= frame >> 2;
    frame ^= frame >> 1;
    return (frame & 1U) == 0U;
}

static uint16_t read_command(uint16_t address)
{
    uint16_t command = FRAME_READ | address;
    if (!even_parity(command))
    {
        command |= FRAME_PARITY;
    }
    return command;
}

static bool read_response(as5048a_t *encoder, uint16_t address, uint16_t *response)
{
    uint16_t discarded;
    uint16_t command = read_command(address);
    bool sent = stm32_spi_exchange(encoder->device, command, &discarded);
    if (!sent)
    {
        encoder->error = AS5048A_ERROR_SPI;
        return false;
    }

    /* Each response belongs to the previous command. A NOP clocks out the
     * requested register, with CSn high between the two 16-bit frames. */
    bool received = stm32_spi_exchange(encoder->device, REG_NOP, response);
    if (!received)
    {
        encoder->error = AS5048A_ERROR_SPI;
        return false;
    }
    if (!even_parity(*response))
    {
        encoder->error = AS5048A_ERROR_PARITY;
        return false;
    }
    return true;
}

static bool read_register(as5048a_t *encoder, uint16_t address, uint16_t *value)
{
    encoder->last_register = address;
    uint16_t response = 0;
    bool read_ok = read_response(encoder, address, &response);
    encoder->last_response = response;
    if (!read_ok)
    {
        return false;
    }

    if ((response & FRAME_EF) != 0U)
    {
        /* The error-register response can still have EF set. Its flags are
         * useful only if its SPI transfer and parity were both valid. */
        uint16_t errors;
        bool cleared = read_response(encoder, REG_ClearErrorFlag, &errors);
        encoder->error_flags_valid = cleared;
        if (cleared)
        {
            encoder->error_flags = errors & ERROR_FLAGS;
            encoder->error = AS5048A_ERROR_COMMAND;
        }
        return false;
    }

    *value = response & FRAME_DATA;
    return true;
}

bool as5048a_read_sample(as5048a_t *encoder, as5048a_sample_t *sample)
{
    encoder->error = AS5048A_ERROR_NONE;
    encoder->error_flags = 0;
    encoder->error_flags_valid = false;

    bool read_ok = read_register(encoder, REG_DiagnosticsAGC, &sample->diagnostics);
    if (!read_ok)
    {
        return false;
    }
    read_ok = read_register(encoder, REG_Magnitude, &sample->magnitude);
    if (!read_ok)
    {
        return false;
    }
    read_ok = read_register(encoder, REG_Angle, &sample->angle_raw);
    return read_ok;
}
