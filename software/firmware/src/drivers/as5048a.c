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

static as5048a_error_t receive_response(stm32_spi_device_t *device, uint16_t next_command,
                                        uint16_t *response)
{
    bool received = stm32_spi_exchange(device, next_command, response);
    if (!received)
    {
        return AS5048A_ERROR_SPI;
    }
    if (!even_parity(*response))
    {
        return AS5048A_ERROR_PARITY;
    }
    return AS5048A_ERROR_NONE;
}

static void clear_error_flag(as5048a_t *encoder)
{
    uint16_t discarded;
    uint16_t clear_command = read_command(REG_ClearErrorFlag);
    bool sent = stm32_spi_exchange(encoder->device, clear_command, &discarded);
    if (!sent)
    {
        encoder->error_clear_error = AS5048A_ERROR_SPI;
        return;
    }

    /* The Clear Error Flag response may still have EF set. Read the flags
     * if the frame passed the transfer and parity checks. */
    uint16_t flags;
    encoder->error_clear_error = receive_response(encoder->device, REG_NOP, &flags);
    if (encoder->error_clear_error == AS5048A_ERROR_NONE)
    {
        encoder->error_flags = flags & ERROR_FLAGS;
        encoder->error_flags_valid = true;
    }
}

static bool receive_register(as5048a_t *encoder, uint16_t address,
                             uint16_t next_command, uint16_t *value)
{
    encoder->last_register = address;
    uint16_t response = 0;
    encoder->error = receive_response(encoder->device, next_command, &response);
    encoder->last_response = response;
    if (encoder->error != AS5048A_ERROR_NONE)
    {
        return false;
    }

    if ((response & FRAME_EF) != 0U)
    {
        /* Preserve the initial EF failure even if clearing it fails too. */
        encoder->error = AS5048A_ERROR_COMMAND;
        clear_error_flag(encoder);
        return false;
    }

    *value = response & FRAME_DATA;
    return true;
}

bool as5048a_read_sample(as5048a_t *encoder, as5048a_sample_t *sample)
{
    encoder->error = AS5048A_ERROR_NONE;
    encoder->error_clear_error = AS5048A_ERROR_NONE;
    encoder->error_flags = 0;
    encoder->error_flags_valid = false;

    /* Every frame returns the preceding command's response. Start with
     * diagnostics, then request the next register while reading each reply. */
    encoder->last_register = REG_DiagnosticsAGC;
    encoder->last_response = 0;
    uint16_t discarded;
    uint16_t diagnostic_command = read_command(REG_DiagnosticsAGC);
    bool sent = stm32_spi_exchange(encoder->device, diagnostic_command, &discarded);
    if (!sent)
    {
        encoder->error = AS5048A_ERROR_SPI;
        return false;
    }

    as5048a_sample_t next_sample;
    uint16_t magnitude_command = read_command(REG_Magnitude);
    bool read_ok = receive_register(encoder, REG_DiagnosticsAGC, magnitude_command,
                                    &next_sample.diagnostics);
    if (!read_ok)
    {
        return false;
    }
    uint16_t angle_command = read_command(REG_Angle);
    read_ok = receive_register(encoder, REG_Magnitude, angle_command, &next_sample.magnitude);
    if (!read_ok)
    {
        return false;
    }
    read_ok = receive_register(encoder, REG_Angle, REG_NOP, &next_sample.angle_raw);
    if (!read_ok)
    {
        return false;
    }

    *sample = next_sample;
    return true;
}
