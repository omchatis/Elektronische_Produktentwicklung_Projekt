#ifndef DRIVERS_AS5048A_H
#define DRIVERS_AS5048A_H

#include <stdbool.h>
#include <stdint.h>

#include "drivers/stm32_spi.h"

typedef enum
{
    AS5048A_ERROR_NONE,
    AS5048A_ERROR_SPI,
    AS5048A_ERROR_PARITY,
    AS5048A_ERROR_COMMAND
} as5048a_error_t;

typedef struct
{
    stm32_spi_device_t *device;
    as5048a_error_t error;
    uint16_t last_register;
    uint16_t last_response;
    uint8_t error_flags; /* Clear Error Flag register: parity, command, framing. */
    bool error_flags_valid;
} as5048a_t;

typedef struct
{
    uint16_t angle_raw; /* 0 to 16383 counts per mechanical revolution. */
    uint16_t magnitude;
    uint16_t diagnostics;
} as5048a_sample_t;

/* Read diagnostics, magnitude, and angle with separate pipelined SPI reads.
 * Validate even parity and EF. On EF, read Clear Error Flag for the next poll.
 * The caller publishes the sample only on success. No OTP writes occur. */
bool as5048a_read_sample(as5048a_t *encoder, as5048a_sample_t *sample);

#endif
