#ifndef APP_ENCODER_CONTROL_H
#define APP_ENCODER_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

#include "drivers/as5048a.h"

typedef enum
{
    ENCODER_INITIALIZING,
    ENCODER_READY,
    ENCODER_COMMUNICATION_ERROR,
    ENCODER_SENSOR_NOT_READY,
    ENCODER_MAGNET_ERROR,
    ENCODER_TIMING_ERROR
} encoder_state_t;

typedef struct
{
    encoder_state_t state;
    bool angle_valid; /* False after any failed poll. Check before using angle. */
    uint16_t angle_raw;
    uint32_t angle_mdeg; /* Mechanical angle, 0 to 359978 millidegrees. */
    bool diagnostics_valid; /* Latest poll returned the diagnostics and magnitude. */
    uint16_t magnitude;
    uint16_t diagnostics;
    uint8_t agc;
    bool OCF;
    bool COF;
    bool CompLow; /* High magnetic field. */
    bool CompHigh; /* Low magnetic field. */
    as5048a_error_t error;
    as5048a_error_t error_clear_error;
    uint8_t error_flags;
    bool error_flags_valid;
    uint16_t last_register;
    uint16_t last_response;
    stm32_spi_diagnostic_t spi;
    uint32_t valid_samples;
    uint32_t failed_samples;
    uint32_t last_valid_ms;
} encoder_debug_t;

typedef struct
{
    as5048a_t sensor;
    volatile encoder_debug_t *debug;
    uint32_t poll_started_ms;
    uint32_t wait_ms;
    bool initialized;
} encoder_control_t;

/* Bind one encoder to its initialized SPI target and debugger record. */
void encoder_control_begin(encoder_control_t *encoder, stm32_spi_device_t *device,
                           volatile encoder_debug_t *debug);

/* Poll every 5 ms from the foreground loop. Failed reads invalidate angle
 * and retry after 20 ms. Each underlying SPI frame has a bounded timeout. */
void encoder_control_service(encoder_control_t *encoder);

#endif
