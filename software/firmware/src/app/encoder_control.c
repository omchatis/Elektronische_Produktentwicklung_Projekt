#include "app/encoder_control.h"

#include "board/timebase.h"

enum
{
    ENCODER_POWER_ON_MS = 50,
    ENCODER_POLL_MS = 5,
    ENCODER_RETRY_MS = 20,
    ANGLE_COUNTS = 16384,
    FULL_TURN_MDEG = 360000,
    DIAGNOSTIC_OCF = 1U << 8,
    DIAGNOSTIC_COF = 1U << 9,
    DIAGNOSTIC_COMP_LOW = 1U << 10,
    DIAGNOSTIC_COMP_HIGH = 1U << 11,
    DIAGNOSTIC_AGC_MASK = 0xFF
};

void encoder_control_begin(encoder_control_t *encoder, stm32_spi_device_t *device,
                           volatile encoder_debug_t *debug)
{
    encoder->sensor.device = device;
    encoder->debug = debug;
    encoder->poll_started_ms = timebase_millis();
    encoder->wait_ms = ENCODER_POWER_ON_MS;
    encoder->initialized = true;
    debug->state = ENCODER_INITIALIZING;
    debug->angle_valid = false;
    debug->diagnostics_valid = false;
}

static encoder_state_t publish_sample(volatile encoder_debug_t *debug,
                                      const as5048a_sample_t *sample)
{
    bool offset_ready = (sample->diagnostics & DIAGNOSTIC_OCF) != 0U;
    bool overflow = (sample->diagnostics & DIAGNOSTIC_COF) != 0U;
    bool comp_low = (sample->diagnostics & DIAGNOSTIC_COMP_LOW) != 0U;
    bool comp_high = (sample->diagnostics & DIAGNOSTIC_COMP_HIGH) != 0U;

    debug->diagnostics = sample->diagnostics;
    debug->magnitude = sample->magnitude;
    debug->agc = sample->diagnostics & DIAGNOSTIC_AGC_MASK;
    debug->OCF = offset_ready;
    debug->COF = overflow;
    debug->CompLow = comp_low;
    debug->CompHigh = comp_high;
    debug->diagnostics_valid = true;

    if (!offset_ready)
    {
        return ENCODER_SENSOR_NOT_READY;
    }
    if (overflow || comp_low || comp_high)
    {
        return ENCODER_MAGNET_ERROR;
    }

    debug->angle_raw = sample->angle_raw;
    /* The intermediate product exceeds 32 bits near the top of a revolution. */
    debug->angle_mdeg = (uint64_t)sample->angle_raw * FULL_TURN_MDEG / ANGLE_COUNTS;
    debug->last_valid_ms = timebase_millis();
    ++debug->valid_samples;
    return ENCODER_READY;
}

void encoder_control_service(encoder_control_t *encoder)
{
    if (!encoder->initialized)
    {
        return;
    }
    bool poll_due = timebase_elapsed(encoder->poll_started_ms, encoder->wait_ms);
    if (!poll_due)
    {
        return;
    }

    volatile encoder_debug_t *debug = encoder->debug;
    debug->angle_valid = false;
    debug->diagnostics_valid = false;
    as5048a_sample_t sample;
    bool read_ok = as5048a_read_sample(&encoder->sensor, &sample);
    debug->error = encoder->sensor.error;
    debug->error_clear_error = encoder->sensor.error_clear_error;
    debug->error_flags = encoder->sensor.error_flags;
    debug->error_flags_valid = encoder->sensor.error_flags_valid;
    debug->last_register = encoder->sensor.last_register;
    debug->last_response = encoder->sensor.last_response;
    debug->spi = encoder->sensor.device->bus->diagnostic;
    encoder_state_t state = ENCODER_COMMUNICATION_ERROR;
    if (read_ok)
    {
        state = publish_sample(debug, &sample);
    }
    debug->state = state;
    bool angle_valid = state == ENCODER_READY;
    debug->angle_valid = angle_valid;

    encoder->poll_started_ms = timebase_millis();
    encoder->wait_ms = ENCODER_POLL_MS;
    if (!angle_valid)
    {
        ++debug->failed_samples;
        encoder->wait_ms = ENCODER_RETRY_MS;
    }
}
