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
    DIAGNOSTIC_COMP_HIGH = 1U << 11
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
}

static void publish_sample(volatile encoder_debug_t *debug, const as5048a_sample_t *sample)
{
    debug->diagnostics = sample->diagnostics;
    debug->magnitude = sample->magnitude;
    debug->agc = sample->diagnostics & 0xFFU;
    debug->OCF = (sample->diagnostics & DIAGNOSTIC_OCF) != 0U;
    debug->COF = (sample->diagnostics & DIAGNOSTIC_COF) != 0U;
    debug->CompLow = (sample->diagnostics & DIAGNOSTIC_COMP_LOW) != 0U;
    debug->CompHigh = (sample->diagnostics & DIAGNOSTIC_COMP_HIGH) != 0U;

    if (!debug->OCF)
    {
        debug->state = ENCODER_SENSOR_NOT_READY;
        return;
    }
    if (debug->COF || debug->CompLow || debug->CompHigh)
    {
        debug->state = ENCODER_MAGNET_ERROR;
        return;
    }

    debug->angle_raw = sample->angle_raw;
    /* The intermediate product exceeds 32 bits near the top of a revolution. */
    debug->angle_mdeg = (uint64_t)sample->angle_raw * FULL_TURN_MDEG / ANGLE_COUNTS;
    debug->last_valid_ms = timebase_millis();
    ++debug->valid_samples;
    debug->state = ENCODER_READY;
    debug->angle_valid = true;
}

void encoder_control_service(encoder_control_t *encoder)
{
    if (!encoder->initialized)
    {
        return;
    }
    uint32_t elapsed_ms = timebase_millis() - encoder->poll_started_ms;
    if (elapsed_ms < encoder->wait_ms)
    {
        return;
    }

    volatile encoder_debug_t *debug = encoder->debug;
    debug->angle_valid = false;
    as5048a_sample_t sample;
    bool read_ok = as5048a_read_sample(&encoder->sensor, &sample);
    debug->error = encoder->sensor.error;
    debug->error_flags = encoder->sensor.error_flags;
    debug->error_flags_valid = encoder->sensor.error_flags_valid;
    debug->last_register = encoder->sensor.last_register;
    debug->last_response = encoder->sensor.last_response;
    debug->spi = encoder->sensor.device->bus->diagnostic;
    if (!read_ok)
    {
        debug->state = ENCODER_COMMUNICATION_ERROR;
    }
    else
    {
        publish_sample(debug, &sample);
    }

    encoder->poll_started_ms = timebase_millis();
    encoder->wait_ms = ENCODER_POLL_MS;
    if (!debug->angle_valid)
    {
        ++debug->failed_samples;
        encoder->wait_ms = ENCODER_RETRY_MS;
    }
}
