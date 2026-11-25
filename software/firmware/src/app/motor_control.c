#include "app/motor_control.h"

#include "board/timebase.h"

enum
{
    WAKE_TIMEOUT_MS = 500,
    WAKE_RETRY_DELAY_MS = 2,
    DRIVER_LOCK_RECOVERY_MS = 5500, /* The driver's recovery takes about 5 s. */
    DRIVER_READY_DELAY_MS = 1000,
    MOTOR_POLL_DELAY_MS = 20,
    /* Retry often enough to stop a reconnected driver without polling a
     * failed bus on every foreground pass. */
    MOTOR_STOP_RETRY_MS = 100,
    RPM_PER_DECI_HZ = 6
};

static void schedule_stage(motor_control_t *motor, motor_stage_t stage, uint32_t delay_ms)
{
    motor->wait_started_ms = timebase_millis();
    motor->wait_ms = delay_ms;
    motor->stage = stage;
}

static bool stage_is_due(const motor_control_t *motor)
{
    return timebase_elapsed(motor->wait_started_ms, motor->wait_ms);
}

static motor_i2c_failure_t capture_i2c_failure(const motor_control_t *motor)
{
    motor_i2c_failure_t failure;
    failure.transfer = motor->driver.last_transfer;
    failure.reg = motor->driver.last_register;
    failure.speed_high = motor_board_speed_pin_high(motor->board);
    return failure;
}

static bool write_speed_command(motor_control_t *motor, uint16_t command)
{
    bool written = drv10975_set_speed(&motor->driver, command);
    if (!written)
    {
        return false;
    }

    /* Publish only after both command bytes were successfully sent. */
    motor->applied_speed_command = command;
    motor->debug->applied_speed_command = command;
    return true;
}

static void try_stop(motor_control_t *motor)
{
    volatile motor_debug_t *debug = motor->debug;
    if (debug->stop_attempts < UINT32_MAX)
    {
        ++debug->stop_attempts;
    }
    bool stopped = write_speed_command(motor, 0);
    debug->stop_acknowledged = stopped;
    if (stopped)
    {
        motor->stage = MOTOR_STAGE_IDLE;
        return;
    }

    /* I2C override makes SPEED low insufficient to stop an unresponsive
     * driver. Keep trying zero without running startup or raising SPEED. */
    debug->stop_i2c_failure = capture_i2c_failure(motor);
    schedule_stage(motor, MOTOR_STAGE_STOP_RETRY, MOTOR_STOP_RETRY_MS);
}

static void finish_motor(motor_control_t *motor, motor_state_t result)
{
    volatile motor_debug_t *debug = motor->debug;
    debug->last_driver_register = motor->driver.last_register;
    if (motor->driver.last_transfer.error != I2C_ERROR_NONE)
    {
        /* Save the original error before the stop command reuses the bus. */
        debug->i2c_failure = capture_i2c_failure(motor);
    }

    motor_board_set_speed_pin(motor->board, false);
    motor_board_disarm_fg(motor->board);
    debug->closed_loop_fg_edges = motor_board_fg_edges(motor->board);

    debug->state = result;
    try_stop(motor);
}

void motor_control_begin(motor_control_t *motor, motor_board_t *board,
                         const motor_profile_t *profile, volatile motor_debug_t *debug)
{
    *motor = (motor_control_t){
        .board = board,
        .profile = profile,
        .debug = debug,
    };
    motor->driver.bus = motor_board_i2c(board);
    motor->driver.address = DRV10975_I2C_ADDRESS;
    debug->requested_speed_command = profile->speed_command;
    debug->applied_speed_command = 0;
    debug->speed_request_invalid = false;
    debug->stop_acknowledged = false;
    debug->stop_attempts = 0;
    debug->state = MOTOR_INITIALIZING;
    debug->current_raw_min = UINT16_MAX;
    debug->kt_trace.count = 0;
    debug->kt_trace.next_index = 0;
    debug->kt_trace.fault_elapsed_ms = 0;

    bool profile_valid = profile->pole_pairs != 0U && profile->max_rpm != 0U &&
                         profile->speed_command != 0U &&
                         profile->speed_command <= DRV10975_MAX_SPEED_COMMAND;
    if (profile_valid)
    {
        profile_valid = drv10975_config_begin(&motor->driver, &profile->registers,
                                              &motor->configuration);
    }
    if (!profile_valid)
    {
        /* An MCU-only reset can leave an earlier command in the driver. */
        finish_motor(motor, MOTOR_CONFIGURATION_ERROR);
        return;
    }
    uint8_t regulator_selection = profile->registers.SysOpt8.VregSel;
    bool profile_uses_3v3 = regulator_selection == DRV10975_KEEP || regulator_selection == 0b1;
    if (!profile_uses_3v3)
    {
        finish_motor(motor, MOTOR_REGULATOR_MISMATCH);
        return;
    }

    motor->wake_started_ms = timebase_millis();
    schedule_stage(motor, MOTOR_STAGE_WAKE, 0);
}

static void complete_wake(motor_control_t *motor)
{
    /* The driver can stay awake after the sleep-disable write. Drop the
     * wake level before attempting any more I2C traffic. */
    motor_board_set_speed_pin(motor->board, false);
    bool stopped = write_speed_command(motor, 0);
    if (!stopped)
    {
        finish_motor(motor, MOTOR_I2C_ERROR);
        return;
    }

    bool debugger_attached = motor_board_debugger_attached();
    if (motor->debug->pause_after_wake && debugger_attached)
    {
        /* This bench measurement mode is for disconnected motor phases. */
        motor_board_set_speed_pin(motor->board, true);
        motor->debug->pause_after_wake = false;
        motor_board_debug_break();
        motor_board_set_speed_pin(motor->board, false);
    }

    schedule_stage(motor, MOTOR_STAGE_CHECK_DRIVER, 0);
}

static void poll_wake(motor_control_t *motor)
{
    if (timebase_elapsed(motor->wake_started_ms, WAKE_TIMEOUT_MS))
    {
        motor->debug->wake_elapsed_ms = timebase_millis() - motor->wake_started_ms;
        finish_motor(motor, MOTOR_I2C_ERROR);
        return;
    }

    ++motor->debug->wake_attempts;
    bool ready = drv10975_keep_awake(&motor->driver);
    if (ready)
    {
        motor->debug->wake_elapsed_ms = timebase_millis() - motor->wake_started_ms;
        complete_wake(motor);
        return;
    }

    /* The sleeping DRV10975Z removes power from both pull-ups on this
     * board. An I2C error with powered pull-ups is not a reason to apply SPEED. */
    stm32_i2c_diagnostic_t failure = motor->driver.last_transfer;
    bool wake_needed = failure.error == I2C_ERROR_LINES_LOW &&
                       !failure.scl_high && !failure.sda_high;
    if (wake_needed)
    {
        motor_board_set_speed_pin(motor->board, true);
    }
    schedule_stage(motor, MOTOR_STAGE_WAKE, WAKE_RETRY_DELAY_MS);
}

static bool require_driver_control(motor_control_t *motor)
{
    bool enabled;
    bool read_ok = drv10975_read_control_enabled(&motor->driver, &enabled);
    if (!read_ok)
    {
        finish_motor(motor, MOTOR_I2C_ERROR);
        return false;
    }
    if (!enabled)
    {
        finish_motor(motor, MOTOR_DRIVER_CONTROL_LOST);
        return false;
    }
    return true;
}

static void prepare_configuration(motor_control_t *motor)
{
    bool control_enabled = require_driver_control(motor);
    if (!control_enabled)
    {
        return;
    }
    bool regulator_3v3;
    bool read_ok = drv10975_read_regulator_3v3(&motor->driver, &regulator_3v3);
    if (!read_ok)
    {
        finish_motor(motor, MOTOR_I2C_ERROR);
        return;
    }
    /* The board's VREG clamp is designed for the 3.3 V selection. */
    if (!regulator_3v3)
    {
        finish_motor(motor, MOTOR_REGULATOR_MISMATCH);
        return;
    }

    uint8_t initial_status;
    read_ok = drv10975_read_status(&motor->driver, &initial_status);
    if (!read_ok)
    {
        finish_motor(motor, MOTOR_I2C_ERROR);
        return;
    }
    motor->debug->initial_status = initial_status;
    motor->debug->status = initial_status;

    uint8_t initial_fault;
    read_ok = drv10975_read_fault(&motor->driver, &initial_fault);
    if (read_ok)
    {
        motor->debug->initial_fault = initial_fault;
    }
    uint8_t startup_errors = DRV10975_STATUS_THERMAL_OR_OVERCURRENT |
                             DRV10975_STATUS_SLEEP;
    if ((initial_status & startup_errors) != 0U)
    {
        /* Preserve the fault even if its detail byte could not be read. */
        if (read_ok)
        {
            motor->debug->fault = initial_fault;
        }
        finish_motor(motor, MOTOR_DRIVER_FAULT);
        return;
    }
    if (!read_ok)
    {
        finish_motor(motor, MOTOR_I2C_ERROR);
        return;
    }

    motor->lock_at_start = (initial_status & DRV10975_STATUS_LOCK) != 0U;
    motor->debug->config = (drv10975_config_snapshot_t){0};
    schedule_stage(motor, MOTOR_STAGE_CONFIGURE, 0);
}

static void configure_motor(motor_control_t *motor)
{
    drv10975_config_result_t result = drv10975_config_step(&motor->driver,
                                                           &motor->configuration,
                                                           &motor->debug->config);
    if (result == DRV10975_CONFIG_IN_PROGRESS)
    {
        return;
    }
    if (result == DRV10975_CONFIG_I2C_ERROR)
    {
        finish_motor(motor, MOTOR_I2C_ERROR);
        return;
    }
    if (result != DRV10975_CONFIG_COMPLETE)
    {
        finish_motor(motor, MOTOR_CONFIGURATION_ERROR);
        return;
    }

    uint32_t delay_ms = DRIVER_READY_DELAY_MS;
    if (motor->lock_at_start)
    {
        motor->debug->state = MOTOR_WAITING_FOR_DRIVER;
        delay_ms = DRIVER_LOCK_RECOVERY_MS;
    }
    schedule_stage(motor, MOTOR_STAGE_WAIT_TO_START, delay_ms);
}

static bool check_driver_status(motor_control_t *motor, uint8_t *status)
{
    bool read_ok = drv10975_read_status(&motor->driver, status);
    if (!read_ok)
    {
        finish_motor(motor, MOTOR_I2C_ERROR);
        return false;
    }

    motor->debug->status = *status;
    if ((*status & DRV10975_STATUS_ERROR) == 0U)
    {
        return true;
    }

    if (motor->stage == MOTOR_STAGE_MONITOR)
    {
        motor->debug->kt_trace.fault_elapsed_ms = timebase_millis() - motor->drive_started_ms;
    }
    uint8_t fault;
    bool fault_read_ok = drv10975_read_fault(&motor->driver, &fault);
    if (fault_read_ok)
    {
        motor->debug->fault = fault;
    }
    finish_motor(motor, MOTOR_DRIVER_FAULT);
    return false;
}

static void start_motor(motor_control_t *motor, uint16_t requested_command)
{
    /* An invalid startup request waits here until the debugger corrects it. */
    if (requested_command > DRV10975_MAX_SPEED_COMMAND)
    {
        return;
    }

    bool control_enabled = require_driver_control(motor);
    if (!control_enabled)
    {
        return;
    }
    /* Status can change during the settling or lock recovery wait. */
    uint8_t status;
    bool ready = check_driver_status(motor, &status);
    if (!ready)
    {
        return;
    }

    motor_board_arm_fg(motor->board);
    bool command_written = write_speed_command(motor, requested_command);
    if (!command_written)
    {
        finish_motor(motor, MOTOR_I2C_ERROR);
        return;
    }

    motor->drive_started_ms = timebase_millis();
    motor->debug->state = MOTOR_RUNNING;
    schedule_stage(motor, MOTOR_STAGE_MONITOR, MOTOR_POLL_DELAY_MS);
}

static void save_telemetry(motor_control_t *motor, const drv10975_telemetry_t *sample)
{
    volatile motor_debug_t *debug = motor->debug;
    debug->supply_mv = sample->supply_mv;
    debug->speed_command = sample->input_command;
    debug->buffered_command = sample->buffered_command;

    debug->phase_current_raw = sample->phase_current_raw;
    debug->phase_current_ma = sample->phase_current_ma;
    if (sample->phase_current_raw < debug->current_raw_min)
    {
        debug->current_raw_min = sample->phase_current_raw;
    }
    if (sample->phase_current_raw > debug->current_raw_max)
    {
        debug->current_raw_max = sample->phase_current_raw;
    }
    if (sample->phase_current_ma > debug->peak_phase_current_ma)
    {
        debug->peak_phase_current_ma = sample->phase_current_ma;
        debug->current_raw_at_peak = sample->phase_current_raw;
    }
}

static void record_kt_sample(motor_control_t *motor, const drv10975_telemetry_t *sample,
                             uint8_t status, uint32_t rpm)
{
    volatile motor_debug_t *debug = motor->debug;
    volatile motor_kt_trace_t *trace = &debug->kt_trace;
    uint32_t fg_edges = motor_board_fg_edges(motor->board);
    debug->closed_loop_fg_edges = fg_edges;
    motor_kt_sample_t entry = {
        .elapsed_ms = timebase_millis() - motor->drive_started_ms,
        .rpm = rpm,
        .closed_loop_fg_edges = fg_edges,
        .kt_raw = sample->kt_raw,
        .status = status,
        .buffered_command = sample->buffered_command,
    };
    /* The debugger reads the cursors. A debugger write must not change the
     * index used to access the trace buffer. */
    uint16_t index = motor->trace_next_index;
    trace->samples[index] = entry;

    ++index;
    if (index == MOTOR_KT_TRACE_CAPACITY)
    {
        index = 0;
    }
    motor->trace_next_index = index;
    if (motor->trace_count < MOTOR_KT_TRACE_CAPACITY)
    {
        ++motor->trace_count;
    }
    trace->next_index = motor->trace_next_index;
    trace->count = motor->trace_count;
}

static void monitor_motor(motor_control_t *motor, uint16_t requested_command)
{
    uint8_t status;
    bool healthy = check_driver_status(motor, &status);
    if (!healthy)
    {
        return;
    }

    uint16_t speed_deci_electrical_hz;
    bool read_ok = drv10975_read_speed(&motor->driver, &speed_deci_electrical_hz);
    if (!read_ok)
    {
        finish_motor(motor, MOTOR_I2C_ERROR);
        return;
    }

    /* Act on a valid speed reading before slower diagnostic reads can
     * delay the stop or hide overspeed behind a different bus error. */
    uint32_t electrical_rpm = (uint32_t)speed_deci_electrical_hz * RPM_PER_DECI_HZ;
    uint32_t rpm = electrical_rpm / motor->profile->pole_pairs;
    motor->debug->rpm = rpm;
    if (rpm >= motor->profile->max_rpm)
    {
        finish_motor(motor, MOTOR_OVERSPEED);
        return;
    }

    bool control_enabled = require_driver_control(motor);
    if (!control_enabled)
    {
        return;
    }

    drv10975_telemetry_t sample;
    read_ok = drv10975_read_telemetry(&motor->driver, &sample);
    if (!read_ok)
    {
        finish_motor(motor, MOTOR_I2C_ERROR);
        return;
    }

    save_telemetry(motor, &sample);
    record_kt_sample(motor, &sample, status, rpm);

    /* Check faults and overspeed before applying a change. Unchanged or
     * invalid requests cause no command writes; telemetry still runs. */
    bool request_valid = requested_command <= DRV10975_MAX_SPEED_COMMAND;
    bool command_changed = requested_command != motor->applied_speed_command;
    if (request_valid && command_changed)
    {
        bool command_written = write_speed_command(motor, requested_command);
        if (!command_written)
        {
            finish_motor(motor, MOTOR_I2C_ERROR);
            return;
        }
    }
    schedule_stage(motor, MOTOR_STAGE_MONITOR, MOTOR_POLL_DELAY_MS);
}

void motor_control_service(motor_control_t *motor)
{
    if (motor->stage == MOTOR_STAGE_IDLE)
    {
        return;
    }
    if (motor->stage == MOTOR_STAGE_STOP_RETRY)
    {
        bool retry_due = stage_is_due(motor);
        if (retry_due)
        {
            try_stop(motor);
        }
        return;
    }

    /* Use one snapshot so validation and the I2C write use the same value,
     * even if a debugger edits the request while the target is running. */
    uint16_t requested_command = motor->debug->requested_speed_command;
    motor->debug->speed_request_invalid = requested_command > DRV10975_MAX_SPEED_COMMAND;
    if (motor->debug->stop_requested || requested_command == 0U)
    {
        finish_motor(motor, MOTOR_STOP_REQUESTED);
        return;
    }

    bool due = stage_is_due(motor);
    if (!due)
    {
        return;
    }
    switch (motor->stage)
    {
        case MOTOR_STAGE_WAKE:
            poll_wake(motor);
            break;
        case MOTOR_STAGE_CHECK_DRIVER:
            prepare_configuration(motor);
            break;
        case MOTOR_STAGE_CONFIGURE:
            configure_motor(motor);
            break;
        case MOTOR_STAGE_WAIT_TO_START:
            start_motor(motor, requested_command);
            break;
        case MOTOR_STAGE_MONITOR:
            monitor_motor(motor, requested_command);
            break;
        default:
            finish_motor(motor, MOTOR_CONFIGURATION_ERROR);
            break;
    }
}
