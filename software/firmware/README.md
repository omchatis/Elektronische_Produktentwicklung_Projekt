# Laser deflection system firmware

PlatformIO builds this C firmware for the STM32G431 using CMSIS. The
`laser_g431` environment starts Motors 1 and 2, reads Encoders 1 and 2, and
initializes the laser switch off.

```sh
pio run -e laser_g431
```

## Where to read and change the code

| File | Responsibility |
| --- | --- |
| `src/main.c` | Initialize the application, service it, and idle between passes. |
| `src/app/application.c` | Connect the active motor, encoder, and laser instances to their board and debugger records. |
| `src/app/motor_control.c` | Sequence wake, configuration, startup, monitoring, and stop for one motor. |
| `src/app/motor_profile.c` | Set each motor's command, speed ceiling, pole pairs, and DRV10975 register values. |
| `src/drivers/drv10975.c` | Send chip commands, verify configuration, and decode telemetry. |
| `src/drivers/stm32_i2c.c` | Transfer bytes to a 7-bit address with a timeout for the selected bus. |
| `src/drivers/stm32_gpio.c` | Configure individual pins and write output levels without changing neighboring pins. |
| `src/board/motor_board.c` | Configure I²C2/I²C3, SPEED, DIR, and FG pins. Count each motor's FG edges in the shared EXTI interrupt. |
| `src/board/timebase.c` | Provide the millisecond clock used for deadlines. |
| `src/app/encoder_control.c` | Poll one encoder, validate magnet diagnostics, and publish angle data. |
| `src/drivers/as5048a.c` | Read pipelined AS5048A frames, check parity, and clear communication errors. |
| `src/drivers/stm32_spi.c` | Exchange bounded 16-bit SPI frames with chip-select setup and hold timing. |
| `src/board/encoder_board.c` | Configure Encoder 1 on SPI1 with PA4 chip select and Encoder 2 on SPI2 with PB12 chip select. |
| `src/app/laser_control.c` | Apply one laser's on/off request and publish its output state. |
| `src/board/laser_board.c` | Configure the PB4 laser switch and update its output latch. |

Startup drives the laser, SPEED, and DIR outputs low before starting SysTick.
The timed services start only after SysTick initializes successfully.

After reset, the motor service wakes the driver and sets its command to zero.
It checks driver status, configures one register per pass, and checks status
again after the startup wait. An active fault at that point prevents startup. The
DRV10975 handles alignment, open-loop acceleration, and closed-loop handoff.
The STM32 checks for faults, overspeed, and loss of the driver's sleep-disable
setting. It checks speed before reading the rest of the telemetry. The wake
retry delay, lock recovery wait, and poll interval use timestamps so other
devices can run between steps. Each I²C transaction is synchronous and bounded.

When a debugger is attached, the idle function keeps the CPU awake for
reliable background SRAM reads. This increases power use during debugging.
Standalone execution uses `WFI` to sleep between interrupts.

## Motor register settings

Each motor profile uses the same DRV10975 register layout. The groups
`MotorParam1` through `SysOpt9` and their field names match the datasheet's
register map. Edit the field as an unshifted binary code. Within `SysOpt7`,
`.ClsLpAccel = 0b101` selects 0.19 VCC/s and
`.ClsLpAccel = 0b111` selects 0.045 VCC/s.

Set a field to `DRV10975_KEEP` to preserve its current value on the driver.
Set every field explicitly, since C initializes omitted fields to zero
and zero is a valid code. The driver validates codes, combines edits that
share an address, and preserves the other bits. It writes only registers
whose values need to change and verifies each change by reading it back.

`KEEP` uses the value already in the driver. This is normally the value
loaded from EEPROM at driver power-on. If only the STM32 resets, the driver
can still hold a previous volatile setting. Profile edits apply to volatile
registers. The firmware checks that this board's regulator stays at 3.3 V.

## Debugger watches

Expand `motor1_debug` or `motor2_debug` in the debugger. Both records have
the fields below; replace `motor1_debug` with `motor2_debug` for Motor 2.

| Watch | Meaning |
| --- | --- |
| `motor1_debug.state`, `.fault` | Run state and the driver's fault code. |
| `motor1_debug.requested_speed_command` | Writable drive command, 0 to 511. Initialized from the motor profile. Zero stops the run. |
| `motor1_debug.applied_speed_command` | Last successfully written command, on the 0 to 511 scale. Initially zero before driver wake. |
| `motor1_debug.speed_request_invalid` | True if the active run's request is above 511. The previous command is retained. |
| `motor1_debug.speed_command`, `.buffered_command` | Driver telemetry on the separate 0 to 255 scale; these fields are readbacks. |
| `motor1_debug.rpm` | Driver speed readback converted using the profile's pole-pair count. In open loop, check actual shaft motion separately. |
| `motor1_debug.closed_loop_fg_edges` | Falling FG edges recorded by the board and copied at each poll or stop. With `FGOLsel = 0b01`, repeated edges indicate that the driver entered closed loop. |
| `motor1_debug.phase_current_ma`, `.peak_phase_current_ma`, `.current_raw_at_peak` | The last complete sample, highest sampled conversion, and the raw code associated with the peak. |
| `motor1_debug.config.before[3]`, `.config.after[3]` | Register `0x23` before and after its update. Array index zero is register `0x20`. |
| `motor1_debug.config.verified_count`, `.config.expected` | Number of verified registers and the target value for the current update. On failure, use these with `last_driver_register`. |
| `motor1_debug.kt_trace` | Last 64 complete polls with elapsed time, raw `MotorKt1/2`, RPM, FG count, status, and buffered command. |
| `motor1_debug.last_driver_register`, `.i2c_failure`, `.stop_i2c_failure` | The register at exit, the original failed transfer, and any failure when sending the stop command. |
| `motor1_debug.stop_requested`, `.stop_attempts`, `.stop_acknowledged` | Set the request to `true` and resume execution. The counter includes retries. The acknowledgement shows whether both speed-zero writes completed. |
| `motor1_debug.pause_after_wake` | Optional measurement breakpoint. Set at `main()` with the motor phases disconnected. |

Halting the STM32 leaves the DRV10975 on its last command. Let the firmware
execute to service a debugger stop request.

To change the drive command, restart the debug session to build and flash,
resume until application initialization has finished, then pause and enter:

```gdb
set variable motor1_debug.requested_speed_command = 100
```

Resume with F5. The service applies a changed command after the next
successful monitoring poll (normally about every 20 ms plus transfer time),
after checking faults and the RPM ceiling. The driver's configured ramp
settings still apply. Requests are per motor instance and use the 0 to 511
drive scale, not an RPM target. Inspect `applied_speed_command` to confirm
both command bytes were sent. An I²C failure invokes the stop path.

Values above 511 are rejected and set `speed_request_invalid`; a running
motor keeps its last command and continues monitoring. An invalid request
before startup delays the drive command until corrected. Setting the
request to `0`, or setting `stop_requested`, ends the run. After a stop,
overspeed, or fault, the firmware sends only zero. If the stop write fails,
it retries with a 100 ms wait between attempts. The original result stays
in `state`. Restart the firmware to begin another run and restore the
profile's command.

With I²C override active, the driver ignores the SPEED input. A successful
stop acknowledgement confirms the writes. Physical stopping during a
persistent communication failure requires a hardware path to remove drive.

After a fault, run `p motor1_debug.kt_trace`. If the trace is full,
`next_index` points to the oldest sample, and the order wraps at the end
of the array. Otherwise, the first `count` entries are valid in order.
`fault_elapsed_ms` records when the running firmware saw the driver fault.
Each `kt_raw` is the combined register value. Divide by 2884 for V/Hz.
With `Kt = 0x07` and a loaded `KtLckThr = 3`, raw values below 7 or
above 28 fall outside the configured Lock2 window.

## Motors 1 and 2

The board wiring follows schematic sheet 3:

| Signal | Motor 1 | Motor 2 |
| --- | --- | --- |
| I²C peripheral | I²C2 | I²C3 |
| SCL / SDA | PA9 / PA8, AF4 | PC8 / PC9, AF8 |
| SPEED / DIR | PA0 / PC6 | PA1 / PC7 |
| FG falling-edge input | PC11 / EXTI11 | PC12 / EXTI12 |

Both drivers use address `0x52` on separate buses, with HSI16 kernel clocks
and a 5 ms transfer deadline. A failed transfer can spend up to another 1 ms
waiting for STOP before the firmware resets the local I²C controller.
The shared EXTI15_10 handler checks both
pending lines independently, so simultaneous edges increment both counters.
Stopping one motor masks only its own FG line.

The board powers each motor's I²C pull-ups from its driver. If both bus
lines read low during wake, the firmware raises SPEED to wake that driver.
It drops SPEED once the driver accepts the sleep-disable write or the wake
attempt times out. Verify the wake sequence with the motor phases disconnected.

`motor1_profile` and `motor2_profile` are separate editable profiles. Motor 2
initially uses Motor 1's settings: command 80, six pole pairs, and a 10000 RPM
stop threshold. This assumes matching motors; verify the Motor 2 parameters
on hardware before tuning its profile. Both motors begin startup after reset.
Each has its own speed request, stop request, faults, telemetry, and trace.
After a fault the affected motor receives zero commands while the other
services continue.

## Encoders 1 and 2

Both encoders use the AS5048A SPI interface on the schematic's ENC1 and ENC2
connectors. Encoder 1 uses SPI1: PA4 is CSn, PA5 is SCK, PA6 is MISO, and PA7
is MOSI. Encoder 2 uses SPI2: PB12 is CSn, PB13 is SCK, PB14 is MISO, and PB15
is MOSI. Both run in mode 1 at 500 kHz with the current 16 MHz APB2/APB1 clocks.
A separate CSn pulse surrounds each 16-bit frame. The driver uses four
frames to read diagnostics, magnitude, and angle and checks parity and EF.
It reads the Clear Error Flag register after a sensor communication error.

Each encoder service runs alongside both motor services. It reads angle,
magnitude, and diagnostics every 5 ms after an initial 50 ms wait. Polling
can be delayed by another foreground service. Each SPI frame has a 2 ms
SysTick deadline. The cycle counter sets chip-select timing to 1 µs, and a
stalled cycle counter causes a timing error when the deadline expires.

Inspect `encoder1_debug` and `encoder2_debug` while turning each shaft.
The records have identical fields and independent counters and diagnostics.

| Watch | Meaning |
| --- | --- |
| `.state`, `.angle_valid` | Expect `ENCODER_READY` and `true` for a usable angle. |
| `.angle_raw` | 14-bit mechanical angle, 0 to 16383 per turn. |
| `.angle_mdeg` | Angle in millidegrees. Divide by 1000 for degrees. |
| `.diagnostics_valid` | The latest poll returned a complete sample. Check before using the magnet diagnostics. |
| `.OCF` | Offset compensation finished. Must be true. |
| `.COF` | CORDIC overflow. A set flag makes the angle invalid. |
| `.CompLow`, `.CompHigh` | Magnetic field high and low warnings respectively. |
| `.agc`, `.magnitude`, `.diagnostics` | Magnetic-field and sensor diagnostic readbacks. |
| `.error`, `.last_register`, `.last_response`, `.spi` | Protocol error and latest SPI transfer diagnostic. |
| `.error_clear_error` | Error from the Clear Error Flag exchange, when the sensor set EF. |
| `.error_flags`, `.error_flags_valid` | Valid error-register bits 2/1/0 mean parity/invalid command/framing. |
| `.valid_samples`, `.failed_samples`, `.last_valid_ms` | Successful samples, rejected polls, and time of the latest valid angle. |

On a failed poll, `angle_valid` becomes false and the service retries after
20 ms. Angle fields retain the last valid reading. Missing OCF or magnetic
warnings also invalidate the reading. Each encoder reports absolute angle
against its sensor's stored zero reference.

## Laser on/off control

The schematic connects PB4 (`LASER_C`) through R11 to Q2's gate. A high
output turns Q2 on, connecting `LASER-` to ground. A low output turns it
off. J6 pin 1 is fixed 5 V, pin 2 is fixed 3.3 V, and pin 3 is the switched
`LASER-` return. Use the positive supply appropriate for the laser module
and pin 3 for its negative connection. This switch does not regulate diode
current; use a laser module with its own suitable current driver.

The board initializes the output low before starting the timebase or other
devices. Each application start also clears the enable request. R12 pulls
Q2's gate low during reset. The laser service applies requests once per
foreground pass without a delay; other services can delay the next pass.
This stage provides steady on/off control, with no PWM brightness control
or automatic motor/encoder interlock.

Add `laser1_debug` to Cortex Live Watch. To turn the laser on from the
Debug Console, pause, enter the command below, and resume with F5:

```gdb
set variable laser1_debug.enable_requested = 1
```

To turn it off, set the same field to `0` and resume. `output_enabled` and
`state` show the applied GPIO latch (`LASER_OFF` or `LASER_ON`), not measured
light output. Halting the debugger leaves the output at its last level;
an off request needs running firmware to take effect.

## Live Watch

Open the firmware folder itself in VS Code so `${workspaceFolder}` points
to the directory containing `platformio.ini`. Install the recommended
PlatformIO and Cortex-Debug extensions. Set `cortex-debug.armToolchainPath`
to the directory containing Arm objdump and nm, and `cortex-debug.gdbPath`
to a compatible GDB executable. Put machine-specific paths in your user
settings or ignored `.vscode/settings.json`. For example, with MSYS2's
UCRT64 multiarchitecture GDB and PlatformIO's Arm binary tools:

```json
{
    "cortex-debug.armToolchainPath": "C:/Users/YOUR_USER/.platformio/packages/toolchain-gccarmnoneeabi/bin",
    "cortex-debug.gdbPath": "C:/msys64/ucrt64/bin/gdb-multiarch.exe"
}
```

Use a toolchain with GDB 9 or newer for Cortex-Debug 1.12.1; this setup was
checked with MSYS2 multiarchitecture GDB 18.1, since the project's
PlatformIO compiler package contains an older GDB. Use `gdb-multiarch.exe`
for the ARM target; the ordinary MSYS2 `gdb.exe` is a different debugger.
The shared launch uses
PlatformIO's default `${userHome}/.platformio` package directory for
OpenOCD and the device SVD. Adapt those paths if your PlatformIO core
directory differs.

Select the `Encoder Live Watch` launch configuration in VS Code's
Run and Debug view. Launch it, then resume past the breakpoint at `main()`.
In the **Cortex Live Watch** panel, add `encoder1_debug.valid_samples`,
`encoder1_debug.angle_raw`, `encoder1_debug.angle_valid`, and
`encoder1_debug.state`. The counter should rise while the target runs, and
the angle should follow shaft movement. The panel is configured for five
updates per second. The ordinary Variables and Watch panels update on halt.

The shared launch configuration uses Cortex-Debug, native ST-Link DAP, and
the installed Arm GDB. Its preparation task starts GDB before the debug
adapter's startup timeout. Git tracks `.vscode/launch.json`, `tasks.json`,
and `extensions.json`. Machine-specific `settings.json` and generated
`c_cpp_properties.json` remain ignored. The shared launch contains the
custom Cortex-Debug configuration; PlatformIO may add its generated
debug configurations when rebuilding its IDE configuration.

## Service timing and hardware checks

Every foreground pass services the laser, Motor 1, Encoder 1, Motor 2,
and Encoder 2 in that order. Transfers are synchronous and bounded, so the
5 ms encoder and 20 ms motor poll intervals measure the wait between polls.
Motor configuration handles one register per pass.
Measure the combined service time on the board, including a disconnected
device, before relying on a particular sampling rate.

On hardware, check both encoders' sample counters and angles, both motors'
startup and FG counters, simultaneous FG edges, and stopping each motor
independently. Disconnect each device in turn and confirm its error handling
while the other devices continue. A successful build does not verify these
electrical and timing behaviors.

## Adding hardware later

Another I²C device can use the same transport with its own address on a
compatible bus. Its device driver should define its own transaction
sequence and registers. The board provides the bus, and the application
decides when to service the device.

## Firmware knowledge graph

`graphify-out/graph.html` is the interactive firmware graph;
`graphify-out/GRAPH_REPORT.md` describes its communities and central functions,
and `graphify-out/graph.json` contains the graph data. The graph indexes C
code using local AST extraction; it does not index the reference PDFs.
Run `graphify update .` after changing code, then `graphify export html`
to refresh the interactive view.
