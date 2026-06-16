# self-balancing-robot

C firmware (ESP-IDF) for the **BalanceBot Simple v3** two-wheel self-balancing robot:
ESP32-C3 SuperMini, MPU6050 IMU, TB6612FNG motor driver, two Adafruit #3777 TT gear
motors on ~50 mm wheels, six-AA pack, separate regulators for motors and ESP32.
**No wheel encoders.**

> **Status: untested on hardware.** The firmware builds and its control logic passes
> host tests, but it has never run on the robot. The pin map is the *intended* wiring,
> the sensor orientation is a placeholder, and the gains come from simulation only.
> Motor outputs are compiled out until you enable them (see
> [Commissioning](#commissioning)). Without encoders the robot can at best stay
> upright; **it cannot hold a position** and will wander.

## What is and is not validated

| Claim | Basis | Hardware-validated? |
|---|---|---|
| Chassis geometry, mass ≈ 471 g, centre of mass ≈ 101 mm above the axle | CAD (`BalanceBot_Simple_v3`), assumed component masses | No, nothing weighed |
| Balance point ≈ 3.2° forward lean (1.5–4.9° over battery travel) | Offline Python simulation of the CAD | No |
| First chassis/floor contact ≈ 49° forward, ≈ 59° backward | CAD tessellation | No |
| Small-tilt recovery with an IMU-only PID | Offline simulation, perfect angle assumed | No |
| Firmware builds for ESP32-C3 | `idf.py build`, ESP-IDF v5.5.6 | Not flashed |
| Control law, fault handling, command parser | Host tests in `firmware/test/host` | No (logic only) |
| GPIO map, IMU orientation, motor directions, gains, trim | Chosen / provisional / simulated | **No** |

Read the simulations pessimistically. The original study reports that
its controller falls with a 1° balance-point error, 20 ms of extra delay, or a 10°
starting tilt. The host tests add a sensor effect the study left out (the accelerometer
also feels the robot's own acceleration) and get a similar picture: the shipped gains
stay up from ±4° while rolling about 0.6–0.75 m, and fall with a 0.5° trim error or
8 ms of extra delay. Treat every number as a starting point for tuning.

## Repository layout

```
firmware/
  main/bb_config.h          Central configuration: pins, I2C, orientation, PWM, gains, thresholds
  main/                     ESP-IDF layer: MPU6050 driver, TB6612 driver, control task, console
  components/bb_core/       Hardware-independent core: estimator, PID, safety state machine, parser
  config_examples/          Example overrides: alternate wiring, UART console, IMU orientations
  test/host/                Native tests for bb_core, incl. a simulated plant
  sdkconfig.defaults        Target esp32c3, native USB console, 1 kHz tick
```

## Wiring

No wiring documentation existed before this firmware. The table is the wiring this
project **intends** to use, as configured in `firmware/main/bb_config.h`. Wire the robot
to it, or change the file to match the robot. It has not been checked against hardware.

| Signal | ESP32-C3 GPIO | Connects to | Notes |
|---|---|---|---|
| I2C SDA | 8 | MPU6050 SDA | Strapping pin, must idle high: the breakout's pull-up does that. Also the SuperMini LED. |
| I2C SCL | 9 | MPU6050 SCL | Strapping pin and the BOOT button. Do not press BOOT while running. |
| Left PWM | 0 | TB6612 PWMA | 20 kHz |
| Left IN1 / IN2 | 1 / 3 | TB6612 AIN1 / AIN2 | |
| Right PWM | 4 | TB6612 PWMB | |
| Right IN1 / IN2 | 5 / 6 | TB6612 BIN1 / BIN2 | |
| Standby | 7 | TB6612 STBY | Add a ~10 kΩ pull-down to GND so the driver is off during reset. |
| (spare) | 10 | – | |
| USB | 18 / 19 | USB-C connector | Console and flashing. Not available as GPIO. |

Other connections:

- **TB6612**: AO1/AO2 → left motor, BO1/BO2 → right motor. VM ← motor regulator (5 V).
  VCC ← 3.3 V. GND common with the ESP32.
- **MPU6050**: VCC ← 3.3 V, GND, AD0 low or open (address 0x68).
- **Power** (from the mechanical README): six-AA pack → switch → fuse → motor regulator
  → TB6612 VM, with the 820 µF capacitor on the motor rail and a 220 nF capacitor across
  each motor's terminals. The ESP32 runs from its own regulator. All grounds joined.
  Never connect the pack directly to the 3–6 V motors.
- Check before powering the ESP32 from its regulator and USB at the same time: whether
  your SuperMini isolates the USB 5 V from the 5 V pin has not been verified here.

Left = the robot's −X side, right = +X, as seen from behind the robot looking toward its
front (the embossed `+Y`).

## Axis conventions

Body frame, identical to the CAD: **+X toward the right wheel** (shaft axis),
**+Y front**, **+Z up**.

- **Pitch is positive when the top of the robot leans toward the front (+Y).**
  From the accelerometer: `pitch = atan2(-a_y, a_z)`. Upright reads `a_z ≈ +1 g`.
- **Pitch rate is positive when tipping forward**: `rate = -(gyro_x - bias_x)`.
- **A positive motor command drives the wheels toward the front**, i.e. under a
  forward-leaning body. `error = pitch - trim`, `u = kp·error + I + kd·rate`.
- `u`, `left`, `right` are normalised duty, −1…+1 of the motor rail.

Mapping the MPU6050 chip axes onto this frame is section 4 of `bb_config.h`; ready-made
cases are in `firmware/config_examples/imu_orientation_examples.h`. Motor direction is
`BB_CFG_MOTOR_LEFT_INVERT` / `RIGHT_INVERT` (or `set linv` / `set rinv` at runtime).

## Dependencies

- [ESP-IDF](https://docs.espressif.com/projects/esp-idf/en/stable/esp32c3/get-started/)
  v5.5.x with the `esp32c3` toolchain (built here with v5.5.6). No extra components.
- For the host tests only: a native C compiler (`gcc`) and a POSIX shell.

## Building and flashing

From an ESP-IDF terminal (after `export.bat` / `export.ps1` / `. export.sh`):

```
cd firmware
idf.py build
idf.py -p <PORT> flash monitor
```

The target (`esp32c3`) and the native-USB console come from `sdkconfig.defaults`; the
generated `sdkconfig` is not committed. `<PORT>` is the SuperMini's USB serial port
(`COMx` on Windows). If flashing cannot connect, hold **BOOT** while plugging in the
board, then flash again. Leave the monitor with `Ctrl+]`.

For a C3 board with a USB-UART bridge instead of native USB, see
`config_examples/sdkconfig.uart0_console`. To try different pins without editing
`bb_config.h`, see `config_examples/board_override_example.h`.

## Serial console

Open the monitor, press Enter. Commands are case-insensitive, one per line.

| Command | Effect |
|---|---|
| `help`, `?` | Command list |
| `status`, `s` | State, faults, IMU health, pitch, body-frame accel/gyro, motor output, loop timing |
| `cal` | Reset and reconfigure the MPU6050, then measure gyro bias for 2 s. Robot must be still. |
| `arm` | Start balancing. Needs: calibrated, IMU healthy, pitch within `armwin` of `trim`, motors enabled in the build. |
| `stop`, `disarm`, `x`, or an **empty line** | Motors off immediately. Also aborts `cal` and `test`. |
| `clear` | Clear a latched fault. Returns to a motors-off state; never arms. |
| `zero` | Set `trim` to the current pitch (disarmed, calibrated). |
| `get` | List tunable parameters with ranges |
| `set <name> <value>` | Change a parameter. Not saved across reset. |
| `tel <hz>` | Telemetry rate, 0–50 Hz, 0 = off |
| `test <l\|r\|b> <duty> [ms]` | Open-loop pulse on left / right / both, \|duty\| ≤ 0.6, ≤ 3000 ms (default 1000) |

Parameters (`set`): `kp`, `ki`, `kd`, `trim`, `outlim`, `ilim`, `deadband`, `tau` can be
changed while armed; `tiltlim`, `armwin`, `linv`, `rinv` only while the motors are off.
Tuned values are lost on reset: copy them into `bb_config.h` when you are happy.

Telemetry lines:

```
$T,<ms>,<state>,<faults_hex>,<pitch_deg>,<rate_dps>,<u>,<left>,<right>,<dt_us>
```

`dt_us` is the measured control period (target 4000). Lines starting with `#` are
replies and notices, including unprompted ones when a calibration finishes or a fault
trips.

### States and faults

`IDLE` (not calibrated) → `cal` → `CALIBRATING` → `READY` → `arm` → `ARMED`.
`MOTOR_TEST` is the timed `test` pulse. Any fault goes to `FAULT`, which is latched.

| Fault (hex bit) | Trips when | Checked in |
|---|---|---|
| `TILT` (01) | \|pitch − trim\| > `tiltlim` (default 30°) | ARMED |
| `IMU_READ` (02) | 2 consecutive failed I2C reads | READY, ARMED |
| `IMU_STALE` (04) | newest good sample older than 12 ms, or 50 identical samples in a row | READY, ARMED |
| `IMU_RANGE` (08) | \|accel\| outside 0.2–3.5 g for 25 samples | READY, ARMED |
| `LOOP_TIMING` (10) | 2 consecutive periods > 6 ms, one period > 12 ms, or the loop watchdog | ARMED, MOTOR_TEST |
| `CONFIG` (20) | invalid orientation map or thresholds | boot; cannot be cleared |

On any fault the driver is put in standby with all outputs low in the same control tick.
The robot **never re-arms by itself**: `clear`, then (after an IMU fault) `cal`, then
`arm`. After reset or power-up the motors are always off and the state is `IDLE`.

A second, independent check runs in the timer task: if the control task misses 5 ticks
(20 ms), it forces STBY and the direction pins low directly.

There is no radio. The stop command needs the USB cable; without it, the only stop is
the power switch. Keep the switch reachable.

## Configuration

Everything lives in `firmware/main/bb_config.h`, in numbered sections: hardware gate,
GPIOs, I2C/MPU6050, sensor orientation, motor direction and PWM, loop timing, estimator
and calibration, IMU health, controller defaults, safety thresholds, console. The build
fails if a pin is not a usable ESP32-C3 GPIO, if STBY is on a strapping pin, or if motor
outputs are enabled with a motor pin unassigned.

`BB_CFG_MOTOR_OUTPUT_ENABLE` ships as **0**. While it is 0 the TB6612 code is compiled
out: no motor pin is configured or driven, and `arm` / `test` are refused.

Controller summary: 250 Hz loop from a hardware timer, period measured every tick;
complementary filter (accelerometer + gyro, `tau` = 1 s, accelerometer ignored outside
0.8–1.2 g); PID on pitch with the gyro rate as the damping term, output clamp,
integral clamp plus conditional integration; optional deadband compensation
(`deadband`, 0 = off).

## Commissioning

Do the stages in order. Do not skip ahead because a stage "looks fine".

### Stage 0 – before power

1. Wire to the table above. Check continuity and that the motor rail and the 3.3 V
   rail are not shorted to each other or to ground.
2. Confirm the pull-down on STBY.
3. Leave `BB_CFG_MOTOR_OUTPUT_ENABLE` at 0.

### Stage 1 – IMU only, motors disconnected

Unplug both motors from the TB6612. Flash, open the monitor.

1. `status` should show `imu: ready WHO_AM_I=0x68`. If it shows another ID you have a
   clone chip: set `BB_CFG_MPU_WHOAMI_EXPECT` only after checking its datasheet matches
   the MPU6050 register map.
2. Hold the robot upright and still, `cal`. Expect `calibration ok` and state `READY`.
   `failed:moving` means it was not still; `failed:accel_norm` means the scale or the
   wiring is wrong.
3. Check orientation with `status` (or `tel 10`):
   - upright: `body accel` ≈ `x=0 y=0 z=+1`;
   - tip the top **forward** about 20°: `pitch` goes to about **+20**, `y` goes negative;
   - tip it **backward**: `pitch` negative;
   - roll it toward the right wheel: `x` changes, `pitch` barely moves;
   - while tipping forward, `rate` is positive.

   If any of these is wrong, fix section 4 of `bb_config.h` using
   `config_examples/imu_orientation_examples.h`, reflash, repeat. Do not continue
   until all five hold.
4. Watch `status` for a minute: `read_failures` should stay 0, `loop: max` should stay
   near 4000 µs, `overruns` should not climb.
5. Try `arm`: it must answer `motor outputs not configured`.

### Stage 2 – direction checks, wheels raised

Put the robot on a stand so **both wheels are off the ground and free**. Set
`BB_CFG_MOTOR_OUTPUT_ENABLE` to 1, rebuild, flash. Reconnect the motors. Battery on.

1. `test l 0.3`: only the **left** wheel turns, in the direction that would drive the
   robot **forward** (toward `+Y`). If the right wheel turns, the channels are swapped
   in the wiring or in `bb_config.h`. If it turns backward, `set linv 1`.
2. `test r 0.3`: same for the right wheel; `set rinv 1` if backward.
3. `test l -0.3`, `test r -0.3`: both reverse.
4. Find the deadband: raise the duty in small steps (`test b 0.05`, `0.08`, …) until the
   wheels just start to turn. Note the value; leave `deadband` at 0 for now.
5. Still on the stand: `cal` with the robot held upright, then `arm`. Tilt the robot
   forward by hand: both wheels must spin **forward**. Tilt backward: both reverse.
   If they spin the wrong way, stop; recheck stage 1 step 3 and the inversion flags.
6. Tilt it past 30°: the wheels must stop and the console must report a `TILT` fault.
   Bring it upright: the wheels must stay stopped. `clear`, and they still stay stopped
   until `arm`.
7. While armed, press Enter on an empty line: the wheels stop.
8. Write the working `linv` / `rinv` into `bb_config.h` and reflash.

### Stage 3 – supported balancing and tuning

Use a soft, level floor with at least a metre of clear space each way. Hold the robot
loosely by the top, or hang a slack cord from above, so it can roll and tilt a little
but cannot fall. Keep the USB cable slack and a hand near the power switch.

1. **Find the balance point.** Disarmed, `cal`, then hold the robot where it feels
   weightless fore-aft (neither falling forward nor back) and type `zero`. Simulation
   predicts a trim of a few degrees forward, but only this measurement counts. Repeat a
   few times; the values should agree within a fraction of a degree. In simulation a
   0.5° trim error is enough to make it fall.
2. **Start gentle.** `set ki 0`, `set kd 0`, `set kp 0.05`, `set outlim 0.5`. Hold it
   at the balance point, `arm`. It should push back weakly when you tilt it.
3. **Raise `kp`** in steps of about 0.02 until it holds itself for a moment and starts
   to oscillate quickly, then back off by a third.
4. **Add `kd`** from 0.002 upward to damp the oscillation. Too much shows up as buzzing
   or a gritty sound from the gearboxes.
5. **Add `ki`** from about 0.2 upward. With no encoders the integral term is what makes
   the robot drive under a persistent lean; too little and it runs away in one
   direction, too much and it sways slowly with growing swings.
6. If it creeps steadily one way, the trim is off: nudge with `set trim`. If small
   corrections do nothing until the error is large, set `deadband` to a little under
   the stage 2 value.
7. Raise `outlim` toward 0.9 once it is stable.
8. Use `tel 20` to watch `pitch`, `u` and `dt_us`. A `u` stuck at `±outlim` means the
   motors are out of authority.

The shipped gains (`kp 0.1745`, `ki 1.117`, `kd 0.0157`) are simulation output. They are
a reference for the order of magnitude, not a recipe.

## Limitations

- **No position or speed holding.** Nothing measures wheel motion. Even well tuned, the
  robot drifts, and a persistent push or a slope makes it accelerate until it falls.
  Holding a spot needs wheel encoders (hardware change) and an outer loop.
- The estimator trusts the accelerometer for the long-term angle, and the
  accelerometer cannot tell tilt from acceleration. This limits how well any
  IMU-only tuning can do.
- Left and right motors get the same command: no steering and no yaw control.
- No battery-voltage measurement: as the pack sags the effective gains drop.
- Tuned parameters are not stored; they revert to `bb_config.h` on reset.
- The TT gearboxes have backlash and the motors differ from each other; neither is
  modelled anywhere.
- Motor current is not measured. The TB6612 is rated 1.2 A continuous per channel and
  the motors can stall at about that; do not leave the robot pushing against an
  obstacle.

## Tests

```
sh firmware/test/host/run_tests.sh
```

Compiles `components/bb_core` natively with `-Wall -Wextra -Werror` and runs 28 tests
against the shipped `bb_config.h` values:

- orientation map validation, pitch and rate sign conventions, complementary filter;
- gyro calibration: bias recovery, rejection when moving / wrong scale / implausible bias;
- PID: proportional and damping signs, output limit, anti-windup, deadband, motor inversion;
- command parser, including rejecting near-miss arm commands;
- motors off at boot; arming requirements; disarm;
- every fault: tilt, read failure, stale, frozen, implausible data, loop overrun,
  watchdog, invalid configuration. Each one is checked to switch the motors off in the
  same tick and to stay latched through 8 s of perfect conditions;
- motor test pulse limits and timeout; parameter ranges;
- closed loop against a C port of the study's pendulum model: reproduces the study's
  ±5° recovery when given a perfect angle; shipped gains with a realistic accelerometer;
  a sensitivity report; reversed motor direction ends in a latched tilt fault.

These tests exercise logic. They do not exercise the I2C, PWM, GPIO, timer or USB code
on a real chip, real loop timing, or the real robot's dynamics.

## Mechanical design reference

Design data comes from the `BalanceBot_Simple_v3` CAD package (README,
`source/build_robot.py`, `reports/validation.json`) and the
`BalanceBot_Simple_v3_Physics` study. Those files are not in this repository.
