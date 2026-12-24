# Line follower robot, C version (STM32F411CE Black Pill)

Bare-metal C, no libraries beyond the chip's own header files. The control loop runs
1000 times a second, the motor PWM is 20 kHz and the line sensors are read by the ADC
through DMA, so the processor only does control work.

## Wiring

| Part | Pins |
| --- | --- |
| Line sensors QTR-8A, S1..S8 | PA0, PA1, PA2, PA3, PA4, PA5, PA6, PA7 |
| Motor driver TB6612FNG, left motor | PWMA PB0, AIN1 PB12, AIN2 PB13 |
| Motor driver TB6612FNG, right motor | PWMB PB1, BIN1 PB14, BIN2 PB15 |
| Encoders, left A/B | PA8 / PA9 (timer 1) |
| Encoders, right A/B | PB6 / PB7 (timer 4) |
| LED | PC13 (on when the pin is low) |

STBY of the driver is tied high. Power the driver from the battery, never from USB.
Never connect USB and the battery at the same time.

## Build and flash

Needs the ARM GNU toolchain (`arm-none-eabi-gcc`), `make` and `python3` with `numpy`.

```
make TOOL_DIR=/path/to/arm-gnu-toolchain/bin/    # build firmware.elf / .bin
make flash-stlink                               # with an ST-Link
make flash-dfu                                  # with the board in DFU mode (BOOT0 to 3V3, reset)
```

The build must end without a single warning. The compiler flags are strict on purpose.

## First run: five checks

1. **Wheel direction.** During the calibration spin the left wheel turns forwards, then
   backwards. If a wheel turns the wrong way, set its `invert` entry to `-1` in `main.c`.
2. **Sensor order.** If the robot follows the line but steers away from sharp corners,
   set `line_sign` to `-1` in `main.c` (sensor 1 is then on the other side).
3. **Speed.** `FULL_SPEED` in `main.c` is the encoder counts per millisecond a wheel
   makes at full power. Lift the wheels, set full power, read `enc_total`, fix the number.
4. **Counts per metre.** `counts_per_m` is `COUNTS_PER_TURN / (wheel circumference)`.
   It is 880 / (pi * 0.030 m) for a 30 mm wheel and 880 counts per turn.
5. **Track width.** `track_width` is the distance between the wheels in metres.

## LED signals

| LED | Meaning |
| --- | --- |
| On | Calibration spin (about 2 s) |
| Blink 8 times a second | Ready, waiting (1.5 s) |
| Short flash every second | Running |
| 1 blink, pause | No line found during the calibration spin |
| 2 blinks, pause | A wheel turned but its encoder did not count |
| 3 blinks, pause | Stall: a wheel is powered but does not turn |
| 4 blinks, pause | Battery low (the 3.3 V rail sags) |
| 5 blinks, pause | Line lost for 3 seconds |

## Tuning order

Change one number at a time and drive the same track after each change.

1. `FULL_SPEED` first (it scales everything).
2. `BASE` speed (0.55 of full speed).
3. `KP` (steering strength), then `KD` (damping, about 12 times `KP`).
4. `LOCK_SPEED` (speed round sharp corners) and `LOCK_RADIUS`.
5. Only then `SEARCH_STEER`, `HOLD`, `GAP`, `FLIP` for line recovery.

All of these live in `src/control.c` in `lfr_cfg_defaults()`, except `FULL_SPEED`,
`invert`, `line_sign`, `track_width` and `counts_per_m`, which are in `src/main.c`.

## Simulator (no robot needed)

```
make sim      # 17 tracks: straight, gaps, S-curves, arcs, zigzag, corners down to 15 degrees, crossings
make sweep    # 204 runs: speeds, motor polarity, noise, sensor order, chassis sizes, fault cases
```

Both must print `PASS` for every run. Run them after every change to `control.c`.

## Safety

- The robot starts driving by itself about 3.5 seconds after power-up. Put it on the line,
  then connect the battery.
- The motors are switched off on every fault, and the wheels are allowed to coast for
  3 milliseconds before they reverse, which protects the gearbox.
- Stop the robot by switching the power off. USB must never be plugged in while the
  battery is connected.
