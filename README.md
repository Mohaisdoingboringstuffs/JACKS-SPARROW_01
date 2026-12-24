# Line follower robot, MicroPython version (STM32F411CE Black Pill)

One file, `main.py`. It uses the same control method as the C version: one control step
every millisecond, a fast wheel speed loop, a line search when the line disappears and
a "lock" that swings the robot round sharp corners (down to 15 degrees) without stopping.

The maths in `main.py` uses whole numbers only (fractions are stored multiplied by 256,
called Q8 in the comments). Nothing is created inside the control step, so the garbage
collector never interrupts a run.

## 1. Install MicroPython on the board (once)

1. Download the firmware for the **WEACT_F411_BLACKPILL** board from
   <https://micropython.org/download/WEACT_F411_BLACKPILL> (version 1.29.0 or newer).
   Use the default build, not a variant with "FLASH" in its name (those expect a flash chip
   that this board does not have).
2. Put the board in DFU mode: jump BOOT0 to 3V3, press reset. Copy the `.dfu` file with
   [STM32CubeProgrammer](https://www.st.com/en/development-tools/stm32cubeprog.html) or
   with `dfu-util -a 0 -d 0483:df11 -D firmware.dfu`, or flash the `.hex` file with an ST-Link.
3. Put the BOOT0 jumper back to 0 and press reset.

## 2. Copy the program

With `mpremote` (`pip install mpremote`) and the board connected over USB:

```
mpremote cp main.py :main.py
```

Or use Thonny: open `main.py`, choose the interpreter "MicroPython (STM32F411CE)" and
"Save as" to the board. Press reset: the robot starts by itself.

## 3. First run: five checks

All settings are in the block "1. SETTINGS" at the top of `main.py`.

1. **Wheel direction.** During the calibration spin the left wheel turns forwards, then
   backwards. If a wheel turns the wrong way, set `INVERT_L` or `INVERT_R` to `-1`.
2. **Sensor order.** If the robot steers away from corners, set `LINE_SIGN` to `-1`.
3. **Speed.** `FULL_SPEED` is the encoder counts per millisecond a wheel makes at full
   power (9 for the motors of the design). Lift the wheels to measure it.
4. **Wheel size.** `WHEEL_MM` and `COUNTS_PER_TURN` (880 for the motors of the design).
5. **Track width.** `TRACK_MM` is the distance between the wheels.

## LED signals

| LED | Meaning |
| --- | --- |
| On | Calibration spin (about 2 s) |
| Blink 8 times a second | Ready, waiting (1.5 s) |
| Short flash every second | Running |
| 1 blink, pause | No line found during the calibration spin |
| 2 blinks, pause | A wheel turned but its encoder did not count |
| 3 blinks, pause | Stall: a wheel is powered but does not turn |
| 4 blinks, pause | Battery low |
| 5 blinks, pause | Line lost for 3 seconds |

## Tuning

Change one number at a time. `BASE_PM` is the cruise speed in per mille of full speed;
`KP` and `KD` are the steering strength and damping (multiples of 1/256, so 256 means 1.0);
`LOCK_SPEED_PM` and `LOCK_RADIUS_MM` set how fast the robot takes sharp corners;
`HOLD_TICKS`, `GAP_TICKS` and `FLIP_TICKS` control the search for a lost line.

## Test without a robot

```
python3 tools/smoke_test.py
```

This runs `main.py` on a PC with fake hardware and checks that it calibrates, waits
and then follows a line without stopping.

## Limits of this version

- It was tested on a PC with fake hardware, not on a real board. Check the timing of the
  control step on your board before a race (see the explanation document, section
  "MicroPython: checking the speed").
- MicroPython is slower than C. If the step takes longer than one millisecond on the
  board, the C version is the faster choice.
- The line sensors are read one after the other, not through DMA as in the C version.
