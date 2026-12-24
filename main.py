# main.py - line follower robot for the STM32F411CE "Black Pill" board, in MicroPython
#
# Wiring (the electrical design of the robot):
#   line sensors   Pololu QTR-8A, S1..S8   -> PA0..PA7
#   motor driver   TB6612FNG
#                    PWMA -> PB0  (timer 3, channel 3)  left motor
#                                      AIN1 -> PB12    AIN2 -> PB13
#                    PWMB -> PB1  (timer 3, channel 4)  right motor
#                                      BIN1 -> PB14    BIN2 -> PB15
#                    STBY is tied high on the board
#   encoders       left  A/B -> PA8/PA9  (timer 1)
#                  right A/B -> PB6/PB7  (timer 4)
#   LED            PC13, on when the pin is low
#
# The file has five parts:
#   1. SETTINGS   the numbers that describe the robot and how it should drive
#   2. HARDWARE   pins, timers and the ADC: what is connected where
#   3. STATE      what the controller remembers from one tick to the next
#   4. tick()     one control step: everything that happens in one millisecond
#   5. run()      calls tick() 1000 times a second
#
# Everything inside tick() is worked out with whole numbers.  Fractions are stored
# multiplied by 256, so 256 means 1.0 and 384 means 1.5 (the README calls this Q8).
# That is much faster than floating point on this chip, and tick() creates no new
# objects, so the garbage collector never stops the robot in the middle of a run.
#
# Put this file on the board as /main.py; it starts by itself at power-up.
# The LED then shows what the robot does (see "LED signals" in the README).

import time
import machine
import pyb
import stm
import gc
import micropython
from micropython import const

# ---------------------------------------------------------------------------
# 1. SETTINGS
# ---------------------------------------------------------------------------

# ---- the robot itself: check these on your own robot (README, "First run") ----
FULL_SPEED = const(9)              # encoder counts per tick (1 ms) a wheel makes at full power
COUNTS_PER_TURN = const(880)       # encoder counts for one turn of a wheel
WHEEL_MM = const(30)               # wheel diameter, millimetres
TRACK_MM = const(100)              # distance between the two wheels, millimetres
INVERT_L = const(1)                # -1 if the left wheel turns backwards for forward power
INVERT_R = const(1)                # -1 if the right wheel turns backwards for forward power
LINE_SIGN = const(1)               # -1 if sensor 1 (PA0) is on the robot's right instead of sensor 8
LINE_AUTO = const(1)               # 1: the calibration spin decides which reading is the line
LINE_IS_HIGH = const(1)            # only used when LINE_AUTO is 0: 1 = the line reads higher than the mat

# ---- speed, in per mille of full speed ----
BASE_PM = const(550)               # cruise speed
MAX_PM = const(1600)               # a wheel is never asked for more than this
CAL_PM = const(300)                # wheel speed during the calibration spin
LOCK_SPEED_PM = const(900)         # fastest wheel while swinging round a sharp corner
RAMP_TICKS = const(150)            # soft start: cruise speed is reached after this many ticks

# ---- steering: line error -> speed difference of the wheels ----
# Values marked "x256" are multiples of 1/256: 256 is 1.0, 3072 is 12.0.
KP = const(256)                    # x256: steering per sensor pitch of line error
KD = const(3072)                   # x256: steering per sensor pitch of change per tick
SLOW = const(128)                  # x256: cruise speed taken away per unit of steering
MIN_BASE = const(90)               # x256: the cruise speed never drops below this fraction of itself
SEARCH_STEER = const(307)          # x256: steering while looking for a lost line
SEARCH_FRAC = const(128)           # x256: fraction of cruise speed while looking
LOCK_RADIUS_MM = const(33)         # radius of the arc the robot follows round a sharp corner
LOCK_TURN_DEG = const(60)          # a corner may be called finished only after turning this far

# ---- how long the robot looks for a lost line, in ticks (1 tick = 1 ms) ----
HOLD_TICKS = const(10)             # keep steering this long when the line leaves at the side
GAP_TICKS = const(60)              # drive straight this long when the line vanishes underneath
FLIP_TICKS = const(500)            # then try the other side every this many ticks
LOST_TICKS = const(3000)           # stop after the line has been missing this long

# ---- line detection ----
MIN_SPAN_PM = const(100)           # per mille of full scale between mat and line for a sensor to count
DEAD = const(32)                   # a sensor weight (0..256) up to this is noise
MIN_SUM = const(128)               # no line when all weights (0..256 each) add up to less than this

# ---- the calibration spin and the pause after it ----
CAL_TICKS = const(2000)
WAIT_TICKS = const(1500)
ENC_MIN_COUNTS = const(300)        # each encoder must count this far during the spin

# ---- wheel speed loop: feed-forward and correction ----
WHEEL_KP_X16 = const(24)           # correction per count/tick of speed error, in sixteenths of the feed-forward (24 = 1.5)
WHEEL_KI_DIV = const(16)           # error memory grows by the feed-forward divided by this, per tick
I_MAX = const(400)                 # largest value of the error memory, in per mille of power
REV_COAST_TICKS = const(3)         # a wheel coasts this many ticks before it turns the other way
CAL_PWM_MAX = const(500)           # power limit during the calibration spin

# ---- protections ----
STALL_PWM = const(600)             # a wheel at this power that is not turning is stalled
STALL_TICKS = const(300)           # ... for this many ticks
VREF_PCT = const(3)                # percent rise of the internal reference that means the 3.3 V rail sagged
VREF_HITS = const(5)               # ... seen this many checks in a row (one check every 100 ticks)

# ---- fixed values of the program ----
NSENS = const(8)
ST_CALIB = const(0)                # spinning on the line, learning light and dark
ST_WAIT = const(1)                 # motors off, waiting for the start
ST_RUN = const(2)                  # following the line
ST_STOP = const(3)                 # motors off for good (fault)
F_NO_LINE = const(1)               # the calibration spin never crossed a line
F_ENCODER = const(2)               # a wheel turned but its encoder did not count
F_STALL = const(3)                 # a wheel is pushed hard but does not turn
F_LOW_CELL = const(4)              # the 3.3 V rail sagged: the battery is empty
F_LOST = const(5)                  # the line has been missing for LOST_TICKS
TICK_US = const(1000)              # one tick is one millisecond
PWM_DEADBAND = const(50)           # less power than this does nothing: the wheel coasts
WIDE = const(5)                    # a row of this many lit sensors is wider than a line

# ---- values worked out from the settings above ----
FULL8 = FULL_SPEED << 8                          # full speed in Q8 counts per tick
BASE8 = FULL8 * BASE_PM // 1000                  # cruise speed, Q8 counts per tick
MAX8 = FULL8 * MAX_PM // 1000                    # wheel target limit, Q8
CAL8 = FULL8 * CAL_PM // 1000                    # calibration wheel speed, Q8
WHEEL_FF = (256000 + FULL_SPEED // 2) // FULL_SPEED   # x256: power (per mille) per count/tick of target speed
WHEEL_KP = (WHEEL_FF * WHEEL_KP_X16 + 8) // 16   # x256: power per count/tick of speed error
WHEEL_KI = (WHEEL_FF + WHEEL_KI_DIV // 2) // WHEEL_KI_DIV   # x256: memory growth per tick and count/tick
I_MAX8 = I_MAX << 8
MIN_SPAN = 4095 * MIN_SPAN_PM // 1000            # least mat-to-line difference of a sensor, ADC counts
# how far the wheels must have travelled in opposite directions before a corner may be called finished
# (arc of LOCK_TURN_DEG at half the track width), in encoder counts x 4
LOCK_DEN = 360 * 7 * WHEEL_MM
LOCK_NEED4 = (LOCK_TURN_DEG * 22 * TRACK_MM * COUNTS_PER_TURN * 4 + LOCK_DEN // 2) // LOCK_DEN
LOCK_S = (TRACK_MM * 256 + LOCK_RADIUS_MM) // (2 * LOCK_RADIUS_MM)          # x256: track width / (2 x corner radius)
LOCK_VCAP = (FULL8 * LOCK_SPEED_PM * 256) // (1000 * (256 + LOCK_S))        # Q8: fastest wheel round a corner


def derive():
    """Work out the values that depend on the settings again (used after a setting is changed)."""
    global FULL8, BASE8, MAX8, CAL8, WHEEL_FF, WHEEL_KP, WHEEL_KI, I_MAX8
    global MIN_SPAN, LOCK_NEED4, LOCK_S, LOCK_VCAP
    FULL8 = FULL_SPEED << 8
    BASE8 = FULL8 * BASE_PM // 1000
    MAX8 = FULL8 * MAX_PM // 1000
    CAL8 = FULL8 * CAL_PM // 1000
    WHEEL_FF = (256000 + FULL_SPEED // 2) // FULL_SPEED
    WHEEL_KP = (WHEEL_FF * WHEEL_KP_X16 + 8) // 16
    WHEEL_KI = (WHEEL_FF + WHEEL_KI_DIV // 2) // WHEEL_KI_DIV
    I_MAX8 = I_MAX << 8
    MIN_SPAN = 4095 * MIN_SPAN_PM // 1000
    LOCK_NEED4 = (LOCK_TURN_DEG * 22 * TRACK_MM * COUNTS_PER_TURN * 4 + 360 * 7 * WHEEL_MM * 500) // (360 * 7 * WHEEL_MM * 1000)
    LOCK_S = (TRACK_MM * 256 + LOCK_RADIUS_MM) // (2 * LOCK_RADIUS_MM)
    LOCK_VCAP = (FULL8 * LOCK_SPEED_PM * 256) // (1000 * (256 + LOCK_S))


# ---------------------------------------------------------------------------
# 2. HARDWARE
# ---------------------------------------------------------------------------

PWM_PERIOD = const(4800)            # timer 3 counts 0..4799: 96 MHz / 4800 = 20 kHz motor PWM

# motor driver, direction pins: both low means the wheel is not driven
AIN1 = machine.Pin(pyb.Pin.cpu.B12, machine.Pin.OUT, value=0)
AIN2 = machine.Pin(pyb.Pin.cpu.B13, machine.Pin.OUT, value=0)
BIN1 = machine.Pin(pyb.Pin.cpu.B14, machine.Pin.OUT, value=0)
BIN2 = machine.Pin(pyb.Pin.cpu.B15, machine.Pin.OUT, value=0)
PWM = pyb.Timer(3, prescaler=0, period=PWM_PERIOD - 1)
PWMA = PWM.channel(3, pyb.Timer.PWM, pin=pyb.Pin.cpu.B0)       # left motor
PWMB = PWM.channel(4, pyb.Timer.PWM, pin=pyb.Pin.cpu.B1)       # right motor

# encoders: the timers count the pulses by themselves, the program only reads the counters
machine.Pin(pyb.Pin.cpu.A8, machine.Pin.ALT, machine.Pin.PULL_UP, alt=1)   # timer 1, channel 1
machine.Pin(pyb.Pin.cpu.A9, machine.Pin.ALT, machine.Pin.PULL_UP, alt=1)   # timer 1, channel 2
machine.Pin(pyb.Pin.cpu.B6, machine.Pin.ALT, machine.Pin.PULL_UP, alt=2)   # timer 4, channel 1
machine.Pin(pyb.Pin.cpu.B7, machine.Pin.ALT, machine.Pin.PULL_UP, alt=2)   # timer 4, channel 2
ENC_L = pyb.Timer(1, prescaler=0, period=0xFFFF)
ENC_R = pyb.Timer(4, prescaler=0, period=0xFFFF)
ENC_L.channel(1, pyb.Timer.ENC_AB)  # count every edge of both signals: 4 counts per encoder line
ENC_R.channel(1, pyb.Timer.ENC_AB)
stm.TIM1.CCMR1 |= 0xF0F0            # input filter: ignore pulses shorter than about 2.7 microseconds
stm.TIM4.CCMR1 |= 0xF0F0

# line sensors on PA0..PA7, and the chip's internal reference for the battery check
SENS = [machine.ADC(p) for p in (pyb.Pin.cpu.A0, pyb.Pin.cpu.A1, pyb.Pin.cpu.A2, pyb.Pin.cpu.A3,
                                 pyb.Pin.cpu.A4, pyb.Pin.cpu.A5, pyb.Pin.cpu.A6, pyb.Pin.cpu.A7)]
VREF = machine.ADC(machine.ADC.CORE_VREF)
LED = machine.Pin(pyb.Pin.cpu.C13, machine.Pin.OUT, value=1)   # the LED is on when the pin is low


def motors(left, right):
    """Power for the two wheels, -1000 (full backwards) .. +1000 (full forwards), 0 = wheel free.
    The direction pins are only touched when the direction changes."""
    global dir_l, dir_r
    if left > 0:
        if dir_l != 1:
            AIN1.high()
            AIN2.low()
            dir_l = 1
    elif left < 0:
        if dir_l != -1:
            AIN1.low()
            AIN2.high()
            dir_l = -1
    elif dir_l != 0:
        AIN1.low()
        AIN2.low()
        dir_l = 0
    if right > 0:
        if dir_r != 1:
            BIN1.high()
            BIN2.low()
            dir_r = 1
    elif right < 0:
        if dir_r != -1:
            BIN1.low()
            BIN2.high()
            dir_r = -1
    elif dir_r != 0:
        BIN1.low()
        BIN2.low()
        dir_r = 0
    if left < 0:
        left = -left
    if right < 0:
        right = -right
    PWMA.pulse_width(left * PWM_PERIOD // 1000)
    PWMB.pulse_width(right * PWM_PERIOD // 1000)


# ---------------------------------------------------------------------------
# 3. STATE
# ---------------------------------------------------------------------------

state = ST_CALIB                   # one of ST_CALIB, ST_WAIT, ST_RUN, ST_STOP
fault = 0                          # why the robot stopped: one of the F_... codes
ticks = 0                          # ticks since the program started
state_ticks = 0                    # ticks since the robot entered the current state

# calibration
adc_min = [65535] * NSENS          # lightest reading of each sensor seen during the spin
adc_max = [0] * NSENS              # darkest reading
lo = [0] * NSENS                   # reading of the mat
hi = [0] * NSENS                   # reading of the line
span = [1] * NSENS                 # hi - lo
used = [0] * NSENS                 # 0 for a sensor that saw no line at all
line_high = LINE_IS_HIGH           # 1 when a high reading means line (learned when LINE_AUTO)
above = 0                          # how often a sensor read above its middle during the spin

# wheels (index 0 = left, 1 = right)
enc_last = [0, 0]                  # previous encoder counter
enc_total = [0, 0]                 # distance travelled since the start, for the encoder test
enc_sign = [1, 1]                  # learned: +1 or -1
enc_checked = [0, 0]               # encoder direction confirmed
vhist = [[0, 0, 0, 0], [0, 0, 0, 0]]   # the last four encoder deltas
vsum = [0, 0]                      # their sum: wheel speed = vsum / 4 counts per tick
vidx = 0                           # next slot to fill in vhist
integral = [0, 0]                  # error memory of the wheel loop, x256
last_sign = [0, 0]                 # direction each wheel was last driven
coast = [0, 0]                     # ticks of coasting left before a reversal
stall = [0, 0]                     # ticks each wheel has been stalled

# line
err_prev = 0                       # last line error, x256 sensor pitches (positive = line to the right)
ehist = [0] * 8                    # line error of the last 8 ticks
eidx = 0                           # next slot to fill in ehist
steer_n = 0                        # last steering, x256 of cruise speed
had_line = 0                       # what the bar saw last tick: 0 nothing, 1 one line,
                                   # 2 two legs of a corner, 3 the corner itself
lock = 0                           # -1 or +1: side of the leg of a corner being followed
turn4 = 0                          # while locked: right wheel travel minus left wheel travel, counts x 4
line_side = 1                      # side where the line was last seen
search_side = 1                    # side being searched
lost = 0                           # ticks since the line was last seen
vref_base = 0                      # internal reference reading on a full battery
vref_count = 0                     # low battery checks in a row

# scratch space, filled again every tick (never replaced, so nothing is allocated)
adc = [0] * NSENS                  # the 8 sensor readings, 0..4095
w = [0] * NSENS                    # weight of each sensor, 0 = mat, 256 = line
rs = [0] * NSENS                   # first sensor of each run of lit sensors
re = [0] * NSENS                   # last sensor of each run

# what was last written to the hardware
dir_l = 2                          # -1, 0 or 1: last direction of the left wheel (2 = not set yet)
dir_r = 2
led_on = 1                         # last LED state (starts "on" so that it is switched off first)
pwm_out = [0, 0]                   # last power given to the wheels, for tests


def reset():
    """Forget everything learned and go back to the start of the calibration."""
    global state, fault, ticks, state_ticks, line_high, above, vidx, err_prev, eidx, steer_n
    global had_line, lock, turn4, line_side, search_side, lost, vref_base, vref_count
    global dir_l, dir_r, led_on
    state = ST_CALIB
    fault = 0
    ticks = 0
    state_ticks = 0
    for i in range(NSENS):
        adc_min[i] = 65535
        adc_max[i] = 0
        lo[i] = 0
        hi[i] = 0
        span[i] = 1
        used[i] = 0
        ehist[i] = 0
    line_high = LINE_IS_HIGH if not LINE_AUTO else 1
    above = 0
    for i in range(2):
        enc_last[i] = 0
        enc_total[i] = 0
        enc_sign[i] = 1
        enc_checked[i] = 0
        integral[i] = 0
        last_sign[i] = 0
        coast[i] = 0
        stall[i] = 0
        vsum[i] = 0
        for j in range(4):
            vhist[i][j] = 0
        pwm_out[i] = 0
    vidx = 0
    err_prev = 0
    eidx = 0
    steer_n = 0
    had_line = 0
    lock = 0
    turn4 = 0
    line_side = 1
    search_side = 1
    lost = 0
    vref_base = 0
    vref_count = 0
    dir_l = 2
    dir_r = 2
    motors(0, 0)


# ---------------------------------------------------------------------------
# 4. ONE CONTROL STEP
# ---------------------------------------------------------------------------

def wheel(i, target, limit):
    """Speed loop of one wheel: make it hold target (Q8 counts per tick).
    Returns the power for the wheel, -limit .. +limit.
    Power = feed-forward for the target + correction for the speed error + memory of past errors."""
    e = target - (vsum[i] << 6)                # speed error, Q8 counts per tick
    if coast[i] > 0:
        coast[i] -= 1
        return 0
    # (2 * a + b) >> 9 rounds a / 256 to the nearest whole number, for negative a too
    p = ((2 * WHEEL_FF * target + 256) >> 9) + ((2 * WHEEL_KP * e + 256) >> 9) + ((2 * integral[i] + 256) >> 9)
    if p > limit:
        p = limit
    elif p < -limit:
        p = -limit
    # Grow the memory unless the power is at its limit and the error pushes further that way
    if (p < limit and p > -limit) or (p >= limit and e < 0) or (p <= -limit and e > 0):
        integ = integral[i] + ((2 * WHEEL_KI * e + 256) >> 9)
        if integ > I_MAX8:
            integ = I_MAX8
        elif integ < -I_MAX8:
            integ = -I_MAX8
        integral[i] = integ
    if -PWM_DEADBAND < p < PWM_DEADBAND:
        return 0
    # A wheel that has to turn the other way first coasts for a few ticks
    s = 1 if p > 0 else -1
    if s != last_sign[i]:
        if last_sign[i] != 0:
            coast[i] = REV_COAST_TICKS
            integral[i] = 0
            last_sign[i] = s
            return 0
        last_sign[i] = s
    return p


def stop(code):
    """Motors off for good; the LED blinks the code."""
    global state, fault, state_ticks
    state = ST_STOP
    fault = code
    state_ticks = 0


def tick():
    """Everything that happens in one millisecond."""
    global ticks, state_ticks, state, above, vidx, line_high
    global lock, turn4, line_side, search_side, lost, had_line, eidx, err_prev, steer_n
    global vref_base, vref_count, led_on

    ticks += 1
    state_ticks += 1

    # ---- read the robot ----
    for i in range(NSENS):
        adc[i] = SENS[i].read_u16() >> 4          # 12 bit, like the C program
    vref = VREF.read_u16() >> 4

    # ---- wheel speed: change of the encoder counter, averaged over 4 ticks ----
    for i in range(2):
        enc = ENC_L if i == 0 else ENC_R
        d = (enc.counter() - enc_last[i]) & 0xFFFF
        if d > 32767:                             # the counter runs backwards: 65535, 65534, ...
            d -= 65536
        enc_last[i] = (enc_last[i] + d) & 0xFFFF
        enc_total[i] += d if d >= 0 else -d
        d *= enc_sign[i]
        h = vhist[i]
        vsum[i] += d - h[vidx]
        h[vidx] = d
    vidx = (vidx + 1) & 3

    # ---- wheel speed targets, Q8 counts per tick ----
    target_l = 0
    target_r = 0

    if state == ST_CALIB:
        # The first half of the spin turns the left wheel forwards and the right one backwards.
        # An encoder that counts the other way is remembered and negated from now on.
        if state_ticks <= 400:
            for i in range(2):
                if not enc_checked[i] and (vsum[i] >= 8 or vsum[i] <= -8):
                    if (vsum[i] > 0) != (i == 0):
                        enc_sign[i] = -enc_sign[i]
                        h = vhist[i]
                        for j in range(4):
                            h[j] = -h[j]
                        vsum[i] = -vsum[i]
                    enc_checked[i] = 1

        # remember the lightest and darkest reading of every sensor
        for i in range(NSENS):
            a = adc[i]
            if a < adc_min[i]:
                adc_min[i] = a
            elif a > adc_max[i]:
                adc_max[i] = a
            # Which reading is the line?  The sensors spend most of the spin over the mat,
            # so the rarer reading is the line.
            if a > (adc_min[i] + adc_max[i]) // 2:
                above += 1

        if state_ticks < CAL_TICKS // 2:
            target_l = CAL8
            target_r = -CAL8
        else:
            target_l = -CAL8
            target_r = CAL8

        if state_ticks >= CAL_TICKS:
            n = 0
            for i in range(NSENS):
                sp = adc_max[i] - adc_min[i]
                lo[i] = adc_min[i]
                hi[i] = adc_max[i]
                if sp >= MIN_SPAN:
                    span[i] = sp
                    used[i] = 1
                    n += 1
                else:
                    span[i] = MIN_SPAN if MIN_SPAN > 0 else 1
                    used[i] = 0
            if n < 3:
                stop(F_NO_LINE)
            else:
                if LINE_AUTO:
                    # the line was seen in less than half of all readings: it is the higher reading
                    line_high = 1 if 2 * above < NSENS * CAL_TICKS else 0
                if enc_total[0] < ENC_MIN_COUNTS or enc_total[1] < ENC_MIN_COUNTS:
                    stop(F_ENCODER)
                else:
                    state = ST_WAIT
                    state_ticks = 0

    elif state == ST_WAIT:
        if state_ticks >= WAIT_TICKS:
            state = ST_RUN
            state_ticks = 0

    elif state == ST_RUN:
        # soft start: the cruise speed ramps up over RAMP_TICKS
        base = BASE8 if state_ticks >= RAMP_TICKS else BASE8 * state_ticks // RAMP_TICKS

        # ---- 1. where is the line? ----
        # Every sensor gets a weight: 0 = mat, 256 = line, shifted so that a faint trace of
        # line counts as nothing, but without a jump.
        for i in range(NSENS):
            if used[i]:
                if line_high:
                    t = (adc[i] - lo[i]) * 256 // span[i]
                else:
                    t = (hi[i] - adc[i]) * 256 // span[i]
                if t <= DEAD:
                    t = 0
                elif t >= 256:
                    t = 256
                else:
                    t = (t - DEAD) * 256 // (256 - DEAD)
            else:
                t = 0
            w[i] = t

        # Separate runs of lit sensors.  Both legs of a sharp corner can be in view at once:
        # the leg the robot is on and the leg it must turn into.  Follow the run that is
        # farthest from the line seen last tick (the new leg), remember which side it is on
        # (lock) and keep to that side until the corner has been turned.
        nr = 0
        i = 0
        while i < NSENS:
            if w[i] >= 64:
                rs[nr] = i
                while i < NSENS and w[i] >= 64:
                    i += 1
                re[nr] = i - 1
                nr += 1
            else:
                i += 1
        single = 0
        if nr >= 2:
            was_lock = lock
            if lock < 0:
                pick = 0
            elif lock > 0:
                pick = nr - 1
            else:
                best = -1
                pick = 0
                for r in range(nr):
                    s2 = 0
                    p2 = 0
                    for i in range(rs[r], re[r] + 1):
                        s2 += w[i]
                        p2 += w[i] * (2 * i - 7)
                    mid = ((256 * p2 + s2) // (2 * s2)) * LINE_SIGN
                    far = mid - err_prev
                    if far < 0:
                        far = -far
                    if far > best:
                        best = far
                        pick = r
            if pick == 0:
                lock = -1
            elif pick == nr - 1:
                lock = 1
            else:
                lock = 0
            if lock != 0 and was_lock == 0:
                turn4 = 0                     # the corner starts here: count the turn from now
            for r in range(nr):
                if r != pick:
                    for i in range(rs[r], re[r] + 1):
                        w[i] = 0
        elif nr == 1 and lock != 0:
            single = 1                        # decided below, once the middle of the run is known
        else:
            lock = 0

        # weighted middle of the weights: 0 = under the middle of the bar, +896 = sensor 8, -896 = sensor 1
        s_all = 0
        pos = 0
        for i in range(NSENS):
            s_all += w[i]
            pos += w[i] * (2 * i - 7)
        seen = 0                              # 0 no line, 1 one line, 2 the bar lies across the corner itself
        if s_all >= MIN_SUM:
            err = (256 * pos + s_all) // (2 * s_all)
            seen = 1
            if single:
                # One run while a corner is being turned.  It is the new leg only once the robot
                # has swung round some way and the run sits on the side it came from.  Before that
                # it is either the old leg or the corner itself, where both legs meet: the middle
                # of such a patch says nothing, so the turn simply goes on.
                if (re[0] - rs[0] + 1 >= WIDE or (LOCK_NEED4 > 0 and (turn4 < LOCK_NEED4 and turn4 > -LOCK_NEED4))
                        or err * lock < -128):
                    seen = 2
                else:
                    lock = 0

        # ---- 2. steering from the line ----
        if seen:
            # positive error means the line is to the robot's right.  The rate of change is
            # taken over the last 8 ticks, which averages out the noise.  While a corner is
            # being turned the line's position moves quickly because the robot itself is
            # turning, so there the steering follows the position alone.
            if seen == 2:
                e = 384 * lock * LINE_SIGN     # keep turning towards the locked side
                mode = 3
            else:
                e = err * LINE_SIGN
                mode = 2 if lock != 0 else 1
            if mode != had_line:
                for i in range(8):
                    ehist[i] = e
                d = 0
            elif mode == 1:
                d = (2 * (e - ehist[eidx]) + 8) >> 4     # change per tick, averaged over 8 ticks
            else:
                d = 0
            ehist[eidx] = e
            eidx = (eidx + 1) & 7
            err_prev = e
            had_line = mode
            lost = 0
            steer_n = ((2 * KP * e + 256) >> 9) + ((2 * KD * d + 256) >> 9)
            if lock != 0:
                line_side = lock * LINE_SIGN
            elif e > 38:
                line_side = 1
            elif e < -38:
                line_side = -1
        else:
            # no line: keep steering briefly, then turn towards the side where the line was last seen
            hold = HOLD_TICKS if (err_prev >= 128 or err_prev <= -128) else GAP_TICKS
            had_line = 0
            lost += 1
            if lost > LOST_TICKS:
                stop(F_LOST)
            elif lost > hold:
                if lost == hold + 1:
                    search_side = line_side
                elif FLIP_TICKS > 0 and (lost - hold) % FLIP_TICKS == 0:
                    search_side = -search_side      # not there: try the other side
                steer_n = SEARCH_STEER * search_side
                base = (base * SEARCH_FRAC + 128) >> 8

        if state == ST_RUN:
            # ---- 3. wheel speeds ----
            # Steering is positive to the right: left wheel faster, right wheel slower.
            # A sharp turn also lowers the cruise speed, but never below MIN_BASE of it.
            # While a corner is being turned the robot follows an arc of LOCK_RADIUS_MM:
            # the turn rate is limited, so it swings round the corner instead of spinning
            # on the spot, and the outer wheel is kept below LOCK_VCAP.
            steer = (2 * base * steer_n + 256) >> 9
            a = steer if steer >= 0 else -steer
            vb = base - ((2 * SLOW * a + 256) >> 9)
            turn4 += vsum[1] - vsum[0]          # heading change = turn4 / (4 x track width x counts per metre)
            minb = (2 * base * MIN_BASE + 256) >> 9
            if vb < minb:
                vb = minb
            if lock != 0 and LOCK_S > 0:
                lim = (2 * LOCK_S * vb + 256) >> 9
                if vb > LOCK_VCAP:
                    vb = LOCK_VCAP
                    lim = (2 * LOCK_S * vb + 256) >> 9
                if steer > lim:
                    steer = lim
                elif steer < -lim:
                    steer = -lim
            target_l = vb + steer
            target_r = vb - steer
            if target_l > MAX8:
                target_l = MAX8
            elif target_l < -MAX8:
                target_l = -MAX8
            if target_r > MAX8:
                target_r = MAX8
            elif target_r < -MAX8:
                target_r = -MAX8

    # ---- motor power ----
    if state == ST_WAIT or state == ST_STOP:
        integral[0] = 0
        integral[1] = 0
        coast[0] = 0
        coast[1] = 0
        last_sign[0] = 0
        last_sign[1] = 0
        stall[0] = 0
        stall[1] = 0
        pwm_out[0] = 0
        pwm_out[1] = 0
    else:
        limit = CAL_PWM_MAX if state == ST_CALIB else 1000
        pwm_out[0] = wheel(0, target_l, limit) * INVERT_L
        pwm_out[1] = wheel(1, target_r, limit) * INVERT_R
    motors(pwm_out[0], pwm_out[1])

    # ---- stall protection: a wheel at high power that does not turn ----
    if state == ST_RUN:
        for i in range(2):
            p = pwm_out[i]
            if (p >= STALL_PWM or p <= -STALL_PWM) and vsum[i] == 0:
                stall[i] += 1
                if stall[i] >= STALL_TICKS:
                    stop(F_STALL)
            else:
                stall[i] = 0

    # ---- low battery: the 3.3 V rail starts to sag when the cell is empty, and the
    #      internal reference then reads higher.  Checked every 100 ticks. ----
    if vref != 0 and ticks % 100 == 0:
        if state != ST_RUN:
            if vref_base == 0 or vref < vref_base:
                vref_base = vref
            vref_count = 0
        elif vref * 100 > vref_base * (100 + VREF_PCT):
            vref_count += 1
            if vref_count >= VREF_HITS:
                stop(F_LOW_CELL)
        else:
            vref_count = 0

    # ---- LED ----
    if state == ST_CALIB:
        on = 1
    elif state == ST_WAIT:
        on = (ticks // 125) & 1
    elif state == ST_RUN:
        on = 1 if ticks % 1000 < 40 else 0
    else:
        # STOP: blink the fault code, then pause
        t = ticks % 1200
        on = 1 if t < fault * 150 and (t // 75) & 1 == 0 else 0
    if on != led_on:
        led_on = on
        LED.value(1 - on)                   # the LED is on when the pin is low


# ---------------------------------------------------------------------------
# 5. THE MAIN LOOP
# ---------------------------------------------------------------------------

def run():
    """Call tick() 1000 times a second, for as long as the robot has power."""
    gc.collect()                            # start with a tidy heap: tick() itself never allocates
    reset()
    LED.value(1)                            # LED off during the second of rest
    led_off = 1
    time.sleep_ms(1000)                     # a second to put the robot down on the line
    next_us = time.ticks_us()
    while True:
        now = time.ticks_us()
        while time.ticks_diff(now, next_us) < 0:     # wait for the next millisecond
            now = time.ticks_us()
        next_us = time.ticks_add(next_us, TICK_US)
        if time.ticks_diff(now, next_us) >= 0:
            next_us = time.ticks_add(now, TICK_US)   # the last tick took longer than a millisecond: start a fresh period
        tick()


if __name__ == "__main__":
    try:
        run()
    finally:
        motors(0, 0)                        # whatever goes wrong: the wheels must stop
        LED.value(1)
