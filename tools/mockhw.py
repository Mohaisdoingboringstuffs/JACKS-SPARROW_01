"""Fake MicroPython hardware for testing main.py on a PC (no board needed).

Puts mock `machine`, `pyb`, `stm`, `time` and `micropython` modules into sys.modules,
then imports main.py.  The fake world is deliberately simple: the line sits under
the middle sensors, and each wheel counts 9 encoder counts per tick at full power.
It is only a smoke test (does the program run without errors and reach RUN?);
the real track tests are in sim_lfr.py.
"""
import sys
import types
import importlib.util


class Pin:
    OUT, IN, ALT, ANALOG, PULL_UP, PULL_DOWN = 2, 0, 3, 4, 1, 2

    class cpu:
        pass


class _Adc:
    def __init__(self, pin):
        self.pin = pin

    def read_u16(self):
        return 0


class Timer:
    PWM, ENC_AB = 1, 7

    class _Ch:
        def __init__(self):
            self.pw = 0

        def pulse_width(self, v):
            self.pw = v

    def __init__(self, id, prescaler=0, period=100):
        self.id = id
        self.cnt = 0
        self.ch = {}

    def channel(self, n, mode=None, pin=None):
        if mode == Timer.ENC_AB:
            self.enc = True
            return None
        self.ch[n] = Timer._Ch()
        return self.ch[n]

    def counter(self):
        return self.cnt


def install(world=None):
    machine = types.ModuleType("machine")
    pyb = types.ModuleType("pyb")
    stm = types.ModuleType("stm")
    time = types.ModuleType("time")
    mp = types.ModuleType("micropython")

    class MPin:
        OUT, IN, ALT, ANALOG, PULL_UP, PULL_DOWN = 2, 0, 3, 4, 1, 2

        def __init__(self, id, mode=0, pull=None, value=None, alt=-1):
            self.id = id
            self.val = 1 if value is None else value

        def high(self):
            self.val = 1

        def low(self):
            self.val = 0

        def value(self, v=None):
            if v is None:
                return self.val
            self.val = v

    class Cpu:
        pass

    names = ["A0", "A1", "A2", "A3", "A4", "A5", "A6", "A7",
             "A8", "A9", "B0", "B1", "B6", "B7", "B12", "B13", "B14", "B15", "C13"]
    pins = {}
    for n in names:
        p = MPin(n)
        setattr(Cpu, n, p)
        pins[n] = p
    MPin.cpu = Cpu

    timers = {}

    class MTimer(Timer):
        def __init__(self, id, prescaler=0, period=100):
            Timer.__init__(self, id, prescaler, period)
            timers[id] = self

    machine.Pin = MPin

    class MAdc(_Adc):
        CORE_VREF = 256

        def __init__(self, pin):
            _Adc.__init__(self, pin)

        def read_u16(self):
            return world.vref() if self.pin == 256 else world.sense_pin(self.pin)

    machine.ADC = MAdc
    machine.WDT = object
    pyb.Pin = MPin
    pyb.Timer = MTimer
    stm.TIM1 = types.SimpleNamespace(CCMR1=0)
    stm.TIM4 = types.SimpleNamespace(CCMR1=0)
    time.ticks_us = lambda: world.now_us
    time.ticks_diff = lambda a, b: a - b
    time.ticks_add = lambda a, b: a + b
    time.sleep_ms = lambda ms: None
    mp.const = lambda x: x
    mp.native = lambda f: f
    for m in (machine, pyb, stm, time, mp):
        sys.modules[m.__name__] = m
    return pins, timers


class World:
    """Line under the middle of the bar; wheels integrate their power."""

    def __init__(self):
        self.now_us = 0
        self.enc = [0, 0]

    def vref(self):
        return 1500 << 4

    def sense_pin(self, p):
        # sensor index 0..7 by pin name A0..A7.  The bar sweeps over the line as the
        # wheels turn in opposite directions, so the calibration sees mat and line.
        i = int(p.id[1:])
        off = (self.enc[1] - self.enc[0]) / 16.0
        d = abs(i - 3.5 - off)
        if d < 1.5:
            v = 3000 - int(d * 1200)
        else:
            v = 200
        return v << 4

    def step(self, left, right):
        for k, pw in enumerate((left, right)):
            self.enc[k] = (self.enc[k] + pw * 9 // 1000) & 0xFFFF


def load(path):
    w = World()
    pins, timers = install(w)
    spec = importlib.util.spec_from_file_location("lfr_main", path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules["lfr_main"] = mod
    spec.loader.exec_module(mod)
    # route timer counters / PWM back into the world
    t1, t4, t3 = timers[1], timers[4], timers[3]
    t1.counter = lambda: w.enc[0]
    t4.counter = lambda: w.enc[1]
    orig = mod.motors

    def motors(l, r):
        orig(l, r)
        w.step(l, r)

    mod.motors = motors
    return mod, w
