#!/usr/bin/env python3
# sim_lfr.py - runs the line follower control code on simulated tracks, on a PC

"""Drive the C control core through every kind of track and report what happened.

    make sim            (from the repository root)
    or
    gcc -O2 -shared -fPIC -o tools/ctlshim.so tools/ctlshim.c src/control.c -Isrc
    python3 tools/sim_lfr.py

Exit status is 0 when every run finishes the track without a fault.
"""

import ctypes
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import simlib  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
FULL_SPEED = 9.0                 # encoder counts per tick at full power (the robot's estimate)

ST_RUN, ST_STOP = 2, 3


class Cfg(ctypes.Structure):
    """Mirror of lfr_cfg_t from src/control.h (the size is checked against the C build)."""
    _fields_ = [
        ("base_speed", ctypes.c_float), ("max_speed", ctypes.c_float),
        ("cal_speed", ctypes.c_float), ("ramp_ticks", ctypes.c_float),
        ("cal_ticks", ctypes.c_uint16), ("wait_ticks", ctypes.c_uint16),
        ("enc_min_counts", ctypes.c_uint16),
        ("kp", ctypes.c_float), ("kd", ctypes.c_float), ("slow", ctypes.c_float),
        ("min_base_frac", ctypes.c_float), ("search_steer", ctypes.c_float),
        ("search_frac", ctypes.c_float), ("track_width", ctypes.c_float),
        ("counts_per_m", ctypes.c_float),
        ("lock_radius", ctypes.c_float), ("lock_speed", ctypes.c_float),
        ("hold_ticks", ctypes.c_uint16), ("gap_ticks", ctypes.c_uint16),
        ("flip_ticks", ctypes.c_uint16), ("lost_ticks", ctypes.c_uint16),
        ("adc_full", ctypes.c_uint16), ("line_is_high", ctypes.c_uint8),
        ("line_auto", ctypes.c_uint8), ("line_sign", ctypes.c_int8),
        ("min_span_pct", ctypes.c_uint8), ("dead", ctypes.c_uint8), ("min_sum", ctypes.c_uint16),
        ("wheel_ff", ctypes.c_float), ("wheel_kp", ctypes.c_float), ("wheel_ki", ctypes.c_float),
        ("i_max", ctypes.c_float), ("rev_coast_ticks", ctypes.c_uint16), ("cal_pwm_max", ctypes.c_uint16),
        ("stall_pwm", ctypes.c_uint16), ("stall_ticks", ctypes.c_uint16),
        ("vref_pct", ctypes.c_uint8), ("vref_hits", ctypes.c_uint8),
        ("invert", ctypes.c_int8 * 2),
    ]


CFG_NAMES = [f[0] for f in Cfg._fields_]


class CDrive:
    """The control core, loaded from tools/ctlshim.so."""

    def __init__(self, over=None, full_speed=FULL_SPEED, lib_path=None):
        lib_path = lib_path or os.path.join(HERE, "ctlshim.so")
        self.lib = ctypes.CDLL(lib_path)
        self.lib.lfr_step_w.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_uint16)] + \
            [ctypes.c_uint16] * 3 + [ctypes.POINTER(ctypes.c_int16)] + [ctypes.POINTER(ctypes.c_uint8)] * 2
        if ctypes.sizeof(Cfg) != self.lib.lfr_sizeof_cfg():
            raise SystemExit("Cfg mirror does not match lfr_cfg_t (%d vs %d)"
                             % (ctypes.sizeof(Cfg), self.lib.lfr_sizeof_cfg()))
        self.cfg = Cfg()
        self.lib.lfr_defaults(ctypes.byref(self.cfg), ctypes.c_float(full_speed))
        for key, val in (over or {}).items():
            kind = [f[1] for f in Cfg._fields_ if f[0] == key][0]
            if issubclass(kind, ctypes.Array):
                val = kind(*val)
            elif kind is ctypes.c_int8:
                val = ctypes.c_int8(val)
            setattr(self.cfg, key, val)
        self.mem = (ctypes.c_uint8 * self.lib.lfr_sizeof_ctrl())()
        self.lib.lfr_init_w(self.mem, ctypes.byref(self.cfg))

    def step(self, adc, enc, vref):
        arr = (ctypes.c_uint16 * 8)(*adc)
        pwm = (ctypes.c_int16 * 2)()
        led = ctypes.c_uint8()
        state = ctypes.c_uint8()
        self.lib.lfr_step_w(self.mem, arr, enc[0], enc[1], vref, pwm,
                            ctypes.byref(led), ctypes.byref(state))
        return pwm[0], pwm[1], led.value, state.value

    def fault(self):
        return self.lib.lfr_fault_of(self.mem)

    def debug(self):
        """(lock, dir, sdir, lost, error x100, steering x100, left speed x10, right speed x10)"""
        out = (ctypes.c_int32 * 8)()
        self.lib.lfr_dbg_w(self.mem, out)
        return list(out)


def drive_motors(world, pwm_l, pwm_r):
    """Do what the hardware layer does with the power values: set the driver pins.
    Left motor: AIN1 high drives forward.  Right motor (fitted the other way round):
    BIN2 high drives forward."""
    for motor, p in ((0, pwm_l), (1, pwm_r)):
        mag = min(1000, abs(p))
        if p > 0:
            pins = (1, 0) if motor == 0 else (0, 1)
        elif p < 0:
            pins = (0, 1) if motor == 0 else (1, 0)
        else:
            pins = (0, 0)
        world.set_pwm(motor, mag, pins[0], pins[1])


def run(track, over=None, world_cfg=None, max_time=20.0, place=None, drive=None, trace=None):
    """Follow one track.  Returns a dict with the outcome."""
    world = simlib.World(track, world_cfg)
    world.place(**(place or {}))
    drive = drive or CDrive(over)
    res = {"ok": False, "reason": "", "time": 0.0, "fault": 0, "max_cte": 0.0,
           "off_ms": 0, "lost_events": 0, "peak": 0.0}
    t = 0
    off = False
    peak_v = 0.0
    start_progress = world.progress
    while True:
        adc = world.sense()
        enc = world.encoders()
        pwm_l, pwm_r, led, state = drive.step(adc, enc, world.vref)
        drive_motors(world, pwm_l, pwm_r)
        world.advance(1000)
        t += 1
        if trace is not None:
            trace.append((t, state, world.progress, world.cte, pwm_l, pwm_r))
        if state == ST_RUN:
            res["time"] += 0.001
            peak_v = max(peak_v, 0.5 * (abs(world.v[0]) + abs(world.v[1])))
            if world.cte < 0.06:
                res["max_cte"] = max(res["max_cte"], world.cte)
                if off:
                    off = False
            else:
                if not off:
                    off = True
                    res["lost_events"] += 1
                res["off_ms"] += 1
            if world.progress >= track.main_len - 0.03:
                res["ok"] = True
                break
            if t > max_time * 1000:
                res["reason"] = "timeout at %.2f m of %.2f" % (world.progress - start_progress, track.main_len)
                break
        elif state == ST_STOP:
            res["fault"] = drive.fault()
            res["reason"] = "fault %d at %.2f m" % (res["fault"], world.progress - start_progress)
            break
        if t > (max_time + 10) * 1000:
            res["reason"] = "never left the start"
            break
    res["peak"] = peak_v
    res["dist"] = track.main_len - start_progress
    return res, world


def fmt(name, track, res):
    if res["ok"]:
        status = "ok    "
    else:
        status = "FAIL  "
    speed = res["dist"] / res["time"] if res["time"] > 0 else 0.0
    return ("%s %-11s %5.2f m  %6.2f s  %4.2f m/s  err %4.1f mm  off %4d ms  lost %2d  %s"
            % (status, name, res["dist"], res["time"], speed, res["max_cte"] * 1000,
               res["off_ms"], res["lost_events"], res["reason"]))


def main():
    argv = sys.argv[1:]
    only = [a for a in argv if not a.startswith("-")]
    fails = 0
    print("%s C control core, full speed %.0f counts/tick" % ("-" * 70, FULL_SPEED))
    for name, make in simlib.TRACKS.items():
        if only and name not in only:
            continue
        track = make()
        res, _ = run(track)
        if not res["ok"]:
            fails += 1
        print(fmt(name, track, res))
    print("-" * 70)
    print("%d failed" % fails if fails else "every track finished")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
