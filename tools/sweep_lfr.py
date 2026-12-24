#!/usr/bin/env python3
# sweep_lfr.py - runs the control code many times with different robot and track settings

"""Robustness sweep for the control code (C core through tools/ctlshim.so).

    make sweep          (from the repository root)
    or
    python3 tools/sweep_lfr.py [group ...]

Groups: speed, motor, noise, wiring, start, shape, fault.  Each line of output is
one complete run.  Exit status is 0 when every run finishes without a fault.
"""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sim_lfr  # noqa: E402
import simlib  # noqa: E402

HAIR = ("hairpin90L", "hairpin45R", "hairpin15L", "hairpin15R", "zigzag", "scurve", "gap")
ALL = tuple(simlib.TRACKS)


def line(tag, res):
    if res["ok"]:
        status = "ok  "
    else:
        status = "FAIL"
    return "%s %-34s %6.2f s  err %4.1f mm  off %5d ms  lost %2d  %s" % (
        status, tag, res["time"], res["max_cte"] * 1000, res["off_ms"], res["lost_events"], res["reason"])


def group_speed():
    """Faster cruise settings on all tracks."""
    rows = []
    for frac in (0.55, 0.70, 0.85, 1.00):
        for name in ALL:
            res, _ = sim_lfr.run(simlib.TRACKS[name](), {"base_speed": frac * sim_lfr.FULL_SPEED})
            rows.append(line("base %.2f  %s" % (frac, name), res))
    return rows


def group_motor():
    """Different motors: faster or slower, quicker or slower to respond."""
    rows = []
    for k0, tau in ((6.0, 0.025), (12.0, 0.025), (9.0, 0.015), (9.0, 0.040), (12.0, 0.040)):
        for name in HAIR:
            res, _ = sim_lfr.run(simlib.TRACKS[name](), None, {"k0_cpt": k0, "tau_s": tau})
            rows.append(line("k0 %4.1f tau %3.0f ms  %s" % (k0, tau * 1000, name), res))
    return rows


def group_noise():
    rows = []
    for noise, seed in ((8.0, 2), (8.0, 3), (30.0, 4), (60.0, 5)):
        for name in HAIR:
            res, _ = sim_lfr.run(simlib.TRACKS[name](), None, {"adc_noise": noise, "seed": seed})
            rows.append(line("noise %2.0f seed %d  %s" % (noise, seed, name), res))
    return rows


def group_wiring():
    """Sensor order reversed, right motor wired the other way round, pale line on a dark mat."""
    rows = []
    for name in HAIR:
        res, _ = sim_lfr.run(simlib.TRACKS[name](), {"line_sign": -1}, {"sensor0_left": False})
        rows.append(line("sensors reversed  %s" % name, res))
        res, _ = sim_lfr.run(simlib.TRACKS[name](), {"invert": [1, -1]}, {"right_mirrored": False})
        rows.append(line("right motor the other way round  %s" % name, res))
        res, _ = sim_lfr.run(simlib.TRACKS[name](), None, {"light_line": True})
        rows.append(line("pale line on dark mat  %s" % name, res))
    return rows


def group_start():
    """Start off the line and at an angle."""
    rows = []
    for name in ("straight", "scurve", "hairpin15L", "zigzag"):
        for lateral, yaw in ((0.006, 0.0), (-0.006, 0.0), (0.0, 0.17), (0.004, -0.12)):
            res, _ = sim_lfr.run(simlib.TRACKS[name](), None, None, place={"lateral": lateral, "yaw": yaw})
            rows.append(line("%s  start %+.0f mm %+.0f deg" % (name, lateral * 1000, yaw * 57.3), res))
    return rows


def group_shape():
    """Narrower or wider line, other chassis dimensions, bigger or smaller sensor spots."""
    rows = []
    cases = (
        ("line 15 mm", {"line_width": 0.015}, None),
        ("line 25 mm", {"line_width": 0.025}, None),
        ("track width 8 cm", {"track_width": 0.08}, {"track_width": 0.08}),
        ("track width 14 cm", {"track_width": 0.14}, {"track_width": 0.14}),
        ("sensors 20 mm ahead", {"sensor_ahead": 0.020}, None),
        ("sensors 50 mm ahead", {"sensor_ahead": 0.050}, None),
        ("wide sensor spots", {"spot_r": 0.005}, None),
        ("motor dead band 12 %", {"motor_dead_frac": 0.12}, None),
    )
    for label, wcfg, over in cases:
        for name in ("straight", "scurve", "hairpin45L", "hairpin15R"):
            res, _ = sim_lfr.run(simlib.TRACKS[name](), over, wcfg)
            rows.append(line("%s  %s" % (label, name), res))
    return rows


def group_fault():
    """Faults must be reported with their own code, never ignored.

    A row passes when the robot stops with exactly the expected fault."""
    rows = []
    cases = (
        ("right wheel blocked while driving", {"motor_fault": "stall", "motor_fault_after_us": 4.0e6}, {}, 3),
        ("encoders silent", {"enc_sign_l": 0, "enc_sign_r": 0}, {}, 2),
        ("battery low", {"vref_rise": 1.05, "vref_after_us": 5.0e6}, {}, 4),
        ("lifted off the mat", {"lift_after_us": 5.0e6}, {"max_time": 8.0}, 5),
    )
    for label, wcfg, kw, want in cases:
        res, _ = sim_lfr.run(simlib.t_straight(15.0), None, wcfg, **kw)
        res["ok"] = res["fault"] == want
        res["reason"] += "  (fault %d expected)" % want
        rows.append(line(label, res))
    return rows


GROUPS = {
    "speed": group_speed, "motor": group_motor, "noise": group_noise, "wiring": group_wiring,
    "start": group_start, "shape": group_shape, "fault": group_fault,
}


def main():
    names = [a for a in sys.argv[1:] if not a.startswith("-")] or list(GROUPS)
    fails = 0
    total = 0
    for name in names:
        print("---- %s" % name)
        rows = GROUPS[name]()
        for row in rows:
            print(row)
            total += 1
            if row.startswith("FAIL"):
                fails += 1
    print("%d of %d runs failed" % (fails, total))
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
