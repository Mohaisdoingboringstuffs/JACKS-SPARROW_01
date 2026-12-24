"""Smoke test: run main.py on a PC with fake hardware and check that it
calibrates, waits, runs and follows the middle line without stopping.

    python tools/smoke_test.py
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mockhw  # noqa: E402

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
main, world = mockhw.load(os.path.join(HERE, "main.py"))

main.reset()
states = []
for t in range(6000):
    main.tick()
    states.append(main.state)
    assert main.fault == 0, "fault %d at tick %d" % (main.fault, t)

assert states[0] == main.ST_CALIB, "must start in CALIB"
assert main.ST_WAIT in states, "must pass through WAIT"
assert main.state == main.ST_RUN, "must end in RUN, got %d" % main.state
assert main.state_ticks > 1000, "must stay in RUN for a while"
assert max(abs(v) for v in main.pwm_out) <= 1000
print("smoke test OK: CALIB -> WAIT -> RUN after", states.index(main.ST_RUN), "ticks;",
      "pwm", main.pwm_out, "err_prev", main.err_prev)
