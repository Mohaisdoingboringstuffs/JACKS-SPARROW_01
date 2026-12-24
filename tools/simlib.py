# simlib.py - simulated robot, sensor bar, motors, encoders and tracks

"""Simulated robot for tools/sim_lfr.py.  Nothing here runs on the robot.

The robot model is deliberately plain: two wheels that reach their commanded
speed with a first-order lag, a chassis that turns from the speed difference of
the wheels, and eight sensor spots that look at a line drawn on the mat.
"""

import math
import random

import numpy as np

PITCH = 0.009525          # distance between two QTR-8A sensors, metres (3/8 inch)


def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


class Track:
    """A line drawn on the mat, built from one or more polylines.

    pts    corners of the line in metres; a None separates two polylines
    gaps   list of (s, length): stretches of the first polyline that are missing
    """

    def __init__(self, pts, width=0.020, gaps=()):
        polys = []
        cur = []
        for p in pts:
            if p is None:
                if len(cur) > 1:
                    polys.append(cur)
                cur = []
            else:
                cur.append((float(p[0]), float(p[1])))
        if len(cur) > 1:
            polys.append(cur)

        # no piece longer than 4 mm, so that the search windows along the line work
        polys = [_dense(p, 0.004) if len(p) == 2 and math.hypot(p[1][0] - p[0][0], p[1][1] - p[0][1]) > 0.004
                 else p for p in polys]

        xs, ys, x0l, y0l, dxl, dyl, lenl = [], [], [], [], [], [], []
        for poly in polys:
            xs = np.array([p[0] for p in poly])
            ys = np.array([p[1] for p in poly])
            dx = np.diff(xs)
            dy = np.diff(ys)
            seg = np.hypot(dx, dy)
            keep = seg > 1e-9
            x0l.append(xs[:-1][keep])
            y0l.append(ys[:-1][keep])
            dxl.append(dx[keep])
            dyl.append(dy[keep])
            lenl.append(seg[keep])
        self.x0 = np.concatenate(x0l)
        self.y0 = np.concatenate(y0l)
        self.dx = np.concatenate(dxl)
        self.dy = np.concatenate(dyl)
        self.len = np.concatenate(lenl)
        self.width = width
        self.gaps = list(gaps)
        self.s = np.concatenate(([0.0], np.cumsum(self.len)))
        self.mid = 0.5 * (self.s[:-1] + self.s[1:])       # s of the middle of each piece
        self.length = float(self.s[-1])
        # s at the end of the first polyline: where a run counts as finished
        self.main_len = float(self.s[len(lenl[0])])

    def dist(self, px, py, lo=None, hi=None):
        """Distance from one point to the line and the s of the nearest point.

        Only pieces whose middle lies in [lo, hi] are looked at when those are given.
        """
        t = ((px - self.x0) * self.dx + (py - self.y0) * self.dy) / (self.len * self.len)
        np.clip(t, 0.0, 1.0, out=t)
        d = np.hypot(px - (self.x0 + t * self.dx), py - (self.y0 + t * self.dy))
        if self.gaps:
            for gs, gl in self.gaps:
                d[(self.mid > gs) & (self.mid < gs + gl)] = np.inf
        if lo is not None:
            d[(self.mid < lo) | (self.mid > hi)] = np.inf
        i = int(np.argmin(d))
        if np.isinf(d[i]):
            return float("inf"), float("nan")
        return float(d[i]), float(self.s[i] + t[i] * self.len[i])

    def dist_many(self, px, py):
        """Distance to the line for several points at once (all pieces considered)."""
        t = ((px[:, None] - self.x0) * self.dx + (py[:, None] - self.y0) * self.dy) / (self.len * self.len)
        np.clip(t, 0.0, 1.0, out=t)
        d = np.hypot(px[:, None] - (self.x0 + t * self.dx), py[:, None] - (self.y0 + t * self.dy))
        if self.gaps:
            for gs, gl in self.gaps:
                d[:, (self.mid > gs) & (self.mid < gs + gl)] = np.inf
        i = np.argmin(d, axis=1)
        rows = np.arange(d.shape[0])
        dd = d[rows, i]
        ss = self.s[i] + t[rows, i] * self.len[i]
        return dd, ss

    def point(self, s):
        """Point and direction of the line at distance s."""
        s = clamp(s, 0.0, self.length)
        i = int(np.searchsorted(self.s, s, side="right") - 1)
        i = min(i, len(self.len) - 1)
        f = (s - self.s[i]) / self.len[i]
        x = self.x0[i] + f * self.dx[i]
        y = self.y0[i] + f * self.dy[i]
        return x, y, self.dx[i] / self.len[i], self.dy[i] / self.len[i]


def _path(steps, x=0.0, y=0.0, heading=0.0):
    """Corners of a line built from (length, turn in degrees) pieces."""
    pts = [(x, y)]
    for length, turn in steps:
        heading += math.radians(turn)
        x += length * math.cos(heading)
        y += length * math.sin(heading)
        pts.append((x, y))
    return pts


def _dense(pts, step=0.002):
    """Add corners so that no piece is longer than step."""
    out = [pts[0]]
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        n = max(1, int(math.hypot(x1 - x0, y1 - y0) / step))
        for k in range(1, n):
            f = k / n
            out.append((x0 + f * (x1 - x0), y0 + f * (y1 - y0)))
        out.append((x1, y1))
    return out


def _mirror(pts):
    return [(x, -y) for x, y in pts]


def t_straight(length=3.0):
    return Track([(0.0, 0.0), (length, 0.0)])


def t_gap(length=2.0, gap_s=1.0, gap_len=0.05):
    return Track([(0.0, 0.0), (length, 0.0)], gaps=[(gap_s, gap_len)])


def t_scurve(length=3.0, amp=0.08, wave=0.6):
    pts = []
    n = int(length / 0.002)
    for i in range(n + 1):
        x = length * i / n
        pts.append((x, amp * math.sin(2.0 * math.pi * x / wave)))
    return Track(pts)


def t_arc(radius=0.3, sweep=360.0):
    """A full circle of the given radius."""
    pts = []
    n = max(8, int(math.radians(abs(sweep)) * radius / 0.002))
    for i in range(n + 1):
        a = math.radians(sweep) * i / n
        pts.append((radius * math.sin(a), radius * (1.0 - math.cos(a))))
    return Track(pts)


def t_zigzag(leg=0.30, turns=(-90, 90, -90, 90, -90)):
    """Right-angle corners, turning each way in turn."""
    return Track(_dense(_path([(0.5, 0)] + [(leg, t) for t in turns] + [(leg, 0)])))


def t_corner(turn=-90.0, leg=0.5):
    return Track(_dense(_path([(leg, 0), (leg, turn), (leg, 0)])))


def t_hairpin(inner_deg=30.0, leg=0.6, turn=1):
    """Two legs meeting at a sharp point.  inner_deg is the angle between the legs
    (15 is a very narrow V, 90 is a right-angle corner).  turn = +1 left, -1 right."""
    pts = _path([(leg, 0), (leg, turn * (180.0 - inner_deg)), (leg, 0)])
    return Track(_dense(pts if turn > 0 else _mirror(pts)))


def t_cross(length=2.0, at=1.0, half=0.4):
    """A straight line crossed at right angles by another line.  The robot
    should drive straight on."""
    return Track(_dense([(0.0, 0.0), (length, 0.0)]) + [None] + _dense([(at, -half), (at, half)]))


def t_cross_gap(length=2.0, at=1.0, half=0.4, gap=0.03):
    """A crossing where the main line is interrupted just after it."""
    return Track(_dense([(0.0, 0.0), (length, 0.0)]) + [None] + _dense([(at, -half), (at, half)]),
                 gaps=[(at + 0.03, gap)])


TRACKS = {
    "straight": t_straight,
    "gap": t_gap,
    "scurve": t_scurve,
    "arc": t_arc,
    "zigzag": t_zigzag,
    "cornerL": lambda: t_corner(+90.0),
    "cornerR": lambda: t_corner(-90.0),
    "hairpin90L": lambda: t_hairpin(90.0, turn=+1),
    "hairpin90R": lambda: t_hairpin(90.0, turn=-1),
    "hairpin45L": lambda: t_hairpin(45.0, turn=+1),
    "hairpin45R": lambda: t_hairpin(45.0, turn=-1),
    "hairpin30L": lambda: t_hairpin(30.0, turn=+1),
    "hairpin30R": lambda: t_hairpin(30.0, turn=-1),
    "hairpin15L": lambda: t_hairpin(15.0, turn=+1),
    "hairpin15R": lambda: t_hairpin(15.0, turn=-1),
    "cross": t_cross,
    "cross_gap": t_cross_gap,
}


class World:
    """The robot: two motors with a first-order lag, the chassis, encoders and the sensor bar."""

    def __init__(self, track, cfg=None):
        cfg = cfg or {}
        self.track = track
        self.full = cfg.get("adc_full", 4095)
        self.k0 = cfg.get("k0_cpt", 9.0)                 # counts per tick at full power
        self.counts_per_m = cfg.get("counts_per_m", 880 / (math.pi * 0.030))
        self.vmax = self.k0 / self.counts_per_m * 1000.0  # metres per second at full power
        self.tau = cfg.get("tau_s", 0.025)
        self.track_w = cfg.get("track_width", 0.10)
        self.ahead = cfg.get("sensor_ahead", 0.030)
        self.spot_r = cfg.get("spot_r", 0.0035)
        self.line_w = cfg.get("line_width", track.width)
        self.noise = cfg.get("adc_noise", 8.0) * self.full / 4095.0
        self.dead_frac = cfg.get("motor_dead_frac", 0.06)
        self.mount = [1.0, -1.0 if cfg.get("right_mirrored", True) else 1.0]
        self.enc_phys = [cfg.get("enc_sign_l", 1), cfg.get("enc_sign_r", -1)]
        self.sensor0_left = cfg.get("sensor0_left", True)
        self.rng = random.Random(cfg.get("seed", 1))
        gain = [1.0 + self.rng.uniform(-0.10, 0.10) for _ in range(8)]
        if cfg.get("light_line", False):                 # dark mat, pale line
            self.mat_level, self.line_level = 0.88, 0.17
        else:
            self.mat_level, self.line_level = 0.17, 0.88
        self.white = [self.full * self.mat_level * g for g in gain]
        self.black = [self.full * self.line_level * g for g in gain]
        # Internal reference reading.  When the battery runs down the 3.3 V rail sags
        # and the reading rises by vref_rise from vref_after_us onwards.
        self.vref0 = round(1.21 / 3.3 * self.full)
        self.vref_rise = cfg.get("vref_rise", 1.0)
        self.vref_after_us = cfg.get("vref_after_us", 5.0e6)
        # state
        self.x, self.y, self.th = 0.0, 0.0, 0.0
        self.v = [0.0, 0.0]                               # wheel speeds, m/s, forwards positive
        self.enc_acc = [0.0, 0.0]
        self.pwm = [0, 0]                                 # what the motor driver is told, per mille
        self.drv = [(0, 0), (0, 0)]                       # driver input pins per motor (in1, in2)
        self.time_us = 0
        self.progress = 0.0
        self.cte = float("inf")
        self.motor_fault = cfg.get("motor_fault", None)   # e.g. "stall" to block a wheel
        self.motor_fault_after_us = cfg.get("motor_fault_after_us", 0.0)
        self.lift_after_us = cfg.get("lift_after_us", float("inf"))   # robot lifted off the mat

    # ----- start -----
    @property
    def vref(self):
        if self.time_us > self.vref_after_us:
            return round(self.vref0 * self.vref_rise)
        return self.vref0

    def place(self, s=0.05, lateral=0.0, yaw=0.0):
        x, y, cx, cy = self.track.point(s)
        self.th = math.atan2(cy, cx) + yaw
        # lateral: to the robot's left is positive
        self.x = x - lateral * cy
        self.y = y + lateral * cx
        self.progress = s
        self.sense()

    # ----- what the control code sees -----
    def sense(self):
        c, s = math.cos(self.th), math.sin(self.th)
        px = np.empty(9)
        py = np.empty(9)
        for i in range(8):
            k = i if self.sensor0_left else 7 - i
            ly = (3.5 - k) * PITCH                     # sensor 8 sits on the robot's right
            px[i] = self.x + self.ahead * c - ly * s
            py[i] = self.y + self.ahead * s + ly * c
        px[8] = self.x + self.ahead * c
        py[8] = self.y + self.ahead * s
        d, sp = self.track.dist_many(px, py)
        if self.time_us >= self.lift_after_us:             # off the mat: every sensor sees the mat
            d = np.full(9, np.inf)
        cov = np.clip((self.line_w / 2 + self.spot_r - d[:8]) / (2 * self.spot_r), 0.0, 1.0)
        out = []
        for i in range(8):
            k = i if self.sensor0_left else 7 - i
            raw = self.white[k] + (self.black[k] - self.white[k]) * cov[i]
            raw += self.rng.gauss(0.0, self.noise)
            out.append(int(clamp(raw, 0, self.full)))
        # progress and cross-track error of the middle of the sensor bar.  The error is the
        # distance to the nearest piece of line anywhere; the progress only moves forward and
        # only along the first polyline (where the finish is).
        db, sb = self.track.dist(px[8], py[8])
        self.cte = db
        if not math.isnan(sb) and sb <= self.track.main_len:
            self.progress = max(self.progress, sb)
        return out

    def encoders(self):
        return [int(math.floor(self.enc_acc[i])) & 0xFFFF for i in range(2)]

    # ----- what the control code sets -----
    def set_pwm(self, motor, per_mille, in1, in2):
        self.drv[motor] = (in1, in2)
        self.pwm[motor] = per_mille

    # ----- time passing -----
    def advance(self, us, sub=50):
        """Move the robot forward by us microseconds."""
        n = max(1, int(round(us / sub)))
        dt = us / n / 1e6
        for _ in range(n):
            for i in range(2):
                in1, in2 = self.drv[i]
                if in1 and not in2:
                    p = self.pwm[i] / 1000.0
                elif in2 and not in1:
                    p = -self.pwm[i] / 1000.0
                else:
                    p = 0.0
                if self.motor_fault == "stall" and i == 1 and p != 0.0 and self.time_us >= self.motor_fault_after_us:
                    p = 0.0
                vt = p * self.vmax
                mag = max(0.0, abs(vt) - self.dead_frac * self.vmax)
                vt = math.copysign(mag, vt) if vt else 0.0
                vt *= self.mount[i]
                self.v[i] += (vt - self.v[i]) * dt / self.tau
            v = 0.5 * (self.v[0] + self.v[1])
            w = (self.v[1] - self.v[0]) / self.track_w   # right wheel faster: turns left
            self.x += v * math.cos(self.th) * dt
            self.y += v * math.sin(self.th) * dt
            self.th += w * dt
            for i in range(2):
                self.enc_acc[i] += self.v[i] * self.counts_per_m * dt * self.enc_phys[i]
        self.time_us += us
