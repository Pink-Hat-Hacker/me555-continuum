"""
spirob_teleop.py - drive the three-tendon SpiRobs-style arm the way the paper's 3-cable videos do.

    python spirob_teleop.py --dry-run     practise in the window, no servos touched
    python spirob_teleop.py               real servos (auto-detects /dev/cu.usbmodem*)
    python -m unittest test_spirob_teleop

Needs pygame (pip install pygame) and, for real servos, multi_torque.py in the same folder.

LOGS: each session writes logs/<start time>.csv, one row per control tick (50 Hz), and after you
quit, a .png next to it of aim, cable pull and tension (needs matplotlib). Columns, with units
and signs; the last six repeat for tendons A, B and C (A_cmd_mm, ...). Empty = no value.
    t_s               s since the session started
    aim_deg           deg, 0..360, counterclockwise in the arm's frame (tendons at 32, 152, 272)
    near, far         0..1
    cmd_mm            mm of cable asked for. + = pulled in, - = let out, 0 = where it started
    meas_mm           mm of cable the servo has actually moved, same signs
    cmd_speed_mm_s    mm/s sent to the servo. + = winding in, - = paying out. Empty in --dry-run
    meas_speed_mm_s   mm/s, change in meas_mm since the previous row, same signs
    tension_n         N, filtered estimate from motor current (not a load cell, uncalibrated).
                      + = servo driving to pull the cable tighter, - = driving to let it out
                      (not compression: a cable cannot push). Empty in --dry-run
    current_ma        mA, raw unfiltered motor current. A magnitude: never negative

WHAT IS COMMANDED: CABLE LENGTH, NOT FORCE
Each servo is told how many mm of cable to have pulled in (+) or let out (-) compared with
where it was when the program started, and it turns either way to get there. (Force control
was tried first; this arm bends at 1-3 N and the servos cannot feel less than about 6 N, so
they wound in forever and never reversed.) START WITH THE ARM STRAIGHT AND THE CABLES JUST
TAUT - use the trim keys below to get there; that state is "zero".

THE IDEA (from the SpiRobs paper, "Bioinspired grasping strategy" and "3-cable SpiRobs")
    AIM    a compass direction around the base: where the object is
    NEAR   0..1  pull on the aim side      (the paper's F2)
    FAR    0..1  pull on the opposite side (the paper's F1: curl up / pack)
Bending toward a direction means pulling the cables on that side AND letting out the ones on
the other side: each cable moves PULL_MAX_MM * (NEAR - FAR) * cos(aim - its angle), times
RELEASE_RATIO when that lets cable out (so the spools do not unwind). NEAR and
FAR together cancel as bending and instead shorten all three a little (SQUEEZE_MM), which
stiffens the arm.

CONTROLS (also listed in the window)
    Gamepad   left stick = aim, and how far you push = NEAR.  RT = NEAR.  LT = FAR.
              right stick left/right = swing the aim
              L1 = whip   R1 = whip + grab   X (cross) = relax
              hold square / triangle / circle = wind tendon A / B / C in
              D-pad right / left = all three in / out. While holding square / triangle / circle,
              it moves only those tendons (left = let them out)
    Mouse     click or drag in the circle = aim and NEAR (stays where you leave it)
              scroll = FAR up/down   right-click = relax
    Keyboard  arrows = push the bend left/right/up/down   A/D = swing the aim around
              W/S = FAR up/down
              H = whip   J = whip + grab   Space = relax (straight)   C = clear faults
              [ ] = rotate the picture to match where you sit   Q or Esc = quit (goes limp)
    Position  "Run positioning" button: the trajectory of matlab/LogSpiral_sim.m (curl on A, B,
              C; steer 360 deg at 50 % and 90 %; all three together), paced so no cable exceeds
              the speed setting. Click again, or use any NEAR / FAR control, to stop.
    Speed     , / . (or pad D-pad down / up, or drag the slider) = cable speed down / up,
              trim controls included
    Trim      hold 1 / 2 / 3 = wind tendon A / B / C in; with Shift = let it out
              hold = / - = all three in / out (hold - to free a collapsed arm)
"""
import argparse
import csv
import math
import time
from dataclasses import replace
from pathlib import Path

# ---------------------------------------------------------------------------
# Configuration - edit these
# ---------------------------------------------------------------------------
PORT = None                        # None = auto-detect; or "/dev/cu.usbmodem1101", or --port
SERVO_IDS = [1, 2, 3]              # tendon A, B, C
NAMES = ["A", "B", "C"]
TENDON_ANGLES_DEG = [32.0, 152.0, 272.0]   # where each tendon sits around the base (MATLAB legend)
SCREEN_ROTATION_DEG = 0.0          # turns the picture so "up" on screen is "away from you"; [ ] keys

PULL_MAX_MM = 175.0                # cable pulled at full NEAR or FAR: a full curl on the real arm
RELEASE_RATIO = 0.45                # a cable being let out gets this fraction of the geometric amount,
                                   # so spools do not unwind. Raise it if slack-side cables hold the
                                   # arm back, lower it if they still unspool
SQUEEZE_MM = 4.0                   # all three shortened by this when NEAR and FAR are both full
PULL_LIMIT_MM = 200.0              # no cable is ever asked to move further than this from zero
                                   # (the spool holds ~3 turns = ~340 mm)
SPEED_MM_PER_S = 60.0              # cable speed at start: manual moves, and the servo speed cap
SPEED_MIN_MM_PER_S, SPEED_MAX_MM_PER_S = 10.0, 85.0   # ST3215 tops out near 85 mm/s on this spool
SPEED_STEP_MM_PER_S = 5.0          # per , / . press
MACRO_SLEW_MM_PER_S = 1000.0       # ... and during a whip (then only servo speed limits it)
TICK_HZ = 50

# Servo side. Speed and strength are tied together: TORQUE_LIMIT caps how hard a servo can
# pull, and also how fast it can spin. Raise both for a snappier whip, carefully.
TORQUE_LIMIT = 500                 # 0..1000 = 0..100 % of stall torque
MAX_SPEED_STEPS_S = 2150.0         # 4096 steps = 1 turn = ~115 mm of cable, so 2150 is ~60 mm/s
                                   # (Teleop sets it from the speed control; this is the default)
LOAD_SIGN = -1                     # these servos report load with the opposite sign: with +1,
                                   # tension read negative while winding in and WIND_STOP_MA never tripped
POSITION_GAIN = 8.0                # steps/s of speed per step of error; lower if a servo buzzes
WIND_STOP_MA = 400.0               # stop winding IN while motor current is above this (jam guard).
                                   # This caps cable tension: 400 mA ~ 24 N

KEY_RATE = 0.7                     # NEAR / FAR change per second while a key is held
AIM_RATE_DEG_S = 120.0             # A / D
SCROLL_STEP = 0.05
STICK_DEADZONE = 0.2

# Whip: sawtooth on the far side (wind up, then let go at once); "grab" then pulls the aim side.
WHIP_WIND_S, WHIP_HOLD_S, WHIP_GRAB_DELAY_S = 2.0, 0.3, 0.5
COMMAND_TIMEOUT_S = 0.5

# Positioning run (matlab/LogSpiral_sim.m). Its full curl is PULL_MAX_MM here.
POSITION_AMPS = (0.5, 0.9)         # curl amounts for the two 360 deg sweeps
POSITION_AXIAL_MM = 150.0           # all three together. The sim asks 195 mm from an assumed, untested
                                   # axial model, so this is deliberately much smaller

LOG_DIR = Path(__file__).resolve().parent / "logs"
DEBUG_PRINT_S = 0.25               # how often to print while moving


# ---------------------------------------------------------------------------
# Cable mapping
# ---------------------------------------------------------------------------
def pulls(aim, near, far, pull_max=PULL_MAX_MM, squeeze=SQUEEZE_MM, angles_deg=TENDON_ANGLES_DEG):
    """mm of cable to pull in (+) or let out (-) on each tendon.

    A tendon sitting exactly on the aim side shortens the most, one on the opposite side
    lengthens the most, and one at right angles does not change: that is cos(aim - angle).
    Lengthening is then scaled by RELEASE_RATIO."""
    bend = pull_max * (near - far)
    both = squeeze * min(near, far)
    moves = (bend * math.cos(aim - math.radians(a)) for a in angles_deg)
    return [(m if m > 0 else m * RELEASE_RATIO) + both for m in moves]


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


class Timeline:
    """Plays (seconds, near, far) steps as straight ramps; 0 seconds = jump."""

    def __init__(self, near, far, steps):
        self.start = self.cur = (near, far)
        self.steps, self.t = list(steps), 0.0

    @property
    def done(self):
        return not self.steps

    def advance(self, dt):
        while self.steps:
            dur, n1, f1 = self.steps[0]
            if dur <= 0 or self.t + dt >= dur:
                dt = max(0.0, dt - max(0.0, dur - self.t))
                self.start = self.cur = (n1, f1)
                self.t = 0.0
                self.steps.pop(0)
            else:
                self.t += dt
                k = self.t / dur
                self.cur = (self.start[0] + k * (n1 - self.start[0]),
                            self.start[1] + k * (f1 - self.start[1]))
                break
        return self.cur


def positioning_segments(pull_max=PULL_MAX_MM):
    """The LogSpiral_sim trajectory as (label, mm, pose). pose(s), s = 0..1, gives
    (aim, near, common mm); mm is the fastest cable travel per unit s, which sets the pace."""
    def ease(s):
        return 0.5 - 0.5 * math.cos(math.pi * s)

    def ramp(label, aim, amp):                 # ease in, then back out
        mm = math.pi / 2 * amp * pull_max
        return [(label, mm, lambda s: (aim, amp * ease(s), 0.0)),
                (label + ", release", mm, lambda s: (aim, amp * ease(1 - s), 0.0))]

    out = []
    for name, deg in zip(NAMES, TENDON_ANGLES_DEG):
        out += ramp(f"curl on {name}", math.radians(deg), 1.0)
    for amp in POSITION_AMPS:
        up, down = ramp(f"curl toward 0 deg, {amp:.0%}", 0.0, amp)
        sweep = (f"steer 360 deg, {amp:.0%}", 2 * math.pi * amp * pull_max,
                 lambda s, amp=amp: (2 * math.pi * s, amp, 0.0))
        out += [up, sweep, down]
    mm = math.pi / 2 * POSITION_AXIAL_MM
    out += [("all three in", mm, lambda s: (0.0, 0.0, POSITION_AXIAL_MM * ease(s))),
            ("all three out", mm, lambda s: (0.0, 0.0, POSITION_AXIAL_MM * ease(1 - s)))]
    return out


class Teleop:
    """Holds AIM / NEAR / FAR, runs the whip, and sends cable pulls to the bus."""

    def __init__(self, bus, ids=SERVO_IDS, pull_max=PULL_MAX_MM):
        self.bus, self.ids, self.pull_max = bus, list(ids), pull_max
        self.trim = [0.0] * len(self.ids)      # mm; moves each cable's "zero"
        self.aim = math.radians(90.0)
        self.near = self.far = 0.0             # set by keys, mouse, whip; stay where left
        self.live_near = self.live_far = 0.0   # gamepad: spring back when you let go
        self.timeline = None
        self.segments, self.segment, self.s = [], 0, 0.0   # positioning run; empty = not running
        self.common = 0.0                      # mm pulled on all three, only used by positioning
        self.sent = [0.0] * len(self.ids)
        self.faults = {}
        self.set_speed(SPEED_MM_PER_S)

    def set_speed(self, mm_s):
        """Cable speed (mm/s) for manual moves, and the servos' speed cap (which also limits
        the whip)."""
        self.speed = clamp(mm_s, SPEED_MIN_MM_PER_S, SPEED_MAX_MM_PER_S)
        if self.timeline is None:
            self.slew = self.speed
        self.bus.set_max_speed_mm(self.speed)

    # ---- manual input (anything here stops a running whip where it is)
    def _manual(self):
        self.timeline, self.slew = None, self.speed
        self.segments, self.common = [], 0.0

    def set_vector(self, x, y):
        """Bend vector in the arm's frame: direction = aim, length (0..1) = NEAR."""
        self._manual()
        r = math.hypot(x, y)
        if r > 1e-6:
            self.aim = math.atan2(y, x)
        self.near = min(1.0, r)

    def nudge(self, dx, dy):
        self.set_vector(self.near * math.cos(self.aim) + dx, self.near * math.sin(self.aim) + dy)

    def rotate(self, d_rad):
        self.aim += d_rad                      # aiming never interrupts a whip

    def add_far(self, d):
        self._manual()
        self.far = clamp(self.far + d, 0.0, 1.0)

    def set_live(self, aim=None, stick=0.0, near=0.0, far=0.0):
        """Gamepad state every tick. The stick's push counts as NEAR only when no whip is running."""
        if aim is not None:
            self.aim = aim
        self.live_near = clamp(max(near, stick if self.timeline is None and not self.segments else 0.0), 0.0, 1.0)
        self.live_far = clamp(far, 0.0, 1.0)

    def add_trim(self, i, d_mm):
        """Wind tendon i in (+) or out (-); i = None for all three. Does not stop a whip."""
        for k in (range(len(self.ids)) if i is None else [i]):
            self.trim[k] = clamp(self.trim[k] + d_mm, -PULL_LIMIT_MM, PULL_LIMIT_MM)

    def pad_trim(self, held, side, dt):
        """Gamepad trim. held = tendon button states (A, B, C), side = D-pad right (+1) / left (-1).
        Held tendons wind in, or follow the D-pad; with none held the D-pad moves all three."""
        d = self.speed * dt
        for i, h in enumerate(held):
            if h:
                self.add_trim(i, (side or 1) * d)
        if side and not any(held):
            self.add_trim(None, side * d)

    def relax(self):
        self._manual()
        self.near = self.far = 0.0

    # ---- positioning run
    def toggle_positioning(self):
        running = bool(self.segments)
        self.relax()
        if not running:
            self.segments, self.segment, self.s = positioning_segments(self.pull_max), 0, 0.0
            print(f"[debug] positioning: {self.segments[0][0]}")
        else:
            print("[debug] positioning: stopped")

    def _advance_positioning(self, dt):
        # first get from wherever the arm was to the start pose, so the run is not distorted
        if self.segment == 0 and self.s == 0.0:
            self.aim, self.near, self.common = self.segments[0][2](0.0)
            if any(abs(t - s) > 0.1 for t, s in zip(self.targets(), self.sent)):
                return
        _, mm, pose = self.segments[self.segment]
        self.s = min(1.0, self.s + dt * self.speed / mm)
        self.aim, self.near, self.common = pose(self.s)
        if self.s == 1.0:
            self.segment, self.s = self.segment + 1, 0.0
            if self.segment == len(self.segments):
                self.segments = []
                print("[debug] positioning: done")
            else:
                print(f"[debug] positioning: {self.segments[self.segment][0]}")

    # ---- whip
    def whip(self, grab=False):
        self.segments, self.common = [], 0.0
        wind = max(WHIP_WIND_S, self.pull_max / self.speed)   # long enough to reach full FAR
        steps = [(wind, 0.0, 1.0), (WHIP_HOLD_S, 0.0, 1.0), (0.0, 0.0, 0.0)]
        if grab:
            steps += [(WHIP_GRAB_DELAY_S, 0.0, 0.0), (0.0, 1.0, 0.0)]
        self.timeline, self.slew = Timeline(self.near, self.far, steps), MACRO_SLEW_MM_PER_S

    # ---- every tick
    def totals(self):
        return max(self.near, self.live_near), max(self.far, self.live_far)

    def targets(self):
        near, far = self.totals()
        return [clamp(p + self.common, -PULL_LIMIT_MM, PULL_LIMIT_MM) + t
                for p, t in zip(pulls(self.aim, near, far, self.pull_max), self.trim)]

    def tick(self, dt):
        if self.timeline:
            self.near, self.far = self.timeline.advance(dt)
            if self.timeline.done:
                self.timeline, self.slew = None, self.speed
        if self.segments:
            self._advance_positioning(dt)
        step = self.slew * dt
        self.sent = [s + clamp(t - s, -step, step) for s, t in zip(self.sent, self.targets())]
        for sid, f in zip(self.ids, self.sent):
            self.bus.set_pull_mm(sid, f)
        self.bus.raise_if_error()
        status = self.bus.status()
        faults = {sid: status[sid]["fault"] for sid in self.ids if status[sid].get("fault")}
        if set(faults) - set(self.faults):     # a new fault: straighten the others too
            self.relax()
        self.faults = faults
        return status

    def clear_faults(self):
        for sid in list(self.faults):
            self.bus.clear_fault(sid)


# ---------------------------------------------------------------------------
# Buses
# ---------------------------------------------------------------------------
class MockBus:
    """Stands in for the servo bus in --dry-run: no hardware, 'measured' pull lags the target."""

    def __init__(self, ids=SERVO_IDS):
        self.ids = list(ids)
        self.target = {i: 0.0 for i in self.ids}
        self.pull = {i: 0.0 for i in self.ids}

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False

    def start(self):
        pass

    def run_in_background(self, rate_hz=100):
        pass

    def set_pull_mm(self, sid, mm):
        self.target[sid] = mm

    def set_max_speed_mm(self, mm_s):
        pass

    def release_all(self):
        pass

    def clear_fault(self, sid):
        pass

    def raise_if_error(self):
        pass

    def status(self):
        out = {}
        for i in self.ids:
            self.pull[i] += 0.15 * (self.target[i] - self.pull[i])
            out[i] = {"state": "regulating", "pull_mm": self.pull[i], "current_ma": 0.0, "fault": None}
        return out


def with_length_control(bus_class):
    """Subclass of TorqueBus that moves each cable to a length instead of a force.

    TorqueBus already reads every servo, counts the steps each has turned, sends speeds, and
    handles the watchdog and lost servos. This keeps all of that and replaces one decision:
    the speed sent to a motor is POSITION_GAIN * (steps it should have wound in - steps it
    has), in either direction. Hooks the private _track() (called with every position
    reading) and _guard() (called once per control step for every running motor)."""

    class LengthBus(bus_class):
        def __init__(self, *args, gain=POSITION_GAIN, max_speed=MAX_SPEED_STEPS_S,
                     wind_stop_ma=WIND_STOP_MA, **kwargs):
            super().__init__(*args, **kwargs)
            self._gain, self._max_speed, self._wind_stop_ma = gain, max_speed, wind_stop_ma
            self._wound = {sid: 0 for sid in self.motors}      # steps wound in since start
            self._goal = {sid: 0.0 for sid in self.motors}
            self._mm_per_step = {sid: 2 * math.pi * m.cfg.spool_radius_m * 1000 / 4096
                                 for sid, m in self.motors.items()}

        def set_pull_mm(self, sid, mm):
            self._motor(sid)
            with self._lock:
                self._goal[sid] = mm / self._mm_per_step[sid]
            self.set_torque(sid, 100)          # any pull above 0: keeps the motor on, feeds the watchdog

        def set_max_speed_mm(self, mm_s):
            self._max_speed = mm_s / min(self._mm_per_step.values())

        def _track(self, m, pos):
            d = super()._track(m, pos)
            self._wound[m.cfg.id] += d * m.cfg.direction
            return d

        def _guard(self, m, moved, speed, target):
            sid = m.cfg.id
            with self._lock:
                err = self._goal[sid] - self._wound[sid]
            m.travel = 0
            if abs(err) < 3:                   # a few steps (~0.1 mm): close enough, sit still
                return 0.0
            v = clamp(self._gain * err, -self._max_speed, self._max_speed)
            pull = m.reg.tension_ma
            if v > 0 and pull is not None and pull > self._wind_stop_ma:
                v = 0.0                        # something is resisting hard: don't wind in further
            return m.cfg.direction * v

        def status(self):
            out = super().status()
            for sid in out:
                out[sid]["pull_mm"] = self._wound[sid] * self._mm_per_step[sid]
                out[sid]["cmd_speed_mm_s"] = (out[sid]["speed_cmd"] * self.motors[sid].cfg.direction
                                              * self._mm_per_step[sid])
            return out

    return LengthBus


def make_bus(dry_run, port=None):
    if dry_run:
        return MockBus(SERVO_IDS)
    from multi_torque import MOTORS, TorqueBus    # imported here so --dry-run needs no serial setup
    motors = sorted((m for m in MOTORS if m.id in SERVO_IDS), key=lambda m: SERVO_IDS.index(m.id))
    if len(motors) != len(SERVO_IDS):
        raise SystemExit(f"SERVO_IDS {SERVO_IDS} not all found in multi_torque.MOTORS")
    motors = [replace(m, torque_limit=TORQUE_LIMIT, load_sign=LOAD_SIGN) for m in motors]
    return with_length_control(TorqueBus)(port or PORT, motors, command_timeout=COMMAND_TIMEOUT_S,
                                          watchdog_action="release", on_exit="release")


# ---------------------------------------------------------------------------
# Session log: terminal debug lines, one CSV row per tick, one PNG after quitting
# ---------------------------------------------------------------------------
TENDON_COLUMNS = ["cmd_mm", "meas_mm", "cmd_speed_mm_s", "meas_speed_mm_s", "tension_n", "current_ma"]
LOG_COLUMNS = ["t_s", "aim_deg", "near", "far"] + [f"{n}_{c}" for n in NAMES for c in TENDON_COLUMNS]


class SessionLog:
    """Columns, units and signs are described at the top of the file."""

    def __init__(self, path, now=None):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.file = open(self.path, "w", newline="", buffering=1)   # per line: survives a crash
        self.writer = csv.DictWriter(self.file, fieldnames=LOG_COLUMNS)
        self.writer.writeheader()
        self.start = time.monotonic() if now is None else now
        self.previous = None                   # (now, row) of the previous tick
        self.printed, self.moved = -math.inf, False
        self.events, self.peak = set(), {}

    def update(self, teleop, status, now):
        for sid, fault in teleop.faults.items():
            if (sid, fault) not in self.events:
                print(f"[debug] FAULT servo {sid}: {fault}")
        self.events = set(teleop.faults.items())

        near, far = teleop.totals()
        row = {"t_s": now - self.start, "aim_deg": math.degrees(teleop.aim) % 360,
               "near": near, "far": far}
        then, last = self.previous or (None, {})
        for name, sid, mm in zip(NAMES, teleop.ids, teleop.sent):
            st = status.get(sid, {})
            meas, was = st.get("pull_mm"), last.get(f"{name}_meas_mm")
            row[f"{name}_cmd_mm"] = mm
            row[f"{name}_meas_mm"] = meas
            row[f"{name}_cmd_speed_mm_s"] = st.get("cmd_speed_mm_s")
            row[f"{name}_meas_speed_mm_s"] = (
                None if meas is None or was is None or now <= then else (meas - was) / (now - then))
            row[f"{name}_tension_n"] = tension = st.get("force_n")
            row[f"{name}_current_ma"] = st.get("current_ma")
            if tension is not None:
                self.peak[name] = max(self.peak.get(name, 0.0), abs(tension))
            if abs(mm - last.get(f"{name}_cmd_mm", 0.0)) > 0.01:
                self.moved = True
        self.writer.writerow(row)
        self.previous = now, row

        if self.moved and now - self.printed >= DEBUG_PRINT_S:
            self.printed, self.moved = now, False
            cables = "  ".join(
                f"{n} {row[f'{n}_cmd_mm']:+6.1f}mm "
                + ("--N" if row[f"{n}_tension_n"] is None else f"{row[f'{n}_tension_n']:+.1f}N")
                for n in NAMES)
            print(f"[debug] t={row['t_s']:5.2f}s aim={row['aim_deg']:3.0f} "
                  f"near={near:.2f} far={far:.2f} | {cables}")

    def close(self):
        self.file.close()
        peaks = "  ".join(f"{n} {self.peak[n]:.1f}N" if n in self.peak else f"{n} --" for n in NAMES)
        print(f"[debug] session end, peak tension {peaks} -> {self.path}")

    def plot(self):
        """PNG of the whole session. Slow, so only call with the servos already stopped."""
        with open(self.path, newline="") as f:
            rows = list(csv.DictReader(f))
        if not rows:
            return
        try:
            from matplotlib.figure import Figure   # no pyplot: nothing to open or close
        except ImportError:
            print(f"matplotlib not installed: no plot, data is in {self.path}")
            return

        def col(key):
            return [float(r[key]) if r[key] else math.nan for r in rows]

        t = col("t_s")
        fig = Figure(figsize=(14, 9), layout="constrained")
        aim, amount, cable, tension = fig.subplots(4, 1, sharex=True)
        aim.plot(t, col("aim_deg"), ".", color="black", markersize=2)   # dots: no false line at 360 -> 0
        aim.set(ylabel="aim (deg)", ylim=(0, 360), title=self.path.stem)
        amount.plot(t, col("near"), label="NEAR")
        amount.plot(t, col("far"), label="FAR")
        amount.set(ylabel="0..1", ylim=(-0.05, 1.05))
        for name, color in zip(NAMES, TENDON_C):
            c = [v / 255 for v in color]
            cable.plot(t, col(f"{name}_cmd_mm"), color=c, label=f"{name} asked")
            cable.plot(t, col(f"{name}_meas_mm"), "--", color=c, label=f"{name} measured")
            tension.plot(t, col(f"{name}_tension_n"), color=c, label=name)
        cable.set(ylabel="cable pull (mm)")
        tension.set(ylabel="tension (N, est.)", xlabel="time (s)")
        if not self.peak:
            tension.text(0.5, 0.5, "no tension data (dry run)", ha="center", transform=tension.transAxes)
        for ax in (amount, cable, tension):
            ax.legend(loc="upper right", fontsize=8, ncols=3)
        fig.savefig(self.path.with_suffix(".png"), dpi=110)
        print(f"plot saved to {self.path.with_suffix('.png')}")


# ---------------------------------------------------------------------------
# Window: keyboard + mouse + gamepad
# ---------------------------------------------------------------------------
BG, FG, DIM = (24, 26, 30), (230, 230, 230), (120, 124, 132)
NEAR_C, FAR_C, WARN_C = (80, 190, 255), (255, 160, 60), (255, 90, 90)
TENDON_C = [(230, 80, 80), (90, 200, 110), (240, 190, 70)]     # as in the MATLAB plots
HELP = [
    ("L stick / drag / arrows", "aim + NEAR (bend toward)"),
    ("RT", "NEAR"),
    ("LT / scroll / W S", "FAR (curl back)"),
    ("A D  (R stick)", "swing the aim"),
    ("H / J  (pad L1 / R1)", "whip / whip + grab"),
    ("Space / right-click  (pad X)", "relax"),
    ("1 2 3   (+Shift)", "trim in (out); pad: sq tri circle"),
    ("=  -  (D-pad right / left)", "trim all in / out"),
    (",   .  (D-pad down / up)", "speed down / up (or drag the slider)"),
    ("C   [ ]   Q", "clear faults, rotate view, quit"),
]


def run_window(bus, dry_run, log):
    import pygame
    pygame.init()
    screen = pygame.display.set_mode((1080, 620))
    pygame.display.set_caption("SpiRob teleop" + ("  [dry run]" if dry_run else ""))
    font, small = pygame.font.SysFont(None, 26), pygame.font.SysFont(None, 21)
    clock = pygame.time.Clock()

    pad = None
    try:
        from pygame._sdl2 import controller as sdl_pad
        sdl_pad.init()
        if sdl_pad.get_count() and sdl_pad.is_controller(0):
            pad = sdl_pad.Controller(0)
    except Exception as exc:                   # no gamepad support: keyboard and mouse still work
        print(f"gamepad unavailable: {exc}")

    teleop = Teleop(bus)
    rot = math.radians(SCREEN_ROTATION_DEG)
    cx, cy, R = 300, 310, 230
    dragging, sliding, status, running = False, False, {}, True
    SLIDER = pygame.Rect(20, 94, 150, 12)
    POSITION_BUTTON = pygame.Rect(620, 202, 200, 34)

    def slide_to(mx):
        k = clamp((mx - SLIDER.x) / SLIDER.w, 0.0, 1.0)
        teleop.set_speed(SPEED_MIN_MM_PER_S + k * (SPEED_MAX_MM_PER_S - SPEED_MIN_MM_PER_S))

    def to_screen(angle, r):
        return cx + r * math.cos(angle + rot), cy - r * math.sin(angle + rot)

    def text(s, x, y, color=FG, f=None):
        screen.blit((f or font).render(s, True, color), (x, y))

    def draw():
        screen.fill(BG)
        near, far = teleop.totals()
        pygame.draw.circle(screen, DIM, (cx, cy), R, 1)
        pygame.draw.circle(screen, DIM, (cx, cy), R // 2, 1)
        for i, a in enumerate(TENDON_ANGLES_DEG):               # tendons: dot grows with tension
            k = (teleop.sent[i] - teleop.trim[i]) / teleop.pull_max
            x, y = to_screen(math.radians(a), R + 22)
            pygame.draw.circle(screen, TENDON_C[i], (x, y), 11 + 10 * clamp(k, 0, 1))
            text(NAMES[i], x - 6, y - 9, BG, small)
        pygame.draw.line(screen, DIM, to_screen(teleop.aim + math.pi, R), to_screen(teleop.aim, R), 1)
        pygame.draw.line(screen, FAR_C, (cx, cy), to_screen(teleop.aim + math.pi, far * R), 6)
        pygame.draw.line(screen, NEAR_C, (cx, cy), to_screen(teleop.aim, near * R), 6)
        pygame.draw.circle(screen, NEAR_C, to_screen(teleop.aim, near * R), 9)
        pygame.draw.circle(screen, FG, to_screen(teleop.aim, R), 6)             # the aim
        text("AIM", *to_screen(teleop.aim, R + 48), DIM, small)
        text(f"NEAR {near:4.2f}", 20, 16, NEAR_C)
        text(f"FAR  {far:4.2f}", 20, 42, FAR_C)
        text(f"SPEED {teleop.speed:3.0f} mm/s", 20, 68)
        pygame.draw.rect(screen, DIM, SLIDER, 1)
        k = (teleop.speed - SPEED_MIN_MM_PER_S) / (SPEED_MAX_MM_PER_S - SPEED_MIN_MM_PER_S)
        pygame.draw.rect(screen, FG, (SLIDER.x, SLIDER.y, k * SLIDER.w, SLIDER.h))

        x0, span = 620, max(teleop.pull_max, 1.0) * 1.3
        for i, sid in enumerate(teleop.ids):                    # cable bars: middle = zero, right = pulled in
            y = 30 + i * 46
            st = status.get(sid, {})
            mid = x0 + 130

            def bar_x(mm):
                return mid + 100 * clamp(mm / span, -1, 1)
            text(f"{NAMES[i]}", x0, y, TENDON_C[i])
            pygame.draw.rect(screen, DIM, (x0 + 30, y, 200, 20), 1)
            x1 = bar_x(teleop.sent[i])
            pygame.draw.rect(screen, TENDON_C[i], (min(mid, x1), y, abs(x1 - mid), 20))
            pygame.draw.line(screen, DIM, (mid, y - 3), (mid, y + 23), 1)
            meas = st.get("pull_mm")
            if meas is not None:
                pygame.draw.line(screen, FG, (bar_x(meas), y - 4), (bar_x(meas), y + 24), 2)
            label = f"{teleop.sent[i]:+6.1f} mm" + ("" if meas is None else f"  ({meas:+6.1f})")
            text(label, x0 + 240, y, FG, small)
            cur = st.get("current_ma")
            text(f"{st.get('state', '')}   trim {teleop.trim[i]:+.1f}" + ("" if cur is None else f"   {cur:.0f} mA"),
                 x0 + 30, y + 22, DIM, small)
        text("bar = asked, white tick and (..) = where the servo is", x0, 172, DIM, small)

        running = bool(teleop.segments)
        pygame.draw.rect(screen, NEAR_C if running else DIM, POSITION_BUTTON, 0 if running else 2, 6)
        text("Stop positioning" if running else "Run positioning", x0 + 26, 210, BG if running else FG)
        if running:
            text(teleop.segments[teleop.segment][0], x0, 244, NEAR_C, small)
        if teleop.timeline:
            text("whip running ...", x0 + 220, 212, NEAR_C, small)
        for i, (what, does) in enumerate(HELP):
            text(what, x0 - 40, 360 + i * 21, FG, small)
            text(does, x0 + 170, 360 + i * 21, DIM, small)
        y = 580
        if teleop.faults:
            text("FAULT  " + "; ".join(f"{NAMES[teleop.ids.index(s)]}: {f}" for s, f in teleop.faults.items())[:95]
                 + "   (C to clear)", 20, y, WARN_C, small)
        else:
            text(("DRY RUN - no servos.  " if dry_run else "") + (f"Gamepad: {pad.name}" if pad else "No gamepad"),
                 20, y, DIM, small)
        pygame.display.flip()

    try:
        while running:
            dt = min(clock.tick(TICK_HZ) / 1000.0, 0.1)
            for e in pygame.event.get():
                if e.type == pygame.QUIT:
                    running = False
                elif e.type == pygame.KEYDOWN:
                    if e.key in (pygame.K_q, pygame.K_ESCAPE):
                        running = False
                    elif e.key == pygame.K_SPACE:
                        teleop.relax()
                    elif e.key == pygame.K_h:
                        teleop.whip()
                    elif e.key == pygame.K_j:
                        teleop.whip(grab=True)
                    elif e.key == pygame.K_c:
                        teleop.clear_faults()
                    elif e.key in (pygame.K_LEFTBRACKET, pygame.K_RIGHTBRACKET):
                        rot += math.radians(15 if e.key == pygame.K_LEFTBRACKET else -15)
                    elif e.key in (pygame.K_COMMA, pygame.K_PERIOD):
                        teleop.set_speed(teleop.speed + SPEED_STEP_MM_PER_S
                                         * (1 if e.key == pygame.K_PERIOD else -1))
                elif e.type == pygame.MOUSEBUTTONDOWN:
                    if e.button == 1 and SLIDER.inflate(0, 16).collidepoint(e.pos):
                        sliding = True
                        slide_to(e.pos[0])
                    elif e.button == 1 and POSITION_BUTTON.collidepoint(e.pos):
                        teleop.toggle_positioning()
                    elif e.button == 1 and math.hypot(e.pos[0] - cx, e.pos[1] - cy) <= R + 40:
                        dragging = True
                    elif e.button == 3:
                        teleop.relax()
                elif e.type == pygame.MOUSEBUTTONUP and e.button == 1:
                    dragging = sliding = False
                elif e.type == pygame.MOUSEMOTION and sliding:
                    slide_to(e.pos[0])
                elif e.type == pygame.MOUSEWHEEL:
                    teleop.add_far(SCROLL_STEP * e.y)
                elif e.type == pygame.CONTROLLERDEVICEADDED and pad is None:
                    pad = sdl_pad.Controller(e.device_index)
                elif e.type == pygame.CONTROLLERDEVICEREMOVED:
                    pad = None
                    teleop.set_live()
                elif e.type == pygame.CONTROLLERBUTTONDOWN:
                    if e.button == pygame.CONTROLLER_BUTTON_A:          # SDL A = cross
                        teleop.relax()
                    elif e.button == pygame.CONTROLLER_BUTTON_LEFTSHOULDER:
                        teleop.whip()
                    elif e.button == pygame.CONTROLLER_BUTTON_RIGHTSHOULDER:
                        teleop.whip(grab=True)
                    elif e.button in (pygame.CONTROLLER_BUTTON_DPAD_UP, pygame.CONTROLLER_BUTTON_DPAD_DOWN):
                        teleop.set_speed(teleop.speed + SPEED_STEP_MM_PER_S
                                         * (1 if e.button == pygame.CONTROLLER_BUTTON_DPAD_UP else -1))

            keys = pygame.key.get_pressed()
            dx, dy = keys[pygame.K_RIGHT] - keys[pygame.K_LEFT], keys[pygame.K_UP] - keys[pygame.K_DOWN]
            if dx or dy:                                        # screen direction -> arm direction
                a, step = math.atan2(dy, dx) - rot, KEY_RATE * dt
                teleop.nudge(step * math.cos(a), step * math.sin(a))
            if keys[pygame.K_a] != keys[pygame.K_d]:
                teleop.rotate(math.radians(AIM_RATE_DEG_S) * dt * (1 if keys[pygame.K_a] else -1))
            shift = -1 if keys[pygame.K_LSHIFT] or keys[pygame.K_RSHIFT] else 1
            for i, k in enumerate((pygame.K_1, pygame.K_2, pygame.K_3)):
                if keys[k]:
                    teleop.add_trim(i, shift * teleop.speed * dt)
            if keys[pygame.K_EQUALS] != keys[pygame.K_MINUS]:
                teleop.add_trim(None, teleop.speed * dt * (1 if keys[pygame.K_EQUALS] else -1))
            if keys[pygame.K_w] != keys[pygame.K_s]:
                teleop.add_far(KEY_RATE * dt * (1 if keys[pygame.K_w] else -1))
            if dragging:
                mx, my = pygame.mouse.get_pos()
                a, r = math.atan2(cy - my, mx - cx) - rot, min(1.0, math.hypot(mx - cx, my - cy) / R)
                teleop.set_vector(r * math.cos(a), r * math.sin(a))
            if pad:
                sx = pad.get_axis(pygame.CONTROLLER_AXIS_LEFTX) / 32767.0
                sy = -pad.get_axis(pygame.CONTROLLER_AXIS_LEFTY) / 32767.0
                mag = math.hypot(sx, sy)
                aim = math.atan2(sy, sx) - rot if mag > STICK_DEADZONE else None
                stick = clamp((mag - STICK_DEADZONE) / (1 - STICK_DEADZONE), 0.0, 1.0)
                teleop.set_live(aim, stick,
                                pad.get_axis(pygame.CONTROLLER_AXIS_TRIGGERRIGHT) / 32767.0,
                                pad.get_axis(pygame.CONTROLLER_AXIS_TRIGGERLEFT) / 32767.0)
                rx = pad.get_axis(pygame.CONTROLLER_AXIS_RIGHTX) / 32767.0
                if abs(rx) > STICK_DEADZONE:                    # right = clockwise, like D
                    teleop.rotate(-math.radians(AIM_RATE_DEG_S) * dt * rx)
                teleop.pad_trim(                                # SDL X, Y, B = square, triangle, circle
                    [pad.get_button(b) for b in (pygame.CONTROLLER_BUTTON_X, pygame.CONTROLLER_BUTTON_Y,
                                                 pygame.CONTROLLER_BUTTON_B)],
                    pad.get_button(pygame.CONTROLLER_BUTTON_DPAD_RIGHT)
                    - pad.get_button(pygame.CONTROLLER_BUTTON_DPAD_LEFT), dt)

            status = teleop.tick(dt)
            log.update(teleop, status, time.monotonic())
            draw()

        teleop.set_live()                                       # normal quit: ease back to straight first
        teleop.relax()
        for _ in range(int(2.5 * TICK_HZ)):
            status = teleop.tick(1.0 / TICK_HZ)
            log.update(teleop, status, time.monotonic())
            draw()
            clock.tick(TICK_HZ)
    finally:
        pygame.quit()
        print(f"SCREEN_ROTATION_DEG was {math.degrees(rot) % 360:.0f}")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dry-run", action="store_true", help="window only; no servos")
    ap.add_argument("--port", help="serial port, e.g. /dev/cu.usbmodem1101 (default: auto-detect)")
    args = ap.parse_args(argv)

    log = SessionLog(LOG_DIR / f"{time.strftime('%Y%m%d_%H%M%S')}.csv")
    try:
        with make_bus(args.dry_run, args.port) as bus:
            bus.start()                                    # all limp
            bus.run_in_background(100)
            try:
                run_window(bus, args.dry_run, log)
            except KeyboardInterrupt:
                print("stopping")
            finally:
                try:
                    bus.release_all()
                except Exception as exc:
                    print(f"release failed: {exc}")
        # leaving the with-block stops all motors (on_exit="release": they go limp)
    finally:                                               # also after a crash: that log matters most
        log.close()
        log.plot()


if __name__ == "__main__":
    main()