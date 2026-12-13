"""Mirror openCR-MuJoCo teleop onto the ME555 SpiRob arm (3 x ST3215 on one bus) and log it.

Drop-in for opencr_mujoco.dynamixel_bridge.DynamixelBridge: teleop.py calls the same
connect() / send_sim_tendons() / disconnect(), and DynamixelBridge's safety clipping is reused
unchanged. Only the servo layer is swapped:

    MuJoCo tendon targets (m) --DynamixelBridge--> length change (mm) --ST3215TendonRW--> LengthBus

ST3215TendonRW has the five methods DynamixelBridge uses from MultiTendonSyncRW, built on the
length-control bus already in st3215_tendon_control/ (spirob_teleop.with_length_control around
multi_torque.TorqueBus): speed mode with multi-turn step counting, P control on cable length,
a winding-in jam guard on motor current, and a watchdog that goes limp if commands stop.

Sign convention (same as the simulation): + mm = tendon LONGER (paid out), - mm = pulled in.
"""

import csv
import math
import sys
import threading
import time
from dataclasses import replace
from pathlib import Path
from typing import Any, Dict, Optional

import numpy as np

from opencr_mujoco.dynamixel_bridge.dynamixel_bridge import DynamixelBridge

DEFAULTS = {
    "st3215_dir": None,          # folder holding multi_torque.py, spirob_teleop.py, scservo_sdk/
    "device_name": None,         # None = auto-detect the USB serial adapter
    "servo_ids": [1, 2, 3],      # tendon A (32 deg), B (152 deg), C (272 deg)
    "max_speed_mm_per_sec": 40.0,    # cable speed cap; ST3215 tops out near 85 mm/s on the 18.25 mm spool
    "position_gain": 10.0,       # (steps/s) per step of length error; lower if a servo buzzes
    "torque_limit": 400,         # 0..1000 = 0..100 % of stall torque (servo-side hard cap)
    "wind_stop_ma": 250.0,       # stop winding IN while motor current is above this (jam guard)
    "payout_scale": 0.45,        # pay-out commands are multiplied by this (see below)
    "tendon_scale_factor": 1.0,  # real mm per simulated mm
    "max_tendon_displacement_mm": 60.0,
    "max_segment_sum_error_mm": 1e9,  # the arm's pulls do not sum to zero; don't "correct" them
    "command_timeout_s": 0.5,
    "dry_run": False,            # no hardware: servos are simulated as rate-limited followers
    "log_path": None,            # CSV file; None = no log
}
# payout_scale: the Clark-coordinate controller commands zero-sum length changes (pull A by x,
# pay B and C out by x/2). On the spiral arm the far cables only need ~0.4x (V20 notes), so
# paying out the full x/2 leaves slack that must be wound back in before the arm can reverse:
# a dead zone that makes motion feel laggy. 0.4-0.5 keeps them just taut; 1.0 = as simulated.


class ST3215TendonRW:
    """MultiTendonSyncRW-compatible wrapper around the ST3215 length-control bus."""

    def __init__(self, cfg: Dict[str, Any]):
        self.cfg = cfg
        self.ids = list(cfg["servo_ids"])
        self.payout_scale = float(cfg["payout_scale"])
        self._lock = threading.Lock()
        self._goal_mm = np.zeros(len(self.ids))       # length change actually sent (after scaling)
        if cfg["dry_run"]:
            self.bus = _DryRunBus(self.ids)
        else:
            self.bus = self._make_bus(cfg)
        self.bus.open()
        self.bus.start()
        self.bus.run_in_background(100.0)
        self.mm_per_step = self.bus.mm_per_step()

    @staticmethod
    def _make_bus(cfg):
        folder = cfg["st3215_dir"]
        if not folder or not (Path(folder) / "multi_torque.py").exists():
            raise FileNotFoundError(
                "st3215_dir must point at your st3215_tendon_control folder "
                f"(the one with multi_torque.py); got {folder!r}")
        sys.path.insert(0, str(Path(folder).resolve()))
        from multi_torque import MOTORS, TorqueBus            # noqa: E402  (your code)
        from spirob_teleop import with_length_control          # noqa: E402

        by_id = {m.id: m for m in MOTORS}
        missing = [i for i in cfg["servo_ids"] if i not in by_id]
        if missing:
            raise SystemExit(f"servo IDs {missing} are not in multi_torque.MOTORS")
        motors = [replace(by_id[i], torque_limit=cfg["torque_limit"]) for i in cfg["servo_ids"]]

        class Bus(with_length_control(TorqueBus)):
            def mm_per_step(self):
                return np.array([self._mm_per_step[i] for i in cfg["servo_ids"]])

            def set_max_speed_steps(self, steps_per_s):
                self._max_speed = float(steps_per_s)

        return Bus(cfg["device_name"], motors,
                   command_timeout=cfg["command_timeout_s"], watchdog_action="release",
                   on_exit="release", gain=cfg["position_gain"],
                   wind_stop_ma=cfg["wind_stop_ma"])

    # ---- the five methods DynamixelBridge calls -------------------------------------
    def set_zero_offsets_to_current_position(self, servo_ids=None):
        """Zero = where the cables are when the bus started (LengthBus counts from there)."""
        return True

    def set_tendons_speeds_mm_per_sec(self, speeds):
        steps = float(np.min(np.asarray(speeds) / self.mm_per_step))
        self.bus.set_max_speed_steps(steps)
        return True

    def get_tendons_mm(self):
        st = self.bus.status()
        return np.array([-(st[i].get("pull_mm") or 0.0) for i in self.ids])

    def async_set_tendons_mm_together(self, goal_mm):
        goal = np.asarray(goal_mm, dtype=float).copy()
        goal[goal > 0] *= self.payout_scale                   # pay-out side only
        self.bus.raise_if_error()                             # loop died -> stop the bridge
        with self._lock:
            self._goal_mm = goal
        for sid, g in zip(self.ids, goal):
            self.bus.set_pull_mm(sid, -g)                     # LengthBus: + = pulled in
        return True

    def async_set_tendons_mm(self, goal_mm):
        return self.async_set_tendons_mm_together(goal_mm)

    def async_set_tendons_home(self):
        return self.async_set_tendons_mm_together(np.zeros(len(self.ids)))

    # ---- extras ---------------------------------------------------------------------
    def sent_goal_mm(self):
        with self._lock:
            return self._goal_mm.copy()

    def status(self):
        return self.bus.status()

    def close(self):
        self.bus.close()


class ST3215Bridge(DynamixelBridge):
    """DynamixelBridge with the servo layer swapped for ST3215 and a CSV logger added."""

    def __init__(self, config: Optional[Dict[str, Any]] = None):
        merged = {**DEFAULTS, **(config or {})}
        super().__init__(merged)
        self._log_file = self._log = None
        self._t0 = None
        self._last_flush = 0.0

    def connect(self) -> bool:
        try:
            self.servos_controller = ST3215TendonRW(self.config)
            self.servos_controller.set_tendons_speeds_mm_per_sec(
                np.full(len(self.config["servo_ids"]), self.config["max_speed_mm_per_sec"]))
            self.initial_real_tendons = self.servos_controller.get_tendons_mm()
            self.enabled = True
            mode = "DRY RUN (no servos)" if self.config["dry_run"] else self.config["device_name"] or "auto-detected port"
            print(f"ST3215 bridge connected: {mode}, servos {self.config['servo_ids']}, "
                  f"cap {self.config['max_speed_mm_per_sec']} mm/s, payout x{self.config['payout_scale']}")
            if self.config["log_path"]:
                self._open_log(self.config["log_path"])
            return True
        except Exception as exc:                  # print and let teleop.py exit cleanly
            print(f"Failed to connect ST3215 bridge: {exc}")
            return False

    # ---- logging --------------------------------------------------------------------
    def _open_log(self, path):
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        self._log_file = open(path, "w", newline="")
        self._log = csv.writer(self._log_file)
        head = ["t_s", "sim_t_s"]
        for name in ("A", "B", "C"):
            head += [f"cmd_mm_{name}", f"sent_mm_{name}", f"meas_mm_{name}", f"sim_len_mm_{name}",
                     f"sim_tension_N_{name}", f"servo_force_N_{name}", f"current_mA_{name}",
                     f"load_pct_{name}", f"temp_C_{name}", f"state_{name}"]
        head += ["voltage_V", "tip_x_mm", "tip_y_mm", "tip_z_mm", "clipped"]
        self._log.writerow(head)
        self._t0 = time.monotonic()
        print(f"Logging to {path}")

    def log_frame(self, model, data, act_ids):
        """One CSV row: what was commanded, what the servos did, what the sim predicts."""
        if self._log is None or not self.enabled:
            return
        if not hasattr(self, "_tip_id"):
            import mujoco
            tid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "EE_pos")
            self._tip_id = tid if tid >= 0 else model.nbody - 1
        tip_body_id = self._tip_id
        rw = self.servos_controller
        st = rw.status()
        cmd = (data.ctrl[act_ids] - self.pretension_lengths) * 1000.0 * self.config["tendon_scale_factor"] \
            if getattr(self, "pretension_lengths", None) is not None else np.zeros(len(act_ids))
        sim_len = (data.actuator_length[act_ids] - self.pretension_lengths) * 1000.0 \
            if getattr(self, "pretension_lengths", None) is not None else np.zeros(len(act_ids))
        sim_tension = -data.actuator_force[act_ids]          # cables pull: force <= 0 in MuJoCo
        sent = rw.sent_goal_mm()
        row = [f"{time.monotonic() - self._t0:.4f}", f"{data.time:.4f}"]
        volts = ""
        for k, sid in enumerate(rw.ids):
            s = st.get(sid, {})
            meas = -(s.get("pull_mm") or 0.0)
            row += [f"{cmd[k]:.2f}", f"{sent[k]:.2f}", f"{meas:.2f}", f"{sim_len[k]:.2f}",
                    f"{sim_tension[k]:.3f}", _fmt(s.get("force_n")), _fmt(s.get("current_ma")),
                    _fmt(s.get("load_pct")), _fmt(s.get("temperature_c")), s.get("state", "")]
            volts = s.get("voltage") or volts
        tip = data.xpos[tip_body_id] * 1000.0
        row += [_fmt(volts), f"{tip[0]:.1f}", f"{tip[1]:.1f}", f"{tip[2]:.1f}",
                int(bool(getattr(self, "_clip_msg_counter", 0)))]
        self._log.writerow(row)
        now = time.monotonic()
        if now - self._last_flush > 1.0:
            self._log_file.flush()
            self._last_flush = now

    def disconnect(self):
        rw = self.servos_controller
        if rw is not None and self.enabled:
            print("Returning cables to their start lengths...")
            self.reset_to_home()
            time.sleep(1.5)
            rw.close()                                  # on_exit="release": motors go limp
        self.enabled = False
        self.servos_controller = None
        if self._log_file:
            self._log_file.close()
            self._log_file = self._log = None


def _fmt(v):
    return "" if v is None else (f"{v:.3f}" if isinstance(v, float) else str(v))


class _DryRunBus:
    """Stands in for the servo bus: each 'servo' slews toward its goal at the speed cap."""

    def __init__(self, ids, spool_radius_m=0.01825):
        self.ids = list(ids)
        self._mm = 2 * math.pi * spool_radius_m * 1000 / 4096
        self.goal = {i: 0.0 for i in ids}
        self.pull = {i: 0.0 for i in ids}
        self.max_steps = 1200.0
        self._last = time.monotonic()

    def open(self):
        return self

    def start(self):
        pass

    def run_in_background(self, rate_hz):
        pass

    def mm_per_step(self):
        return np.full(len(self.ids), self._mm)

    def set_max_speed_steps(self, steps):
        self.max_steps = steps

    def set_pull_mm(self, sid, mm):
        self._advance()
        self.goal[sid] = mm

    def _advance(self):
        now = time.monotonic()
        step = self.max_steps * self._mm * (now - self._last)
        self._last = now
        for i in self.ids:
            e = self.goal[i] - self.pull[i]
            self.pull[i] += max(-step, min(step, e))

    def status(self):
        self._advance()
        return {i: {"pull_mm": self.pull[i], "state": "dry-run", "force_n": None, "current_ma": None,
                    "load_pct": None, "temperature_c": None, "voltage": None} for i in self.ids}

    def raise_if_error(self):
        pass

    def close(self):
        pass
