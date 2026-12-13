"""Xbox / PlayStation / any SDL game controller -> TDCR bend command (for TDCRJointController).

Two ways the left stick can work (press A to switch, the console says which is active):

  spring (default)  the stick IS the bend: push it and the arm bends that way, by that much;
                    let go and it straightens. Fastest to learn; good for demos and reaching.
  hold              the stick is the bend SPEED: push to bend, let go and the arm stays put.
                    Better for parking the tip somewhere precisely.

  B (hold)          straighten at full speed
  RB (hold)         precision: half speed / half range
  A                 switch spring <-> hold
  RT / LT           pull all three tendons in / let them out (analog)
  D-pad right/left/down  pull tendon A (32 deg) / B (152 deg) / C (272 deg) in;
                    hold LB with it to let that tendon out

Needs pygame-ce (pip install pygame-ce) or pygame 2.x, like xbox_stream.py. Uses SDL's
game-controller API, so the button layout is the same for Xbox and PlayStation pads.
"""

import os

os.environ.setdefault("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1")
os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")

import math
from typing import Dict

import numpy as np

AXIS_MAX = 32767.0


class GamepadTDCRInputMapper:
    def __init__(self, deadzone: float = 0.12, max_clark: float = 0.055, spring: bool = True):
        import pygame
        from pygame._sdl2 import controller as sdl_controller

        self._pg, self._sdl = pygame, sdl_controller
        pygame.init()
        sdl_controller.init()
        if sdl_controller.get_count() == 0:
            raise RuntimeError("no game controller found - plug it in (USB or Bluetooth) first")
        self.pad = sdl_controller.Controller(0)
        print(f"Gamepad: {self.pad.name}")
        print("  RT/LT: pull all tendons in/out   D-pad right/left/down: pull A/B/C (LB+: out)")
        self.deadzone, self.max_clark, self.spring = deadzone, max_clark, spring
        self._a_was_down = False
        self.controller = None            # TDCRJointController, set by attach_controller()
        self.current_segment = 0

    def attach_controller(self, controller):
        """Spring mode needs the controller's current goal to steer it to the stick target."""
        self.controller = controller
        kin = getattr(controller, "kinematics", None)
        if kin is not None and hasattr(kin, "max_clark_coords_magnitudes"):
            self.max_clark = float(kin.max_clark_coords_magnitudes[0])

    def _stick(self):
        x = self.pad.get_axis(self._pg.CONTROLLER_AXIS_LEFTX) / AXIS_MAX
        y = -self.pad.get_axis(self._pg.CONTROLLER_AXIS_LEFTY) / AXIS_MAX   # up = +
        r = math.hypot(x, y)
        if r < self.deadzone:
            return 0.0, 0.0
        scale = min(1.0, (r - self.deadzone) / (1 - self.deadzone)) / r      # radial deadzone
        return x * scale, y * scale

    def _button(self, b):
        return bool(self.pad.get_button(b))

    def get_command(self) -> Dict[str, float]:
        self._pg.event.pump()
        pg = self._pg
        a = self._button(pg.CONTROLLER_BUTTON_A)
        if a and not self._a_was_down:
            self.spring = not self.spring
            print(f"Gamepad mode: {'spring (stick = bend)' if self.spring else 'hold (stick = bend speed)'}")
        self._a_was_down = a

        cmd = {"x": 0.0, "y": 0.0, "segment": self.current_segment, "reset_home": False}
        trig = lambda a: max(0.0, self.pad.get_axis(a) / AXIS_MAX)
        both = trig(pg.CONTROLLER_AXIS_TRIGGERRIGHT) - trig(pg.CONTROLLER_AXIS_TRIGGERLEFT)
        sign = -1.0 if self._button(pg.CONTROLLER_BUTTON_LEFTSHOULDER) else 1.0
        cmd["tendon_pull"] = [
            float(np.clip(sign * self._button(b) + both, -1.0, 1.0))
            for b in (pg.CONTROLLER_BUTTON_DPAD_RIGHT, pg.CONTROLLER_BUTTON_DPAD_LEFT,
                      pg.CONTROLLER_BUTTON_DPAD_DOWN)
        ]
        if self._button(pg.CONTROLLER_BUTTON_B):
            cmd["reset_home"] = True
            return cmd
        sx, sy = self._stick()
        fine = 0.5 if self._button(pg.CONTROLLER_BUTTON_RIGHTSHOULDER) else 1.0

        c = self.controller
        if not self.spring or c is None:
            cmd["x"], cmd["y"] = sx * fine, sy * fine
            return cmd

        # spring: steer the controller's goal toward stick * max_clark at up to full speed
        goal = c.kinematics.goal_clark_coords[2 * self.current_segment: 2 * self.current_segment + 2]
        target = np.array([sx, sy]) * self.max_clark * fine
        step = c.clark_speed_scale * c.dt                     # clark change per frame at x = 1
        need = (target - goal) / step
        o = getattr(c, "command_frame_offset_rad", 0.0) or 0.0
        if o:                                                  # undo the controller's rotation
            co, si = math.cos(-o), math.sin(-o)
            need = np.array([need[0] * co - need[1] * si, need[0] * si + need[1] * co])
        if getattr(c, "command_mirror_x", False):
            need[0] = -need[0]
        need = np.clip(need, -1.0, 1.0)
        cmd["x"], cmd["y"] = float(need[0]), float(need[1])
        return cmd

    def stop(self):
        try:
            self._sdl.quit()
        except Exception:
            pass
