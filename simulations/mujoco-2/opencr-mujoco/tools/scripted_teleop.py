"""Run teleop.py headless with a scripted 'key hold' instead of a keyboard (test only)."""
import sys, time
sys.path.insert(0, ".")   # run from the opencr-mujoco folder: python tools/scripted_teleop.py --config ... --headless
from opencr_mujoco.controllers import tdcr_keyboard_input_mapper as km
t0 = [None]
def scripted(self):
    if t0[0] is None: t0[0] = time.monotonic()
    t = time.monotonic() - t0[0]
    x = 1.0 if 0.5 < t < 2.5 else (-1.0 if 3.5 < t < 4.5 else 0.0)   # bend, hold, unbend partway
    return {"x": x, "y": 0.0, "segment": 0, "reset_home": False}
km.TDCRKeyboardInputMapper.get_command = scripted
import teleop
sys.argv = ["teleop.py"] + sys.argv[1:]
sys.exit(teleop.main())
