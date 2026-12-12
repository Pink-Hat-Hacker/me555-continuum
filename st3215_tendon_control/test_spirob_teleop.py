"""python -m unittest test_spirob_teleop  (no hardware, no window)"""
import math
import unittest

import spirob_teleop as st


class SpeedBus(st.MockBus):
    def set_max_speed_mm(self, mm_s):
        self.max_speed = mm_s


class TestSpeed(unittest.TestCase):
    def test_default_speed_reaches_bus_and_slew(self):
        t = st.Teleop(SpeedBus())
        self.assertEqual(t.speed, st.SPEED_MM_PER_S)
        self.assertEqual(t.bus.max_speed, st.SPEED_MM_PER_S)
        self.assertEqual(t.slew, st.SPEED_MM_PER_S)

    def test_set_speed_clamps(self):
        t = st.Teleop(SpeedBus())
        t.set_speed(1000)
        self.assertEqual((t.speed, t.bus.max_speed), (st.SPEED_MAX_MM_PER_S,) * 2)
        t.set_speed(0)
        self.assertEqual(t.slew, st.SPEED_MIN_MM_PER_S)

    def test_cable_moves_at_speed(self):
        t = st.Teleop(SpeedBus())
        t.set_speed(40)
        t.set_vector(math.cos(math.radians(32)), math.sin(math.radians(32)))   # full NEAR on A
        t.tick(0.1)
        self.assertAlmostEqual(t.sent[0], 4.0)                  # 40 mm/s * 0.1 s
        for _ in range(100):
            t.tick(0.1)
        self.assertAlmostEqual(t.sent[0], st.PULL_MAX_MM)

    def test_speed_change_during_stage_keeps_macro_slew(self):
        t = st.Teleop(SpeedBus())
        t.next_stage()
        t.set_speed(20)
        self.assertEqual(t.slew, st.MACRO_SLEW_MM_PER_S)
        t.relax()
        self.assertEqual(t.slew, 20)

    def test_length_bus_speed_in_steps(self):
        class Base:
            def __init__(self, *a, **k):
                cfg = type("C", (), {"spool_radius_m": 0.01825})
                self.motors = {1: type("M", (), {"cfg": cfg})}
        bus = st.with_length_control(Base)()
        bus.set_max_speed_mm(60)
        mm_per_step = 2 * math.pi * 18.25 / 4096
        self.assertAlmostEqual(bus._max_speed, 60 / mm_per_step)


if __name__ == "__main__":
    unittest.main()
