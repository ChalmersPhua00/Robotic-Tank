"""Every control in the settings panel must have a real effect."""
import unittest

from robotank.config import EDITABLE, Config
from robotank.controller import Controller, picture_angles
from robotank.gimbal import US_PER_DEG
from robotank.hal import FakeHardware

DT = 0.02


class SettingsTests(unittest.TestCase):
    tested = set()

    def run_robot(self, throttle=0.0, turn=0.0, pan=0.0, tilt=0.0, ticks=150, mode=None, face=None, **settings):
        """Apply settings the way the page does, run, and return motor power and servo pulses."""
        self.tested.update(settings)
        cfg, hw = Config(), FakeHardware()
        c = Controller(cfg, hw, persist=False)
        c.configure(settings)
        c.arm(True)
        if mode:
            c.set_mode(mode)
        for i in range(ticks):
            c.set_input(throttle, turn, pan, tilt, now=i * DT)
            if face:
                c.on_faces([face], i * DT, now=i * DT)
            c.tick(DT, i * DT)
        return (hw.motors[cfg.left_en], hw.motors[cfg.right_en], hw.servos[cfg.pan_pin], hw.servos[cfg.tilt_pin])

    def test_motor_switches(self):
        left, right, *_ = self.run_robot(1, 0.5)
        self.assertGreater(left, right)
        self.assertEqual(self.run_robot(1, 0.5, swap_tracks=True)[:2], (right, left))
        self.assertEqual(self.run_robot(1, 0.5, invert_left=True)[:2], (-left, right))
        self.assertEqual(self.run_robot(1, 0.5, invert_right=True)[:2], (left, -right))

    def test_motor_sliders(self):
        self.assertAlmostEqual(self.run_robot(1, speed_limit=1.0)[0], 1.0)
        self.assertAlmostEqual(self.run_robot(1, speed_limit=0.2, min_duty=0.0)[0], 0.2)
        self.assertAlmostEqual(self.run_robot(1, speed_limit=0.2, min_duty=0.5)[0], 0.6)
        self.assertGreater(self.run_robot(0, 1, turn_rate=1.0)[0], self.run_robot(0, 1, turn_rate=0.3)[0])
        left, right, *_ = self.run_robot(1, track_trim=0.2)
        self.assertGreater(left, right)
        left, right, *_ = self.run_robot(1, track_trim=-0.2)
        self.assertLess(left, right)

    def test_camera_direction_range_and_centre(self):
        def deg(us):
            return round((us - 1500) / US_PER_DEG, 3)
        self.assertEqual([deg(v) for v in self.run_robot(pan=1, tilt=1)[2:]], [40, 40])
        self.assertEqual([deg(v) for v in self.run_robot(pan=1, tilt=1, invert_pan=True)[2:]], [-40, 40])
        self.assertEqual([deg(v) for v in self.run_robot(pan=1, tilt=1, invert_tilt=True)[2:]], [40, -40])
        self.assertEqual([deg(v) for v in self.run_robot(pan=1, tilt=1, pan_limit=20)[2:]], [20, 40])
        self.assertEqual([deg(v) for v in self.run_robot(pan=1, tilt=1, tilt_limit=10)[2:]], [40, 10])
        self.assertAlmostEqual(self.run_robot(pan_center_us=1600)[2], 1600)
        self.assertAlmostEqual(self.run_robot(tilt_center_us=1400)[3], 1400)

    def test_camera_speed_and_acceleration(self):
        slow, fast = (self.run_robot(pan=1, ticks=25, camera_speed=v)[2] for v in (20, 90))
        self.assertGreater(fast, slow)
        soft, sharp = (self.run_robot(pan=1, ticks=10, camera_accel=v)[2] for v in (60, 500))
        self.assertGreater(sharp, soft)

    def test_follow_sliders(self):
        far = (0.46, 0.46, 0.08, 0.08)
        run = lambda **k: self.run_robot(mode="follow", face=far, **k)[0]
        self.assertGreater(run(follow_speed=0.5), run(follow_speed=0.1))
        self.assertGreater(run(follow_size=0.3), 0)     # should be closer: drive up
        self.assertEqual(run(follow_size=0.08), 0)      # already at that distance

    def test_lens_angle(self):
        self.tested.add("hfov")
        self.assertGreater(picture_angles(1, 0.5, Config(hfov=90))[0], picture_angles(1, 0.5, Config(hfov=54))[0])

    @classmethod
    def tearDownClass(cls):
        # The picture rotation needs the real camera, so it is checked there.
        missing = set(EDITABLE) - cls.tested - {"rotate_180"}
        assert not missing, f"settings without a test: {missing}"


if __name__ == "__main__":
    unittest.main()
