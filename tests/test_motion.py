"""Motion and safety checks. No hardware needed: .venv/bin/python -m unittest"""
import math
import unittest

from robotank.config import Config, clean_patch
from robotank.controller import Controller, picture_angles
from robotank.drive import Drive, mix
from robotank.gimbal import US_PER_DEG, Gimbal
from robotank.hal import FakeHardware

DT = 0.02


def make(**kw):
    cfg = Config(**kw)
    hw = FakeHardware()
    return cfg, hw, Controller(cfg, hw, persist=False)


class DriveTests(unittest.TestCase):
    def test_forward_and_turn_together(self):
        left, right = mix(1.0, 0.5)
        self.assertEqual(left, 1.0)
        self.assertAlmostEqual(right, 1 / 3)

    def test_ramps_and_never_flips_direction_at_power(self):
        cfg, hw = Config(speed_limit=1.0), FakeHardware()
        d, seen = Drive(cfg, hw), []
        for i in range(200):
            d.step(DT, 1.0 if i < 100 else -1.0, 0)
            seen.append(d.left)
        self.assertLess(seen[0], 0.05)
        self.assertAlmostEqual(seen[99], 1.0)
        self.assertAlmostEqual(seen[-1], -1.0)
        self.assertLessEqual(max(abs(a - b) for a, b in zip(seen, seen[1:])), cfg.drive_brake * DT + 1e-9)
        self.assertIn(0.0, [round(v, 9) for v in seen[100:]])

    def test_speed_limit_and_reversed_track(self):
        cfg, hw = Config(speed_limit=0.5, min_duty=0.0, invert_left=True), FakeHardware()
        d = Drive(cfg, hw)
        for _ in range(100):
            d.step(DT, 1.0, 0)
        self.assertAlmostEqual(hw.motors[cfg.left_en], -0.5)
        self.assertAlmostEqual(hw.motors[cfg.right_en], 0.5)


class GimbalTests(unittest.TestCase):
    def run_axis(self, g, cfg, hw, steps):
        out = []
        for i in range(steps):
            g.step(DT, i * DT)
            out.append(hw.servos[cfg.pan_pin])
        return out

    def test_move_obeys_speed_and_acceleration_and_lands(self):
        cfg, hw = Config(), FakeHardware()
        g = Gimbal(cfg, hw)
        g.aim(30, 0)
        p = [(u - 1500) / US_PER_DEG for u in self.run_axis(g, cfg, hw, 150)]
        v = [(b - a) / DT for a, b in zip([0] + p, p)]
        a = [(y - x) / DT for x, y in zip([0] + v, v)]
        self.assertLessEqual(max(map(abs, v)), cfg.camera_speed + 1e-6)
        self.assertLessEqual(max(map(abs, a)), cfg.camera_accel * 1.01)
        self.assertLessEqual(max(p), 30.01)
        self.assertAlmostEqual(p[-1], 30, places=2)

    def test_limits_hold(self):
        cfg, hw = Config(), FakeHardware()
        g = Gimbal(cfg, hw)
        g.jog(1, 1)
        self.assertLessEqual(max(self.run_axis(g, cfg, hw, 300)), 1500 + 40 * US_PER_DEG + 1e-6)

    def test_starts_from_saved_position(self):
        cfg, hw = Config(), FakeHardware()
        first = self.run_axis(Gimbal(cfg, hw, {"pan_us": 1700, "tilt_us": 1500}), cfg, hw, 1)[0]
        self.assertAlmostEqual(first, 1700)

    def test_reversing_a_servo_does_not_jump(self):
        cfg, hw = Config(), FakeHardware()
        g = Gimbal(cfg, hw)
        g.aim(30, 0)
        p = self.run_axis(g, cfg, hw, 150)
        cfg.invert_pan = True
        p += self.run_axis(g, cfg, hw, 150)
        self.assertLessEqual(max(abs(a - b) for a, b in zip(p, p[1:])), cfg.camera_speed * US_PER_DEG * DT * 1.06)


class SafetyTests(unittest.TestCase):
    def test_nothing_moves_until_armed(self):
        _, hw, c = make()
        c.set_input(1, 0, 1, 0, now=0)
        c.tick(DT, 0)
        self.assertEqual(hw.servos, {})
        self.assertFalse(any(hw.motors.values()))

    def test_lost_connection_stops(self):
        cfg, hw, c = make()
        c.arm(True)
        for i in range(50):
            c.set_input(1, 0, 0, 0, now=i * DT)
            c.tick(DT, i * DT)
        self.assertGreater(hw.motors[cfg.left_en], 0)
        for i in range(50, 100):
            c.tick(DT, i * DT)
        self.assertEqual(hw.motors[cfg.left_en], 0)

    def test_stop_is_immediate(self):
        cfg, hw, c = make()
        c.arm(True)
        for i in range(50):
            c.set_input(1, 0, 0, 0, now=i * DT)
            c.tick(DT, i * DT)
        c.arm(False)
        self.assertEqual(hw.motors[cfg.left_en], 0)

    def test_settings_are_checked(self):
        self.assertEqual(clean_patch({"left_en": 5, "speed_limit": 9, "invert_pan": 1, "access_key": "x",
                                      "hfov": float("nan")}), {"speed_limit": 1.0})


class TrackingTests(unittest.TestCase):
    def simulate(self, face_at, seconds, delay=0.12, mode="track", connected=True):
        """World with a face at face_at(t) degrees; pictures reach the tracker `delay` late."""
        cfg, hw, c = make()
        c.arm(True)
        c.set_mode(mode)
        half, pans, errors, queue = math.tan(math.radians(cfg.hfov / 2)), [], [], []
        servo = [0.0] * 4                       # the real servo trails by three ticks
        for i in range(int(seconds / DT)):
            now = i * DT
            if connected:
                c.set_input(0, 0, 0, 0, now=now)
            c.tick(DT, now)
            servo = servo[1:] + [c.gimbal.pan.pos]
            pans.append(servo[0])
            errors.append(face_at(now) - servo[0])
            if i % 3 == 0 and abs(errors[-1]) < cfg.hfov / 2:
                x = (math.tan(math.radians(errors[-1])) / half + 1) / 2
                queue.append((now + delay, now, x))
            while queue and queue[0][0] <= now:
                _, taken, x = queue.pop(0)
                c.on_faces([(x - 0.05, 0.4, 0.1, 0.2)], taken, now=now)
        return pans, errors, c

    def test_centres_without_overshoot(self):
        pans, errors, _ = self.simulate(lambda t: 20.0, 4)
        self.assertLess(abs(errors[-1]), 3.0)
        self.assertLess(max(pans), 22.0)
        self.assertLess(max(pans[-50:]) - min(pans[-50:]), 0.2)   # no hunting

    def test_keeps_up_with_someone_walking(self):
        _, errors, _ = self.simulate(lambda t: 25 * math.sin(t * 0.8), 10)
        self.assertLess(max(map(abs, errors[100:])), 12)

    def test_stays_on_the_same_person(self):
        _, _, c = make()
        c.set_mode("track")
        c.on_faces([(0.2, 0.4, 0.1, 0.1)], 0, now=0)
        c.on_faces([(0.7, 0.3, 0.3, 0.3), (0.21, 0.4, 0.1, 0.1)], 0.1, now=0.1)
        self.assertAlmostEqual(c.face[0], 0.21)

    def test_picture_centre_is_zero_and_signs(self):
        cfg = Config()
        self.assertEqual(picture_angles(0.5, 0.5, cfg), (0, 0))
        right, up = picture_angles(1, 0, cfg)
        self.assertAlmostEqual(right, 27)
        self.assertGreater(up, 0)

    def test_zoom_limits_and_angles(self):
        _, _, c = make()
        for _ in range(20):
            c.zoom_by(1)
        self.assertEqual(c.zoom, 4.0)
        near, far = picture_angles(1, 0.5, c.cfg, 4.0)[0], picture_angles(1, 0.5, c.cfg)[0]
        self.assertAlmostEqual(math.tan(math.radians(far)) / math.tan(math.radians(near)), 4)
        for _ in range(20):
            c.zoom_by(-1)
        self.assertEqual(c.zoom, 1.0)

    def follow(self, face, cfg_now=1.0):
        cfg, hw, c = make()
        c.arm(True)
        c.set_mode("follow")
        for i in range(50):
            now = i * DT
            c.set_input(0, 0, 0, 0, now=now)
            c.on_faces([face], now, now=now)
            c.tick(DT, now)
        return cfg, hw, c

    def test_follow_approaches_then_stops_when_face_is_lost(self):
        cfg, hw, c = self.follow((0.47, 0.47, 0.06, 0.06))
        self.assertGreater(c.drive.left, 0.1)
        self.assertLessEqual(c.drive.left, cfg.follow_speed)
        for i in range(50, 110):
            c.set_input(0, 0, 0, 0, now=i * DT)
            c.tick(DT, i * DT)
        self.assertEqual(c.drive.left, 0)

    def test_manual_input_takes_over_from_follow(self):
        _, _, c = self.follow((0.47, 0.47, 0.06, 0.06))
        c.set_input(-1, 0, 0, 0, now=1.0)
        self.assertEqual(c.mode, "manual")


if __name__ == "__main__":
    unittest.main()
