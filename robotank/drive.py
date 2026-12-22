"""Turns throttle + turn into smooth power for two tracks."""


def approach(current, target, step):
    return min(current + step, target) if target > current else max(current - step, target)


def mix(throttle, turn):
    """Arcade mix. Scales both tracks together so steering survives at full throttle."""
    left, right = throttle + turn, throttle - turn
    peak = max(1.0, abs(left), abs(right))
    return left / peak, right / peak


class Drive:
    def __init__(self, cfg, hw):
        self.cfg, self.hw = cfg, hw
        self.left = self.right = 0.0  # after smoothing, before the duty floor

    def _slew(self, now, target, dt):
        slowing = now * target < 0 or abs(target) < abs(now)
        if now * target < 0:
            target = 0.0  # always pass through stop before reversing
        return approach(now, target, (self.cfg.drive_brake if slowing else self.cfg.drive_accel) * dt)

    def step(self, dt, throttle, turn, limit=None):
        limit = self.cfg.speed_limit if limit is None else min(limit, self.cfg.speed_limit)
        left, right = mix(throttle, turn * self.cfg.turn_rate)
        self.left = self._slew(self.left, left * limit, dt)
        self.right = self._slew(self.right, right * limit, dt)
        self._output()

    def stop(self):
        self.left = self.right = 0.0
        self._output()

    def _duty(self, value):
        if abs(value) < 0.02:
            return 0.0
        floor = self.cfg.min_duty
        duty = floor + (1 - floor) * abs(value)
        return duty if value > 0 else -duty

    def _output(self):
        c = self.cfg
        left = self._duty(self.left * (1 + min(c.track_trim, 0)))
        right = self._duty(self.right * (1 - max(c.track_trim, 0)))
        if c.swap_tracks:
            left, right = right, left
        self.hw.motor(c.left_in1, c.left_in2, c.left_en, -left if c.invert_left else left)
        self.hw.motor(c.right_in1, c.right_in2, c.right_en, -right if c.invert_right else right)
