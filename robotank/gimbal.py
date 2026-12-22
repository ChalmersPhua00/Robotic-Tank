"""Pan/tilt motion with limited speed and acceleration, to protect the printed mount."""
import math
from collections import deque

US_PER_DEG = 1000 / 90          # typical hobby servo: 1000 us of travel = 90 degrees
PULSE_MIN, PULSE_MAX = 500, 2500


def clamp(v, lo, hi):
    return min(max(v, lo), hi)


class Axis:
    def __init__(self, cfg, hw, name, start_us=None):
        self.cfg, self.hw, self.name = cfg, hw, name
        self.pulse = float(start_us or self._get("center_us"))
        self.pos = clamp(self._to_deg(self.pulse), -self.limit, self.limit)
        self.vel = 0.0
        self.target = None   # position goal in degrees
        self.jog = 0.0       # -1..1 manual speed; overrides target

    def _get(self, suffix):
        return getattr(self.cfg, f"{self.name}_{suffix}")

    @property
    def limit(self):
        return self._get("limit")

    @property
    def sign(self):
        return -1 if getattr(self.cfg, f"invert_{self.name}") else 1

    def _to_deg(self, pulse):
        return self.sign * (pulse - self._get("center_us")) / US_PER_DEG

    def step(self, dt):
        vmax, acc = self.cfg.camera_speed, self.cfg.camera_accel
        goal = self.target
        if self.jog:
            self.target = None
            goal, vmax = math.copysign(self.limit, self.jog), vmax * min(abs(self.jog), 1.0)
        want = 0.0
        if goal is not None:
            err = clamp(goal, -self.limit, self.limit) - self.pos
            # Fastest speed from which we can still brake to a halt at the goal.
            half = acc * dt / 2
            brake = -half + math.sqrt(half * half + 2 * acc * abs(err))
            want = math.copysign(min(vmax, brake, abs(err) / dt), err)
        self.vel += clamp(want - self.vel, -acc * dt, acc * dt)
        self.pos = clamp(self.pos + self.vel * dt, -self.limit, self.limit)
        if abs(self.pos) >= self.limit and self.vel * self.pos > 0:
            self.vel = 0.0

        # Settings changes (centre, invert) must not make the servo jump either.
        pulse = clamp(self._get("center_us") + self.sign * self.pos * US_PER_DEG, PULSE_MIN, PULSE_MAX)
        most = self.cfg.camera_speed * US_PER_DEG * dt * 1.05
        self.pulse += clamp(pulse - self.pulse, -most, most)
        self.hw.servo(self._get("pin"), self.pulse)

    def halt(self):
        """Hold here."""
        self.target, self.jog, self.vel = None, 0.0, 0.0


class Gimbal:
    def __init__(self, cfg, hw, saved=None):
        saved = saved or {}
        self.pan = Axis(cfg, hw, "pan", saved.get("pan_us"))
        self.tilt = Axis(cfg, hw, "tilt", saved.get("tilt_us"))
        self.history = deque(maxlen=100)  # (time, pan, tilt), two seconds

    def step(self, dt, now):
        self.pan.step(dt)
        self.tilt.step(dt)
        self.history.append((now, self.pan.pos, self.tilt.pos))

    def aim(self, pan, tilt):
        self.pan.jog = self.tilt.jog = 0.0
        self.pan.target, self.tilt.target = pan, tilt

    def jog(self, pan, tilt):
        self.pan.jog, self.tilt.jog = pan, tilt

    def release(self):
        """Drop the current goal and ease to a stop."""
        self.pan.target = self.tilt.target = None
        self.pan.jog = self.tilt.jog = 0.0

    def halt(self):
        self.pan.halt()
        self.tilt.halt()

    def angles_at(self, when):
        """Where the camera pointed when a picture was taken."""
        for t, pan, tilt in reversed(self.history):
            if t <= when:
                return pan, tilt
        return (self.history[0][1:] if self.history else (self.pan.pos, self.tilt.pos))

    def state(self):
        return {"pan_us": round(self.pan.pulse), "tilt_us": round(self.tilt.pulse)}
