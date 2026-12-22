"""The 50 Hz loop that owns every output. Web and vision threads only leave requests here."""
import copy
import logging
import math
import threading
import time

from . import config
from .drive import Drive
from .gimbal import Gimbal, clamp

log = logging.getLogger(__name__)
RATE = 50
INPUT_TIMEOUT = 0.4    # no word from the browser for this long: stop
FACE_TIMEOUT = 0.5     # follow mode stops driving when the face is gone this long
FACE_KEEP = 1.5        # prefer the same face for this long after losing it
SERVO_LAG = 0.06       # the servos trail the commanded angle by about this much
ZOOM_MAX = 4.0
MODES = ("manual", "track", "follow")


def picture_angles(x, y, cfg, zoom=1.0):
    """Angle of a picture point (0..1) from the centre of view; + is right / up."""
    half = math.tan(math.radians(cfg.hfov / 2)) / zoom
    aspect = cfg.height / cfg.width
    return (math.degrees(math.atan((2 * x - 1) * half)),
            math.degrees(math.atan((1 - 2 * y) * half * aspect)))


class Controller:
    def __init__(self, cfg, hw, saved=None, persist=True):
        self.cfg, self.hw, self.persist = cfg, hw, persist
        self.drive = Drive(cfg, hw)
        self.gimbal = Gimbal(cfg, hw, saved)
        self.lock = threading.RLock()
        self.armed = False
        self.zoom = 1.0
        self.mode = "manual"
        self.throttle = self.turn = 0.0
        self.input_time = -1e9
        self.faces = []
        self.face = None          # the one being tracked: (x, y, w, h), all 0..1
        self.face_time = -1e9
        self._saved = saved
        self._cfg_dirty = False
        self._running = False
        self._quit = threading.Event()
        self._thread = None
        self.fault = None

    # ---- requests -------------------------------------------------------
    def arm(self, on):
        with self.lock:
            self.armed = bool(on)
            self._stop_motion()

    def set_mode(self, mode):
        if mode not in MODES:
            return
        with self.lock:
            self.mode = mode
            self.face = None
            self.gimbal.release()

    def set_input(self, throttle, turn, pan, tilt, now=None):
        with self.lock:
            self.input_time = time.monotonic() if now is None else now
            driving, looking = bool(throttle or turn), bool(pan or tilt)
            if (self.mode == "follow" and driving) or (self.mode != "manual" and looking):
                self.set_mode("manual")   # a hand on the controls always wins
            self.throttle, self.turn = throttle, turn
            self.gimbal.jog(pan, tilt)

    def aim_at(self, x, y):
        """Point the camera at a spot in the picture."""
        with self.lock:
            dp, dt = picture_angles(x, y, self.cfg, self.zoom)
            self.set_mode("manual")
            self.gimbal.aim(self.gimbal.pan.pos + dp, self.gimbal.tilt.pos + dt)

    def zoom_by(self, steps):
        with self.lock:
            zoom = clamp(self.zoom * 1.25 ** clamp(steps, -1, 1), 1.0, ZOOM_MAX)
            self.zoom = 1.0 if zoom < 1.05 else zoom

    def center(self):
        with self.lock:
            self.set_mode("manual")
            self.gimbal.aim(0.0, 0.0)

    def configure(self, patch):
        with self.lock:
            for key, value in config.clean_patch(patch).items():
                setattr(self.cfg, key, value)
            self._cfg_dirty = True

    def release_input(self):
        """The driver's browser went away."""
        with self.lock:
            self.input_time = -1e9

    # ---- vision ---------------------------------------------------------
    def _pick(self, faces, now):
        if self.face and now - self.face_time < FACE_KEEP:
            px, py = self.face[0] + self.face[2] / 2, self.face[1] + self.face[3] / 2
            near = min(faces, key=lambda f: math.hypot(f[0] + f[2] / 2 - px, f[1] + f[3] / 2 - py))
            if math.hypot(near[0] + near[2] / 2 - px, near[1] + near[3] / 2 - py) < 0.3:
                return near
            return None               # someone else: give the first person time to return
        return max(faces, key=lambda f: f[2] * f[3])

    def on_faces(self, faces, taken, now=None):
        """faces: (x, y, w, h) in 0..1; taken: when the picture was captured."""
        now = time.monotonic() if now is None else now
        with self.lock:
            self.faces = faces
            if self.mode == "manual" or not faces:
                return
            face = self._pick(faces, now)
            if face is None:
                return
            self.face, self.face_time = face, now
            if not self.armed:
                return
            ex, ey = picture_angles(face[0] + face[2] / 2, face[1] + face[3] / 2, self.cfg, self.zoom)
            # Add the error to where the camera was when the picture was taken, not to
            # where it is now. Otherwise every delayed frame causes an overshoot.
            pan, tilt = self.gimbal.angles_at(taken - SERVO_LAG)
            for axis, goal in ((self.gimbal.pan, pan + ex), (self.gimbal.tilt, tilt + ey)):
                reference = axis.pos if axis.target is None else axis.target
                if abs(goal - reference) > self.cfg.track_deadzone:
                    axis.target = clamp(reference + 0.6 * (goal - reference), -axis.limit, axis.limit)

    def _follow_command(self, now):
        if self.face is None or now - self.face_time > FACE_TIMEOUT:
            return 0.0, 0.0
        pan = self.gimbal.pan.pos
        turn = 0.0 if abs(pan) < 6 else clamp(pan / 30, -1, 1)
        size = self.face[3] / self.zoom      # zooming in must not look like being closer
        error = (self.cfg.follow_size - size) / self.cfg.follow_size
        throttle = 0.0 if abs(error) < 0.2 else clamp(error, -0.6, 1.0)
        if abs(pan) > 20:
            throttle = 0.0            # face them first, then drive
        return throttle, turn

    # ---- loop -----------------------------------------------------------
    def _stop_motion(self):
        self.throttle = self.turn = 0.0
        self.mode = "manual"
        self.face = None
        self.gimbal.halt()
        self.drive.stop()

    def tick(self, dt, now):
        with self.lock:
            self.hw.heartbeat()
            if not self.armed:
                return
            connected = now - self.input_time < INPUT_TIMEOUT
            if not connected:
                self.throttle = self.turn = 0.0
                self.gimbal.jog(0.0, 0.0)
            if self.mode == "follow" and connected:
                self.drive.step(dt, *self._follow_command(now), limit=self.cfg.follow_speed)
            else:
                self.drive.step(dt, self.throttle, self.turn)
            self.gimbal.step(dt, now)

    def _save(self, final=False):
        """Keep settings and the last servo position, so the next start does not jerk the mount."""
        if not self.persist:
            return
        with self.lock:
            state = self.gimbal.state()
            still = final or not (self.gimbal.pan.vel or self.gimbal.tilt.vel)
            save_state = bool(self.gimbal.history) and still and state != self._saved
            cfg = copy.copy(self.cfg) if self._cfg_dirty else None
            self._cfg_dirty = False
        try:
            if cfg:
                config.save(cfg)
            if save_state:
                config.write_json(config.STATE_FILE, state)
                self._saved = state
        except OSError as e:
            log.warning("Could not save settings: %s", e)

    def _save_loop(self):
        # Separate thread: SD card writes can stall for longer than a control tick.
        while not self._quit.wait(3):
            self._save()

    def _loop(self):
        period, last = 1 / RATE, time.monotonic()
        due = last
        try:
            while self._running:
                now = time.monotonic()
                self.tick(min(max(now - last, 0.001), 0.05), now)
                last = now
                due = max(due + period, now)
                time.sleep(max(0.0, due - time.monotonic()))
        except Exception as e:     # the daemon's dead-man script then cuts the motors
            self.fault = f"{type(e).__name__}: {e}"
            self.armed = False
            log.exception("Control loop stopped")

    def start(self):
        self._running = True
        self._thread = threading.Thread(target=self._loop, name="control", daemon=True)
        self._thread.start()
        threading.Thread(target=self._save_loop, name="save", daemon=True).start()

    def close(self):
        self._running = False
        self._quit.set()
        if self._thread:
            self._thread.join(1)
        self.hw.close()
        self._save(final=True)

    def telemetry(self):
        with self.lock:
            return {
                "armed": self.armed, "mode": self.mode, "fault": self.fault, "zoom": round(self.zoom, 2),
                "left": round(self.drive.left, 2), "right": round(self.drive.right, 2),
                "pan": round(self.gimbal.pan.pos, 1), "tilt": round(self.gimbal.tilt.pos, 1),
                "faces": [[round(v, 3) for v in f] for f in self.faces],
                "locked": bool(self.face) and time.monotonic() - self.face_time < FACE_TIMEOUT,
                "face": [round(v, 3) for v in self.face] if self.face else None,
            }
