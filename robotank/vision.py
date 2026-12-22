"""Camera, JPEG stream and face detection."""
import logging
import threading
import time

import cv2
import numpy as np

from .config import MODEL_FILE

log = logging.getLogger(__name__)
DETECT_SIZE = (640, 480)


class FrameHub:
    """Holds only the newest JPEG, so a slow viewer skips frames instead of falling behind."""

    def __init__(self):
        self.jpeg = None
        self.seq = 0
        self._loop = None
        self._waiters = set()

    def bind(self, loop):
        self._loop = loop

    def publish(self, jpeg):
        self.jpeg = jpeg
        self.seq += 1
        if self._loop and not self._loop.is_closed():
            self._loop.call_soon_threadsafe(self._wake)

    def _wake(self):
        waiters, self._waiters = self._waiters, set()
        for w in waiters:
            if not w.done():
                w.set_result(None)

    async def next(self, seen):
        while self.seq == seen or self.jpeg is None:
            w = self._loop.create_future()
            self._waiters.add(w)
            await w
        return self.seq, self.jpeg


class FaceFinder:
    """Quick half-size search first; the slower full-size search reaches about twice as far."""

    def __init__(self, score):
        if not MODEL_FILE.exists():
            raise SystemExit(f"Missing {MODEL_FILE.name}. Run ./setup.sh")
        self.net = cv2.FaceDetectorYN.create(str(MODEL_FILE), "", DETECT_SIZE, score, 0.3, 50)
        self.far = False   # the last face needed the full-size search

    def _search(self, bgr):
        h, w = bgr.shape[:2]
        self.net.setInputSize((w, h))
        found = self.net.detect(bgr)[1]
        return [] if found is None else [
            (float(f[0] / w), float(f[1] / h), float(f[2] / w), float(f[3] / h)) for f in found]

    def find(self, bgr):
        if not self.far:
            faces = self._search(cv2.resize(bgr, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA))
            if faces:
                return faces
        faces = self._search(bgr)
        self.far = bool(faces) and max(f[3] for f in faces) < 0.3
        return faces


class PiCamera:
    def __init__(self, cfg, hub):
        from libcamera import Transform
        from picamera2 import Picamera2
        from picamera2.encoders import MJPEGEncoder, Quality
        from picamera2.outputs import Output

        class ToHub(Output):
            def outputframe(self, frame, *args, **kwargs):
                hub.publish(bytes(frame))

        self.cfg, self.cam = cfg, Picamera2()
        self._transform, self._encoder, self._output = Transform, MJPEGEncoder, ToHub
        self._quality = Quality.MEDIUM
        self._start()

    def _start(self):
        cfg, flip = self.cfg, self.cfg.rotate_180
        self.cam.configure(self.cam.create_video_configuration(
            main={"size": (cfg.width, cfg.height), "format": "YUV420"},
            lores={"size": DETECT_SIZE, "format": "YUV420"},
            raw={"size": (1296, 972)},     # full field of view, not a crop
            transform=self._transform(hflip=int(flip), vflip=int(flip)),
            controls={"FrameRate": cfg.fps},
            buffer_count=5))
        self.cam.start_recording(self._encoder(), self._output(), quality=self._quality)
        self.rotated, self.zoom = flip, 1.0
        self._full = self.cam.camera_controls["ScalerCrop"][1]   # whole picture: x, y, width, height

    def refresh(self, zoom):
        """Apply rotation and zoom changes. Call from the tracker thread only."""
        if self.rotated != self.cfg.rotate_180:
            self.cam.stop_recording()
            self._start()
        if self.zoom != zoom:
            x, y, w, h = self._full
            cw, ch = int(w / zoom), int(h / zoom)
            self.cam.set_controls({"ScalerCrop": (x + (w - cw) // 2, y + (h - ch) // 2, cw, ch)})
            self.zoom = zoom

    def grab(self):
        """Newest small picture and the time it was taken (time.monotonic clock)."""
        request = self.cam.capture_request()
        try:
            yuv = request.make_array("lores")
            taken = request.get_metadata()["SensorTimestamp"] / 1e9
        finally:
            request.release()
        return cv2.cvtColor(yuv[:, :DETECT_SIZE[0]], cv2.COLOR_YUV420p2BGR), taken

    def close(self):
        self.cam.stop_recording()
        self.cam.close()


class FakeCamera:
    """Moving test picture, for running without a Pi camera."""

    def __init__(self, cfg, hub):
        self.cfg, self.hub, self.running = cfg, hub, True
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        w, h, n = self.cfg.width, self.cfg.height, 0
        while self.running:
            img = np.full((h, w, 3), 60, np.uint8)
            cv2.circle(img, (n * 8 % w, h // 2), 40, (90, 160, 220), -1)
            cv2.putText(img, f"TEST PICTURE {n}", (30, 60), cv2.FONT_HERSHEY_SIMPLEX, 1, (230, 230, 230), 2)
            self.hub.publish(cv2.imencode(".jpg", img)[1].tobytes())
            n += 1
            time.sleep(1 / 20)

    def refresh(self, zoom):
        pass

    def grab(self):
        time.sleep(0.05)
        return np.full((DETECT_SIZE[1], DETECT_SIZE[0], 3), 60, np.uint8), time.monotonic()

    def close(self):
        self.running = False
        self.thread.join(1)


class Tracker:
    """Feeds faces to the controller. Idle in manual mode, to save power."""

    def __init__(self, cfg, camera, controller):
        self.camera, self.controller = camera, controller
        self.finder = FaceFinder(cfg.face_score)
        self.fps = 0.0
        self.running = True
        self.thread = threading.Thread(target=self._run, name="tracker", daemon=True)
        self.thread.start()

    def _run(self):
        last = time.monotonic()
        while self.running:
            try:
                self.camera.refresh(self.controller.zoom)
            except Exception:
                log.exception("Could not rotate or zoom the picture")
                time.sleep(1)
            if self.controller.mode == "manual":
                self.fps = 0.0
                self.controller.faces = []
                time.sleep(0.05)
                last = time.monotonic()
                continue
            try:
                picture, taken = self.camera.grab()
                self.controller.on_faces(self.finder.find(picture), taken)
            except Exception:
                log.exception("Face detection failed")
                time.sleep(0.5)
            now = time.monotonic()
            self.fps += 0.1 * (1 / max(now - last, 1e-3) - self.fps)
            last = now

    def close(self):
        self.running = False
        self.thread.join(1)
