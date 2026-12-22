"""Settings. Defaults live here; per-robot changes are saved to config.local.json."""
import json
import os
import secrets
from dataclasses import asdict, dataclass, fields
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
LOCAL_FILE = ROOT / "config.local.json"
STATE_FILE = ROOT / "state.json"
MODEL_FILE = ROOT / "models" / "face_detection_yunet_2023mar.onnx"


@dataclass
class Config:
    # Wiring (BCM numbers, same as the README table)
    left_in1: int = 4
    left_in2: int = 17
    left_en: int = 25
    right_in1: int = 27
    right_in2: int = 23
    right_en: int = 22
    pan_pin: int = 13
    tilt_pin: int = 12

    # Drive
    swap_tracks: bool = False
    invert_left: bool = False
    invert_right: bool = False
    speed_limit: float = 0.5      # fraction of full power
    turn_rate: float = 0.7        # turning strength relative to throttle
    min_duty: float = 0.25        # lowest duty at which the tracks actually move
    drive_accel: float = 2.0      # full-scale units per second
    drive_brake: float = 5.0
    track_trim: float = 0.0       # + slows the right track, - slows the left

    # Camera mount (degrees; + is right / up)
    invert_pan: bool = False
    invert_tilt: bool = False
    pan_center_us: int = 1500
    tilt_center_us: int = 1500
    pan_limit: float = 40.0
    tilt_limit: float = 40.0
    camera_speed: float = 60.0    # degrees per second
    camera_accel: float = 180.0   # degrees per second squared

    # Vision
    width: int = 960
    height: int = 720
    fps: int = 30
    hfov: float = 54.0            # horizontal field of view of the lens
    rotate_180: bool = True       # the camera is mounted upside down
    face_score: float = 0.6
    track_deadzone: float = 2.0   # degrees of error that are ignored

    # Follow mode
    follow_speed: float = 0.35    # power cap while driving itself
    follow_size: float = 0.22     # face height / picture height to keep

    # Server
    port: int = 8080
    access_key: str = ""


# What the settings panel may change, with the allowed range.
EDITABLE = {
    "rotate_180": bool, "swap_tracks": bool, "invert_left": bool, "invert_right": bool,
    "invert_pan": bool, "invert_tilt": bool,
    "speed_limit": (0.1, 1.0), "turn_rate": (0.2, 1.0), "min_duty": (0.0, 0.6),
    "track_trim": (-0.4, 0.4),
    "pan_center_us": (1200, 1800), "tilt_center_us": (1200, 1800),
    "pan_limit": (5, 90), "tilt_limit": (5, 90),
    "camera_speed": (10, 180), "camera_accel": (30, 600),
    "hfov": (30, 160), "follow_speed": (0.1, 0.6), "follow_size": (0.08, 0.6),
}


def clean_patch(patch):
    """Return only valid, in-range settings from untrusted input."""
    out = {}
    for key, value in patch.items():
        rule = EDITABLE.get(key)
        if rule is bool and isinstance(value, bool):
            out[key] = value
        elif isinstance(rule, tuple) and type(value) in (int, float) and value == value:
            value = min(max(value, rule[0]), rule[1])
            out[key] = int(value) if key.endswith("_us") else float(value)
    return out


def write_json(path, data):
    """Replace the file in one step, so a power cut cannot leave half a file."""
    tmp = path.with_suffix(".tmp")
    fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, "w") as f:
        json.dump(data, f, indent=2)
        f.flush()
        os.fsync(f.fileno())
    tmp.replace(path)


def load():
    saved = json.loads(LOCAL_FILE.read_text()) if LOCAL_FILE.exists() else {}
    known = {f.name for f in fields(Config)}
    cfg = Config(**{k: v for k, v in saved.items() if k in known})
    if not cfg.access_key:
        cfg.access_key = secrets.token_urlsafe(9)
        save(cfg)
    return cfg


def save(cfg):
    """Store only what differs from the defaults."""
    base = asdict(Config())
    write_json(LOCAL_FILE, {k: v for k, v in asdict(cfg).items() if v != base[k]})
