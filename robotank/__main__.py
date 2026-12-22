"""Start everything: python -m robotank"""
import argparse
import contextlib
import fcntl
import json
import logging
import socket

from aiohttp import web

from . import config
from .controller import Controller
from .hal import FakeHardware, PigpioHardware
from .server import Server
from .vision import FakeCamera, FrameHub, PiCamera, Tracker


def main():
    p = argparse.ArgumentParser(prog="robotank")
    p.add_argument("--no-gpio", action="store_true", help="do not touch motors or servos")
    p.add_argument("--no-camera", action="store_true", help="use a moving test picture")
    p.add_argument("--port", type=int)
    args = p.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(name)s: %(message)s")
    logging.getLogger("aiohttp.access").setLevel(logging.WARNING)

    # Two copies would fight over the same pins.
    lock = open(config.ROOT / "robotank" / "__init__.py")
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        raise SystemExit("The robot program is already running, probably since boot.\nStop it with: sudo systemctl stop robotank")

    cfg = config.load()
    saved = {}
    if config.STATE_FILE.exists():
        with contextlib.suppress(ValueError):
            saved = json.loads(config.STATE_FILE.read_text())

    hub = FrameHub()
    camera = (FakeCamera if args.no_camera else PiCamera)(cfg, hub)
    controller = tracker = None
    try:
        hw = (FakeHardware if args.no_gpio else PigpioHardware)(cfg)
        controller = Controller(cfg, hw, saved, persist=not args.no_gpio)
        controller.start()
        tracker = Tracker(cfg, camera, controller)
        port = args.port or cfg.port
        print(f"\n  Open  http://{socket.gethostname()}.local:{port}/?key={cfg.access_key}\n", flush=True)
        web.run_app(Server(cfg, controller, hub, tracker, can_power_off=not args.no_gpio).app(), port=port, print=None, shutdown_timeout=2)
    finally:
        if tracker:
            tracker.close()
        if controller:
            controller.close()
        camera.close()


if __name__ == "__main__":
    main()
