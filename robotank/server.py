"""Web page, live video and control sockets."""
import asyncio
import contextlib
import hmac
import json
import logging
import math
import re
from dataclasses import asdict
from pathlib import Path
from urllib.parse import urlsplit

from aiohttp import WSMsgType, web

from .config import EDITABLE

log = logging.getLogger(__name__)
WEB = Path(__file__).parent / "web"
COOKIE = "robotank_key"
LOGIN = """<!DOCTYPE html><meta charset=utf-8><meta name=viewport content="width=device-width">
<title>Robotic Tank</title><body style="font:16px system-ui;background:#14171a;color:#e8eaec;padding:15vh 24px">
<form><label for=k>Access key (shown in the terminal when the robot starts)</label><br><br>
<input id=k name=key autocomplete=off autocapitalize=none autocorrect=off spellcheck=false autofocus style="font:inherit;padding:8px"> <button style="font:inherit;padding:8px 16px">Open</button></form>"""


def number(value, lo=-1.0, hi=1.0):
    if type(value) not in (int, float) or not math.isfinite(value):
        return 0.0
    return min(max(float(value), lo), hi)


class Server:
    def __init__(self, cfg, controller, hub, tracker, can_power_off=False):
        self.cfg, self.controller, self.hub, self.tracker = cfg, controller, hub, tracker
        self.can_power_off = can_power_off
        self.sockets = set()
        self.driver = None        # the one browser whose controls count
        self.health = {}

    def app(self):
        app = web.Application(middlewares=[self._auth])
        app.router.add_get("/", lambda r: web.FileResponse(WEB / "index.html"))
        app.router.add_get("/ws", self._control)
        app.router.add_get("/video", self._video)
        app.router.add_get("/stream.mjpg", self._mjpeg)
        app.router.add_get("/snapshot.jpg", self._snapshot)
        app.router.add_static("/static", WEB)
        app.cleanup_ctx.append(self._background)
        app.on_shutdown.append(self._shutdown)
        return app

    # ---- access ---------------------------------------------------------
    @web.middleware
    async def _auth(self, request, handler):
        def valid(key):
            return hmac.compare_digest(key.encode(), self.cfg.access_key.encode())
        given = request.query.get("key")
        if given is not None:
            given = re.sub(r"[^\w-]", "", given)   # a full stop or space copied along with the link
        if given is not None and valid(given):
            if request.path != "/":
                return await handler(request)     # e.g. /stream.mjpg?key=... in VLC
            reply = web.HTTPFound("/")
            reply.set_cookie(COOKIE, given, max_age=31536000, httponly=True, samesite="Lax")
            return reply
        if not valid(request.cookies.get(COOKIE, "")):
            hint = "<p>That key is not right. Check it and try again.</p>" if given else ""
            return web.Response(text=LOGIN + hint, content_type="text/html", status=401)
        origin = request.headers.get("Origin")
        if origin and urlsplit(origin).netloc != request.host:
            return web.Response(text="Wrong origin", status=403)
        return await handler(request)

    # ---- video ----------------------------------------------------------
    async def _video(self, request):
        """One JPEG per message; the browser confirms each, so delay cannot build up."""
        ws = web.WebSocketResponse(heartbeat=10, compress=False)
        await ws.prepare(request)
        self.sockets.add(ws)
        window = asyncio.Semaphore(2)

        async def send():
            seen = 0
            while True:
                await window.acquire()
                seen, jpeg = await self.hub.next(seen)
                await ws.send_bytes(jpeg)
        task = asyncio.create_task(send())
        try:
            async for _ in ws:
                window.release()
        finally:
            self.sockets.discard(ws)
            task.cancel()
            with contextlib.suppress(asyncio.CancelledError, ConnectionError, RuntimeError):
                await task
        return ws

    async def _mjpeg(self, request):
        reply = web.StreamResponse(headers={
            "Content-Type": "multipart/x-mixed-replace; boundary=frame", "Cache-Control": "no-store"})
        await reply.prepare(request)
        seen = 0
        with contextlib.suppress(ConnectionError):
            while True:
                seen, jpeg = await self.hub.next(seen)
                await reply.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpeg)
                                  + jpeg + b"\r\n")
        return reply

    async def _snapshot(self, request):
        _, jpeg = await self.hub.next(0)
        return web.Response(body=jpeg, content_type="image/jpeg", headers={"Cache-Control": "no-store"})

    # ---- control --------------------------------------------------------
    def _settings(self):
        values = asdict(self.cfg)
        return {"t": "settings", "values": {k: values[k] for k in EDITABLE},
                "width": self.cfg.width, "height": self.cfg.height}

    async def _control(self, request):
        ws = web.WebSocketResponse(heartbeat=5)
        await ws.prepare(request)
        self.sockets.add(ws)
        if self.driver is None:
            self.driver = ws
        try:
            await ws.send_json(self._settings())
            sender = asyncio.create_task(self._telemetry(ws))
            try:
                async for msg in ws:
                    if msg.type != WSMsgType.TEXT:
                        continue
                    try:
                        data = json.loads(msg.data)
                    except ValueError:
                        continue
                    if isinstance(data, dict):
                        await self._handle(ws, data)
            finally:
                sender.cancel()
        finally:
            self.sockets.discard(ws)
            if self.driver is ws:
                self.driver = None
                self.controller.release_input()
        return ws

    async def _handle(self, ws, m):
        c, kind = self.controller, m.get("t")
        if kind == "stop":            # anyone watching may stop the robot
            c.arm(False)
            return
        if kind == "claim":
            c.release_input()
            self.driver = ws
            return
        if ws is not self.driver:
            return
        if kind == "input":
            c.set_input(*(number(m.get(k)) for k in ("throttle", "turn", "pan", "tilt")))
        elif kind == "arm":
            c.arm(True)
        elif kind == "mode":
            c.set_mode(m.get("mode"))
        elif kind == "aim":
            c.aim_at(number(m.get("x"), 0, 1), number(m.get("y"), 0, 1))
        elif kind == "zoom":
            c.zoom_by(number(m.get("steps")))
        elif kind == "center":
            c.center()
        elif kind == "shutdown":
            c.arm(False)
            await ws.send_json({"t": "shutdown", "ok": await self._power_off()})
        elif kind == "settings" and isinstance(m.get("values"), dict):
            c.configure(m["values"])
            await ws.send_json(self._settings())

    async def _power_off(self):
        """Allowed by the rule that setup.sh puts in /etc/sudoers.d/robotank."""
        if not self.can_power_off:
            log.warning("Test mode: not shutting down")
            return True
        p = await asyncio.create_subprocess_exec("sudo", "-n", "/usr/bin/systemctl", "poweroff")
        return await p.wait() == 0

    async def _telemetry(self, ws):
        with contextlib.suppress(ConnectionError, RuntimeError):
            while not ws.closed:
                await ws.send_json({"t": "state", **self.controller.telemetry(), **self.health,
                                    "driver": self.driver is ws,
                                    "track_fps": round(self.tracker.fps)})
                await asyncio.sleep(0.1)

    # ---- lifecycle ------------------------------------------------------
    async def _background(self, app):
        self.hub.bind(asyncio.get_running_loop())
        task = asyncio.create_task(self._watch_health())
        yield
        task.cancel()

    async def _watch_health(self):
        async def ask(*args):
            p = await asyncio.create_subprocess_exec(
                "vcgencmd", *args, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.DEVNULL)
            return (await p.communicate())[0].decode().strip().partition("=")[2]
        while True:
            try:
                temp, flags = await ask("measure_temp"), await ask("get_throttled")
                self.health = {"temp": float(temp.rstrip("'C")), "low_voltage": bool(int(flags, 16) & 1)}
            except (OSError, ValueError):
                self.health = {}
            await asyncio.sleep(5)

    async def _shutdown(self, app):
        self.controller.arm(False)
        for ws in list(self.sockets):
            await ws.close(code=1001)
