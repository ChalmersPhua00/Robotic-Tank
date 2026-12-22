"use strict";
const $ = id => document.getElementById(id);
const view = $("view"), ctx = view.getContext("2d");
const base = (location.protocol === "https:" ? "wss://" : "ws://") + location.host;
let state = {}, settings = {}, control = null, connected = false, off = "";
const send = m => { if (connected && control.readyState === 1) control.send(JSON.stringify(m)); };

/* ---- connections ---- */
function connectControl() {
  control = new WebSocket(base + "/ws");
  control.onopen = () => { connected = true; off = ""; };
  control.onmessage = e => {
    const m = JSON.parse(e.data);
    if (m.t === "settings") { settings = m.values; view.width = m.width; view.height = m.height; showSettings(); }
    else if (m.t === "shutdown") { off = m.ok ? "Shutting down. Wait 10 seconds, then switch the power off." : "Could not shut down. Run setup.sh again."; showState(); }
    else { state = m; showState(); }
  };
  control.onclose = () => { connected = false; state = {}; showState(); setTimeout(connectControl, 1000); };
}
function connectVideo() {
  const ws = new WebSocket(base + "/video");
  ws.binaryType = "blob";
  ws.onmessage = async e => {
    try {
      const img = await createImageBitmap(e.data);
      ctx.drawImage(img, 0, 0, view.width, view.height);
      img.close();
      drawFaces();
    } finally { if (ws.readyState === 1) ws.send("ok"); }
  };
  ws.onclose = () => setTimeout(connectVideo, 1000);
}
function drawFaces() {
  const W = view.width, H = view.height;
  for (const f of state.faces || []) {
    const mine = state.locked && state.face && f.every((v, i) => v === state.face[i]);
    ctx.strokeStyle = mine ? "#f2b84b" : "#e8eaec";
    ctx.lineWidth = mine ? 4 : 2;
    ctx.strokeRect(f[0] * W, f[1] * H, f[2] * W, f[3] * H);
  }
}

/* ---- display ---- */
function showState() {
  const s = state;
  $("arm").textContent = s.armed ? "Stop" : "Start";
  $("arm").classList.toggle("live", !!s.armed);
  document.querySelectorAll("[data-mode]").forEach(b => b.setAttribute("aria-pressed", b.dataset.mode === s.mode));
  $("claim").hidden = !connected || s.driver !== false;
  let text = "", bad = false;
  if (off) text = off;
  else if (!connected) { text = "Connection lost, reconnecting"; bad = true; }
  else if (s.fault) { text = "Control loop failed, restart the program: " + s.fault; bad = true; }
  else if (s.low_voltage) { text = "Low voltage: check the battery"; bad = true; }
  else if (s.driver === false) text = "Watching. Someone else is driving.";
  else if (s.armed && s.mode !== "manual") text = s.locked ? "Following a face" : "Looking for a face";
  if ($("status").textContent !== text) $("status").textContent = text;
  $("status").classList.toggle("bad", bad);
  $("zoom-value").textContent = (Math.round((s.zoom || 1) * 10) / 10) + "×";
}
const FIELDS = {
  rotate_180: "Rotate picture 180°",
  swap_tracks: "Swap left and right motors", invert_left: "Reverse left motor", invert_right: "Reverse right motor",
  track_trim: ["Straight-line trim", 0.02], turn_rate: ["Turning strength", 0.05], min_duty: ["Minimum motor power", 0.01],
  invert_pan: "Reverse camera left/right movement", invert_tilt: "Reverse camera up/down movement",
  camera_speed: ["Camera speed (°/s)", 5], camera_accel: ["Camera acceleration (°/s²)", 10],
  pan_limit: ["Left/right limit (°)", 1], tilt_limit: ["Up/down limit (°)", 1],
  pan_center_us: ["Left/right centre (µs)", 5], tilt_center_us: ["Up/down centre (µs)", 5],
  hfov: ["Lens field of view (°)", 1], follow_speed: ["Follow speed limit", 0.05], follow_size: ["Follow distance (face size)", 0.01],
};
const RANGE = { track_trim: [-0.4, 0.4], turn_rate: [0.2, 1], min_duty: [0, 0.6], camera_speed: [10, 180], camera_accel: [30, 600],
  pan_limit: [5, 90], tilt_limit: [5, 90], pan_center_us: [1200, 1800], tilt_center_us: [1200, 1800], hfov: [30, 160],
  follow_speed: [0.1, 0.6], follow_size: [0.08, 0.6] };
const tidy = v => String(Math.round(v * 100) / 100);
function buildSettings() {
  for (const [key, spec] of Object.entries(FIELDS)) {
    const label = document.createElement("label"), input = document.createElement("input"), out = document.createElement("output");
    const toggle = typeof spec === "string";
    label.append(toggle ? spec : spec[0], input, out);
    input.id = "f-" + key;
    if (toggle) input.type = "checkbox";
    else { input.type = "range"; [input.min, input.max] = RANGE[key]; input.step = spec[1]; input.oninput = () => { out.textContent = tidy(+input.value); }; }
    input.onchange = () => send({ t: "settings", values: { [key]: toggle ? input.checked : +input.value } });
    $("fields").append(label);
  }
}
function showSettings() {
  for (const [key, spec] of Object.entries(FIELDS)) {
    const input = $("f-" + key);
    if (typeof spec === "string") input.checked = settings[key];
    else { input.value = settings[key]; input.nextSibling.textContent = tidy(settings[key]); }
  }
  $("speed").value = settings.speed_limit;
  $("speed-out").textContent = Math.round(settings.speed_limit * 100) + "%";
}
function setSpeed(v) {
  settings.speed_limit = Math.min(1, Math.max(0.1, Math.round(v * 20) / 20));
  showSettings();
  send({ t: "settings", values: { speed_limit: settings.speed_limit } });
}

/* ---- input ---- */
const keys = new Set();
const sticks = { "drive-stick": [0, 0], "camera-stick": [0, 0] };
const DRIVE_KEYS = ["KeyW", "KeyA", "KeyS", "KeyD", "ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight"];
const stop = () => { keys.clear(); send({ t: "stop" }); };
const arm = () => { if (!state.armed) send({ t: "arm" }); };
/* Saves the newest full picture to this device's Downloads folder. */
function snapshot() {
  if (!connected) return;
  const d = new Date(), two = n => String(n).padStart(2, "0"), a = document.createElement("a");
  a.href = "/snapshot.jpg";
  a.download = `tank-${d.getFullYear()}${two(d.getMonth() + 1)}${two(d.getDate())}-${two(d.getHours())}${two(d.getMinutes())}${two(d.getSeconds())}.jpg`;
  a.click();
}
const zoom = steps => send({ t: "zoom", steps });
const mode = m => send({ t: "mode", mode: m });

addEventListener("keydown", e => {
  if (e.ctrlKey || e.metaKey || e.altKey) return;
  if (e.code === "Space" || e.code === "Escape") { stop(); if (e.code === "Space") e.preventDefault(); return; }
  if (document.querySelector("dialog[open]")) return;
  if (DRIVE_KEYS.includes(e.code)) { keys.add(e.code); e.preventDefault(); return; }
  if (e.code === "Enter") { e.preventDefault(); if (!e.repeat) arm(); return; }
  if (e.key === "+" || e.key === "=") return zoom(1);
  if (e.key === "-") return zoom(-1);
  if (e.code === "KeyZ") return setSpeed(settings.speed_limit - 0.05);
  if (e.code === "KeyX") return setSpeed(settings.speed_limit + 0.05);
  if (e.repeat) return;
  if (e.code === "KeyC") send({ t: "center" });
  if (e.code === "KeyP") snapshot();
  const n = { Digit1: "manual", Digit2: "track", Digit3: "follow" }[e.code];
  if (n) mode(n);
});
addEventListener("keyup", e => {
  keys.delete(e.code);
  if (e.code === "Space") e.preventDefault();   // do not "click" a focused button
});
const letGo = () => { keys.clear(); for (const id in sticks) resetStick(id); };
addEventListener("blur", letGo);
document.addEventListener("visibilitychange", () => { if (document.hidden) letGo(); });

function resetStick(id) { sticks[id] = [0, 0]; $(id).firstElementChild.style.transform = ""; }
for (const id in sticks) {
  const el = $(id);
  const move = e => {
    if (!el.hasPointerCapture(e.pointerId)) return;
    const r = el.getBoundingClientRect(), R = r.width / 2;
    let x = (e.clientX - r.left - R) / R, y = (e.clientY - r.top - R) / R;
    const len = Math.hypot(x, y);
    if (len > 1) { x /= len; y /= len; }
    el.firstElementChild.style.transform = `translate(${x * R * 0.7}px, ${y * R * 0.7}px)`;
    sticks[id] = [curve(x), curve(-y)];
  };
  el.onpointerdown = e => { el.setPointerCapture(e.pointerId); move(e); };
  el.onpointermove = move;
  el.onpointerup = el.onpointercancel = el.onlostpointercapture = () => resetStick(id);
}
/* Small dead zone, then gentle near the middle and full at the edge. */
function curve(v) {
  const a = Math.abs(v);
  if (a < 0.1) return 0;
  const t = (a - 0.1) / 0.9;
  return Math.sign(v) * (0.4 * t + 0.6 * t * t * t);
}
let padWas = [];
function gamepad() {
  const p = navigator.getGamepads ? [...navigator.getGamepads()].find(g => g && g.mapping === "standard") : null;
  if (!p) return [0, 0, 0, 0];
  const hit = i => p.buttons[i].pressed && !padWas[i];
  if (hit(1)) stop();
  if (hit(9)) arm();
  if (hit(3)) send({ t: "center" });
  padWas = p.buttons.map(b => b.pressed);
  return [curve(-p.axes[1]), curve(p.axes[0]), curve(p.axes[2]), curve(-p.axes[3])];
}
const pair = (plus, minus) => (keys.has(plus) ? 1 : 0) - (keys.has(minus) ? 1 : 0);
const sum = (...v) => Math.max(-1, Math.min(1, v.reduce((a, b) => a + b)));
setInterval(() => {
  const g = gamepad(), d = sticks["drive-stick"], c = sticks["camera-stick"];
  if (document.hidden) return;                  // silence makes the robot stop
  send({ t: "input",
    throttle: sum(pair("KeyW", "KeyS"), d[1], g[0]), turn: sum(pair("KeyD", "KeyA"), d[0], g[1]),
    pan: sum(pair("ArrowRight", "ArrowLeft"), c[0], g[2]), tilt: sum(pair("ArrowUp", "ArrowDown"), c[1], g[3]) });
}, 50);

view.onclick = e => {
  const r = view.getBoundingClientRect(), k = Math.min(r.width / view.width, r.height / view.height);
  const x = (e.clientX - r.left - (r.width - view.width * k) / 2) / (view.width * k);
  const y = (e.clientY - r.top - (r.height - view.height * k) / 2) / (view.height * k);
  if (x >= 0 && x <= 1 && y >= 0 && y <= 1) send({ t: "aim", x, y });
};
$("arm").onclick = () => state.armed ? stop() : arm();
$("claim").onclick = () => send({ t: "claim" });
$("zoom-in").onclick = () => zoom(1);
$("zoom-out").onclick = () => zoom(-1);
$("center").onclick = () => send({ t: "center" });
$("snapshot").onclick = snapshot;
$("info").onclick = () => {
  $("help").hidden = !$("help").hidden;
  $("info").setAttribute("aria-expanded", !$("help").hidden);
};
$("speed").oninput = () => { $("speed-out").textContent = Math.round($("speed").value * 100) + "%"; };
$("speed").onchange = () => { setSpeed(+$("speed").value); $("speed").blur(); };
$("open-settings").onclick = () => { letGo(); $("settings").showModal(); };
$("open-shutdown").onclick = () => { letGo(); $("shutdown").showModal(); };
$("confirm-shutdown").onclick = () => send({ t: "shutdown" });
document.querySelectorAll("[data-mode]").forEach(b => { b.onclick = () => mode(b.dataset.mode); });

buildSettings();
connectControl();
connectVideo();
