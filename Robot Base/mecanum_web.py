"""
Mecanum drive - control from a web browser (laptop or phone on the same network).

Run on the Pi:
    python3 mecanum_web.py
then open the link it prints (it includes a random access key, new every run).
For ROS 2 status as well, first run: source /opt/ros/jazzy/setup.bash

Keyboard (hold to move, combine keys freely):
    Up / Down      forward / backward
    Left / Right   spin left / right (arc turn if combined with a move)
    a / d          strafe left / right
    w / s          lift up / down (the base ramps to a stop first)
    space          EMERGENCY STOP (same as the red button)
e.g. Up + a = diagonal, Up + Right = drive in an arc.
Phone/touch: hold the on-screen buttons.

Safety:
  - The browser reports every key press and release, so the robot stops as
    soon as you let go.
  - The browser sends its state 10x per second; if nothing arrives for
    FAILSAFE_TIMEOUT (Wi-Fi drop, tab closed, laptop asleep) the robot stops.
  - Switching to another tab or window stops the robot.
  - Only one browser can drive at a time.
  - EMERGENCY STOP (red button, Space, or the physical button on pin 26):
    wheels and lift stop at once and every command is ignored until Reset is
    pressed. The page shows a red banner saying which stop was used. Works
    from any browser with the link, even one that isn't driving. Reset only
    works once the physical button is released.
  - Ctrl-C in the terminal ramps down, brakes, then turns the drivers off.

Speed, ramp rates, wheel trim and pins are in urb_robot.py.
"""

import json
import secrets
import signal
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

from urb_robot import SPEED, MecanumRobot
from urb_log import start_status_log
from urb_ros import start_ros_status

HOST = "0.0.0.0"          # listen on all network interfaces
PORT = 8000

# When turning while moving (e.g. Up + Right), how strong the turn is
# compared with the move. 0.5 = gentle arc, 1.0 = pivot around a wheel.
ARC_TURN = 0.5

# Stop if the browser goes quiet for this long (it sends every 0.1 s)
FAILSAFE_TIMEOUT = 0.5    # seconds

# Another browser may take over once the current one has been silent this long
TAKEOVER_TIMEOUT = 2.0    # seconds

ACCESS_KEY = secrets.token_urlsafe(6)
VALID_KEYS = {"up", "down", "left", "right", "a", "d", "w", "s"}

robot = None              # the MecanumRobot, set in main()


class Controller:
    """Which browser is currently driving (only one at a time)."""
    lock = threading.Lock()
    client = None
    seen = 0.0


def vector_from_keys(keys):
    """Held keys -> (vx, vy, w), same directions as urb_robot."""
    vx = ("up" in keys) - ("down" in keys)
    vy = ("d" in keys) - ("a" in keys)
    w = ("right" in keys) - ("left" in keys)
    if w and (vx or vy):
        w *= ARC_TURN
    return vx, vy, w


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass                               # keep the terminal quiet

    def _authorized(self):
        given = parse_qs(urlparse(self.path).query).get("key", [""])[0]
        return secrets.compare_digest(given.encode(), ACCESS_KEY.encode())

    def _send(self, code, body, ctype="application/json"):
        data = body.encode() if isinstance(body, str) else body
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if urlparse(self.path).path != "/":
            self._send(404, "Not found", "text/plain")
        elif not self._authorized():
            self._send(403, "Wrong or missing key: use the link printed in the Pi's terminal.", "text/plain")
        else:
            self._send(200, PAGE, "text/html; charset=utf-8")

    def _reply(self):
        status = robot.status()
        status.update(robot.estop_info())      # the latch itself, so replies never lag behind it
        return json.dumps({
            "speed": SPEED,
            "status": status,
            "duties": {n: round(d, 1) for n, d in robot.wheel_duties().items()},
            "lift_duty": round(robot.lift_duty(), 1),
        })

    def do_POST(self):
        path = urlparse(self.path).path
        if path not in ("/control", "/estop", "/reset") or not self._authorized():
            self._send(403, '{"error": "forbidden"}')
            return
        if path in ("/estop", "/reset"):
            length = min(int(self.headers.get("Content-Length", 0) or 0), 1000)
            self.rfile.read(length)            # no body needed
            if path == "/estop":
                robot.emergency_stop(source="web")   # any browser with the key, even if not driving
            else:
                robot.reset_estop(source="web")
            self._send(200, self._reply())
            return
        try:
            length = int(self.headers.get("Content-Length", 0))
            if length > 1000:
                raise ValueError("too long")
            msg = json.loads(self.rfile.read(length))
            keys = {k for k in msg.get("keys", []) if k in VALID_KEYS}
            client = str(msg.get("client", ""))[:32]
        except (ValueError, TypeError, AttributeError):
            self._send(400, '{"error": "bad request"}')
            return

        now = time.monotonic()
        with Controller.lock:
            if (Controller.client not in (None, client)
                    and now - Controller.seen < TAKEOVER_TIMEOUT):
                self._send(409, '{"error": "busy"}')
                return
            Controller.client = client
            Controller.seen = now
            robot.drive(*vector_from_keys(keys), source="web", timeout=FAILSAFE_TIMEOUT)
            # w + s together cancel out; the robot stops the base before the lift moves
            robot.lift(("w" in keys) - ("s" in keys), source="web", timeout=FAILSAFE_TIMEOUT)

        self._send(200, self._reply())


def local_ip():
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("10.255.255.255", 1))   # no packet is sent; just picks the LAN interface
            return s.getsockname()[0]
    except OSError:
        return socket.gethostname()


def safe_print(text):
    # The terminal may be gone (e.g. SSH dropped); never let printing stop the shutdown
    try:
        print(text, flush=True)
    except OSError:
        pass


def _quit_signal(signum, frame):
    raise KeyboardInterrupt


def main():
    global robot
    signal.signal(signal.SIGHUP, _quit_signal)
    signal.signal(signal.SIGTERM, _quit_signal)

    server = None
    ros = None
    log = None
    try:
        server = ThreadingHTTPServer((HOST, PORT), Handler)   # fails early if the port is taken
        server.daemon_threads = True
        robot = MecanumRobot()
        log = start_status_log(robot, "web", f"(speed {SPEED} %)")
        ros = start_ros_status(robot)

        print(f"Speed {SPEED} %. Open this on your laptop or phone (same network):")
        print(f"    http://{local_ip()}:{PORT}/?key={ACCESS_KEY}")
        print("Ctrl-C here to stop.")
        if robot.estopped():
            print("Physical EMERGENCY STOP reads PRESSED: robot locked. If the button isn't pressed,\n"
                  "check its wiring (pin 26 to GND) and ESTOP_CONTACT (\"NC\" or \"NO\") in urb_robot.py.")
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        # Don't let a second Ctrl-C (or a dropped SSH) cut the stop sequence short
        for sig in (signal.SIGINT, signal.SIGHUP, signal.SIGTERM):
            signal.signal(sig, signal.SIG_IGN)
        if server is not None:
            server.server_close()
        if robot is not None:
            safe_print("\nStopping...")
            robot.close()                  # ramp down, brake, drivers off
            safe_print("Motors off.")
        if log is not None:
            log.close()                    # after robot.close(), so the final stop is logged
            safe_print(f"Status log saved: {log.path}")
        if ros is not None:
            ros.close()


PAGE = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, user-scalable=no">
<title>Mecanum control</title>
<style>
  :root { color-scheme: light dark; --accent: #2f7de1; --stop: #d64545; }
  body { font-family: system-ui, sans-serif; margin: 0; padding: 16px;
         display: flex; flex-direction: column; align-items: center; gap: 16px;
         user-select: none; -webkit-user-select: none; touch-action: none; }
  h1 { font-size: 1.2rem; margin: 0; }
  #conn { padding: 6px 12px; border-radius: 999px; font-size: .9rem; background: #888; color: #fff; }
  #conn.ok { background: #2e9d5b; }
  #conn.bad { background: var(--stop); }
  #motion { font-size: 1.1rem; font-weight: 600; min-height: 1.4em; text-align: center; }
  .pad { display: grid; grid-template-columns: repeat(3, 84px); gap: 10px; }
  .pad button { height: 84px; font-size: 1.05rem; border-radius: 14px; border: 2px solid #8884;
                background: #8881; color: inherit; touch-action: none; }
  .pad button.on { background: var(--accent); color: #fff; border-color: var(--accent); }
  .pad.lift { grid-template-columns: repeat(2, 131px); }
  .pad.lift button { height: 64px; }
  #lift { font-size: 1rem; text-align: center; min-height: 1.3em; }
  #stop { width: 272px; height: 64px; font-size: 1.2rem; font-weight: 700; border: 0;
          border-radius: 14px; background: var(--stop); color: #fff; letter-spacing: .03em; }
  #estop { display: none; width: 272px; padding: 14px; border-radius: 14px; text-align: center;
           background: var(--stop); color: #fff; box-shadow: 0 0 0 4px #d6454555;
           animation: pulse 1.2s ease-in-out infinite; }
  #estop-title { display: block; font-size: 1.3rem; font-weight: 800; letter-spacing: .03em; }
  #estop-source { display: block; margin-top: 4px; font-weight: 600; }
  #estop-hint { display: block; margin-top: 8px; font-size: .9rem; }
  #estop button { margin-top: 10px; width: 100%; height: 48px; font-size: 1rem; font-weight: 600;
                  border: 2px solid #fff; border-radius: 10px; background: transparent; color: #fff; }
  #estop button:disabled { opacity: .45; }
  @keyframes pulse { 50% { box-shadow: 0 0 0 10px #d6454522; } }
  body.estopped { background: #d645451f; }
  body.estopped #estop { display: block; }
  body.estopped .pad { opacity: .35; pointer-events: none; }
  body.estopped #stop { opacity: .6; }
  .wheels { display: grid; grid-template-columns: repeat(2, 130px); gap: 8px; text-align: center; }
  .wheel { padding: 8px; border-radius: 10px; background: #8881; font-variant-numeric: tabular-nums; }
  .wheel b { display: block; font-size: 1.3rem; }
  .help { font-size: .85rem; opacity: .75; text-align: center; max-width: 340px; line-height: 1.5; }
  kbd { border: 1px solid #8886; border-radius: 4px; padding: 0 4px; }
</style>
</head>
<body>
  <h1>Mecanum control</h1>
  <div id="conn">Connecting...</div>
  <div id="estop">
    <span id="estop-title">EMERGENCY STOP</span>
    <span id="estop-source"></span>
    <span id="estop-hint"></span>
    <button id="reset">Reset</button>
  </div>
  <div id="motion">stopped</div>
  <div id="lift">Lift: stopped</div>
  <div class="pad">
    <button data-k="a">&#8676; Strafe</button>
    <button data-k="up">&#9650;<br>Forward</button>
    <button data-k="d">Strafe &#8677;</button>
    <button data-k="left">&#10226; Turn</button>
    <button data-k="down">&#9660;<br>Back</button>
    <button data-k="right">Turn &#10227;</button>
  </div>
  <div class="pad lift">
    <button data-k="w">&#9650; Lift up</button>
    <button data-k="s">&#9660; Lift down</button>
  </div>
  <button id="stop">EMERGENCY STOP</button>
  <div class="wheels">
    <div class="wheel">Front left<b id="front_left">0</b></div>
    <div class="wheel">Front right<b id="front_right">0</b></div>
    <div class="wheel">Rear left<b id="rear_left">0</b></div>
    <div class="wheel">Rear right<b id="rear_right">0</b></div>
  </div>
  <div class="help">
    Hold <kbd>&uarr;</kbd><kbd>&darr;</kbd> drive, <kbd>&larr;</kbd><kbd>&rarr;</kbd> turn,
    <kbd>A</kbd><kbd>D</kbd> strafe, <kbd>W</kbd><kbd>S</kbd> lift up/down, <kbd>Space</kbd> EMERGENCY STOP.
    Combine keys for diagonals and arcs. Moving the lift stops the base first.
    <br><span id="speed"></span>
  </div>
<script>
const KEY = new URLSearchParams(location.search).get("key") || "";
const CLIENT = Math.random().toString(36).slice(2, 12);
const KEYMAP = { ArrowUp: "up", ArrowDown: "down", ArrowLeft: "left", ArrowRight: "right",
                 a: "a", A: "a", d: "d", D: "d", w: "w", W: "w", s: "s", S: "s" };
const held = new Set();    // keyboard keys down
const touched = new Set(); // on-screen buttons down
const conn = document.getElementById("conn");

function activeKeys() { return [...new Set([...held, ...touched])]; }

function highlight() {
  const on = new Set(activeKeys());
  document.querySelectorAll(".pad button").forEach(b => b.classList.toggle("on", on.has(b.dataset.k)));
}

function setConn(text, ok) { conn.textContent = text; conn.className = ok ? "ok" : "bad"; }

let inFlight = false, again = false;
async function send() {
  if (inFlight) { again = true; return; }
  inFlight = true;
  const ctrl = new AbortController();
  const timer = setTimeout(() => ctrl.abort(), 1000);
  try {
    const r = await fetch("/control?key=" + encodeURIComponent(KEY), {
      method: "POST", headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ client: CLIENT, keys: activeKeys() }), signal: ctrl.signal });
    if (r.status === 409) setConn("Another browser is driving", false);
    else if (!r.ok) setConn("Error " + r.status + (r.status === 403 ? " (wrong key)" : ""), false);
    else {
      const s = await r.json();
      setConn("Connected", true);
      for (const [name, d] of Object.entries(s.duties)) document.getElementById(name).textContent = d.toFixed(0) + " %";
      document.getElementById("speed").textContent = "Speed setting: " + s.speed + " %";
      const st = s.status;
      document.getElementById("motion").textContent =
        st.phase === "stopped" || st.phase === "steady" ? st.motion : st.motion + " (" + st.phase + ")";
      document.getElementById("lift").textContent = "Lift: " + st.lift +
        (s.lift_duty ? " (" + Math.abs(s.lift_duty).toFixed(0) + " %)" : "");
      setEstop(st);
    }
  } catch (e) {
    setConn("Disconnected: robot stops by itself", false);
  } finally {
    clearTimeout(timer);
    inFlight = false;
    if (again) { again = false; send(); }
  }
}

function changed() { highlight(); send(); }
function stopAll() { held.clear(); touched.clear(); changed(); }

// ---- Emergency stop: sent at once, retried until the Pi confirms it ----
let estopped = false;
const SOURCE_TEXT = {
  "web": "Stop button pressed on the web page",
  "physical button": "PHYSICAL STOP BUTTON pressed",
  "terminal": "Stopped from the terminal",
};
// st = status from the Pi: {estop, estop_source, estop_button, ...}
function setEstop(st) {
  const was = estopped;
  estopped = !!st.estop;
  document.body.classList.toggle("estopped", estopped);
  if (!estopped) return;
  held.clear(); touched.clear(); highlight();
  if (!was && navigator.vibrate) navigator.vibrate([200, 100, 200]);   // phones: buzz once
  document.getElementById("estop-source").textContent =
    SOURCE_TEXT[st.estop_source] || ("Stopped by: " + (st.estop_source || "unknown"));
  const buttonHeld = st.estop_button === "pressed";
  document.getElementById("estop-hint").textContent = buttonHeld
    ? "The physical button is still pressed (or its wire is disconnected). Release it to reset."
    : "Robot locked. Release all keys, check it is safe, then press Reset.";
  document.getElementById("reset").disabled = buttonHeld;
}
async function emergencyStop() {
  setEstop({ estop: true, estop_source: "web" });   // lock the page straight away
  for (let i = 0; i < 50; i++) {           // keep trying for ~10 s
    try {
      const r = await fetch("/estop?key=" + encodeURIComponent(KEY), { method: "POST" });
      if (r.ok) { const s = await r.json(); if (s.status.estop) { setEstop(s.status); return; } }
    } catch (e) { /* retry */ }
    await new Promise(res => setTimeout(res, 200));
  }
  setConn("E-STOP NOT CONFIRMED: robot stops anyway once the connection is lost", false);
}
async function resetEstop() {
  held.clear(); touched.clear(); highlight();
  try {
    const r = await fetch("/reset?key=" + encodeURIComponent(KEY), { method: "POST" });
    if (r.ok) { const s = await r.json(); setEstop(s.status); }
  } catch (e) { setConn("Reset failed: try again", false); }
}

document.addEventListener("keydown", e => {
  if (e.key === " ") { e.preventDefault(); if (!e.repeat) emergencyStop(); return; }
  const k = KEYMAP[e.key];
  if (!k) return;
  e.preventDefault();
  if (estopped) return;                    // locked until Reset
  if (!held.has(k)) { held.add(k); changed(); }
});
document.addEventListener("keyup", e => {
  const k = KEYMAP[e.key];
  if (k && held.delete(k)) changed();
});
// Key releases are lost when the page loses focus, so stop instead
window.addEventListener("blur", stopAll);
document.addEventListener("visibilitychange", () => { if (document.hidden) stopAll(); });

document.querySelectorAll(".pad button").forEach(b => {
  const k = b.dataset.k;
  b.addEventListener("pointerdown", e => { e.preventDefault(); if (estopped) return; b.setPointerCapture(e.pointerId); touched.add(k); changed(); });
  const release = () => { if (touched.delete(k)) changed(); };
  b.addEventListener("pointerup", release);
  b.addEventListener("pointercancel", release);
  b.addEventListener("lostpointercapture", release);
  b.addEventListener("contextmenu", e => e.preventDefault());
});
document.getElementById("stop").addEventListener("pointerdown", e => { e.preventDefault(); emergencyStop(); });
document.getElementById("reset").addEventListener("click", resetEstop);

setInterval(send, 100);   // heartbeat: the Pi stops the robot if these stop arriving
send();
</script>
</body>
</html>
"""


if __name__ == "__main__":
    main()
