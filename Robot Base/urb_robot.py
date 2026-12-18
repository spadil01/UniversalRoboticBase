"""
URB mecanum base: motors, mecanum math, ramping and status, in one class.

Every control script (terminal, web, later ROS) uses this instead of
touching the GPIO itself, so there is one place for settings and one
answer to "what is the robot doing right now?".

    from urb_robot import MecanumRobot

    robot = MecanumRobot()
    robot.drive(1, 0, 0, source="my_script")   # forward
    robot.lift(1, source="my_script")          # raise (base stops first)
    print(robot.status())                      # {"motion": "forward", ...}
    robot.close()                              # ramp down, brake, drivers off

Directions for drive(vx, vy, w), each from -1 to 1 (fraction of SPEED):
    vx = forward (+) / backward (-)
    vy = right (+) / left (-)
    w  = turn right / clockwise (+), turn left / counter-clockwise (-)
lift(direction): 1 = raise, -1 = lower, 0 = stop.
emergency_stop(): stop everything at once and ignore all commands until
reset_estop() is called.

Lift / base interlock: while the lift is asked to move, the base ignores
drive commands and ramps down to a stop; the lift only starts once the base
has been fully stopped for LIFT_SETTLE seconds. The base can drive again once
the lift has stopped.
NOT YET: the base is NOT blocked from driving while the lift is raised
(the lift position isn't known yet: no limit switches).
"""

import os
import signal
import threading
import time

import RPi.GPIO as GPIO

# ================= Settings you will likely want to tune =================

# Top motor speed in percent (100 = full speed)
SPEED = 80

# Ramping, in percent duty per second. Lower = gentler, smaller current spikes.
# The current spike depends on the rate, not on SPEED, so these stay the same
# when SPEED changes; only the ramp times change.
# With SPEED = 80: 60 %/s reaches full speed in 1.33 s, 100 %/s stops in 0.8 s,
# forward -> backward takes about 2.1 s.
ACCEL_RATE = 60.0
DECEL_RATE = 100.0

# After stopping, hold the active brake this long before releasing the drivers on exit
BRAKE_HOLD = 1.0

# Robot geometry, measured between wheel centers (any unit, just be consistent).
#   WHEELBASE   = front axle to rear axle
#   FRONT_TRACK = front-left wheel to front-right wheel
#   REAR_TRACK  = rear-left wheel to rear-right wheel
# Used to scale each wheel's share of a turn so the robot spins about its center.
WHEELBASE = 28.0      # cm
FRONT_TRACK = 50.0    # cm
REAR_TRACK = 50.5     # cm

# Strafing speed as a fraction of SPEED (0.5 = half speed). Kept low because of
# the scissor lift and its payload on top. Also applies to the sideways part
# of diagonals.
STRAFE_SCALE = 0.625     # 0.625 x SPEED 80 = 50 % strafing

# Per-wheel speed correction (1.0 = no change). If the robot drifts while
# driving straight, lower the trim on the wheels on the side it drifts away from.
# Prefer correcting drift by lowering the faster wheels: at SPEED = 100 a trim
# above 1.0 would have no effect (wheels can't go past 100 %).
WHEEL_TRIM = {
    "front_left": 1.0,
    "front_right": 1.0,
    "rear_left": 1.0,
    "rear_right": 1.0,
}

# ================= Hardware setup (physical pin numbers) =================

PWM_FREQ = 1000          # Hz
LOOP_HZ = 50             # control loop rate

MOTORS = {
    # front_left:  R_EN GPIO16, L_EN GPIO6,  R_PWM GPIO12, L_PWM GPIO13
    "front_left":  {"R_EN": 36, "L_EN": 31, "R_PWM": 32, "L_PWM": 33, "invert": False},
    # front_right: R_EN GPIO26, L_EN GPIO20, R_PWM GPIO19, L_PWM GPIO21
    "front_right": {"R_EN": 37, "L_EN": 38, "R_PWM": 35, "L_PWM": 40, "invert": True},
    # rear_left:   R_EN GPIO22, L_EN GPIO18, R_PWM GPIO17, L_PWM GPIO27
    "rear_left":   {"R_EN": 15, "L_EN": 12, "R_PWM": 11, "L_PWM": 13, "invert": False},
    # rear_right:  R_EN GPIO5,  L_EN GPIO23, R_PWM GPIO24, L_PWM GPIO25
    "rear_right":  {"R_EN": 29, "L_EN": 16, "R_PWM": 18, "L_PWM": 22, "invert": True},
}
WHEELS = ("front_left", "front_right", "rear_left", "rear_right")
ZERO = {name: 0.0 for name in WHEELS}

# ================= Scissor lift =================

LIFT = {
    # R_EN GPIO11, L_EN GPIO4, R_PWM GPIO9 (lowers), L_PWM GPIO10 (raises)
    "R_EN": 23, "L_EN": 7, "R_PWM": 21, "L_PWM": 19,
    "raise": "L_PWM",      # found with lift_test.py; if 'w' lowers the lift, change to "R_PWM"
}
LIFT_SPEED = 75.0          # percent power while raising or lowering
LIFT_RAMP_RATE = 300.0     # percent per second (300 = 0.25 s soft start/stop at 75 %)
LIFT_SETTLE = 0.5          # seconds the base must be fully stopped before the lift moves
# Optional limit on continuous lift movement, in seconds (release and press
# again to continue). None = no limit: the lift moves until the key is
# released. The team chose no limit for the prototype; there are no limit
# switches, so watch the lift and let go before the end of travel.
LIFT_MAX_RUN = None

# ================= Emergency stop =================

# How hard an emergency stop brakes the wheels, in percent duty per second.
# None = instant: every motor goes straight to 0 % with the brake on (fastest
# stop, but the hardest jolt). A number (e.g. 300) = a very short ramp instead.
# The lift always stops instantly.
ESTOP_DECEL_RATE = None

# Physical emergency stop button: GPIO7 = physical pin 26, other side to GND
# (pin 25, right next to it). Moved from pin 24 (GPIO8) on 2026-12-15.
# The Pi's internal pull-up is used.
#   "NC" = normally-closed contact (recommended, fail-safe): pin reads LOW while
#          the button is NOT pressed; pressed OR a broken wire reads HIGH = stop.
#   "NO" = normally-open contact: pressed = LOW. A broken wire is NOT detected.
# If the robot says the physical E-stop is pressed when it isn't, the button is
# probably wired NO: change this to "NO".
ESTOP_PIN = 26            # physical pin number (GPIO7); None = no physical button
ESTOP_CONTACT = "NO"       # the team's button is wired normally-open (see above)
ESTOP_POLL = 0.002        # seconds between button checks (its own thread: 500 times a second)
ESTOP_PRESS_SAMPLES = 1   # readings in a row to count as pressed. 1 = the first reading stops
                          # the robot (fastest; a false trigger only stops it, which is safe)
ESTOP_RELEASE_TIME = 0.2  # seconds the button must read released before Reset is allowed

# ================= Mecanum math =================

# Each wheel's share of a turn is proportional to its distance from the
# center (|x| + |y|). Normalized so the farthest wheel gets 1.0.
_k_front = WHEELBASE / 2 + FRONT_TRACK / 2
_k_rear = WHEELBASE / 2 + REAR_TRACK / 2
_k_max = max(_k_front, _k_rear)
ROT_K = {
    "front_left": _k_front / _k_max,
    "front_right": _k_front / _k_max,
    "rear_left": _k_rear / _k_max,
    "rear_right": _k_rear / _k_max,
}


def mecanum_mix(vx, vy, w):
    """Turn a body motion into wheel speeds from -1.0 to 1.0.

    Assumes the standard roller layout (rollers form an X seen from above).
    Any combination works, e.g. forward + turn = driving arc.
    """
    vy *= STRAFE_SCALE                     # slower sideways motion (scissor lift)
    speeds = {
        "front_left":  vx + vy + w * ROT_K["front_left"],
        "front_right": vx - vy - w * ROT_K["front_right"],
        "rear_left":   vx - vy + w * ROT_K["rear_left"],
        "rear_right":  vx + vy - w * ROT_K["rear_right"],
    }
    # Scale down if any wheel would go above 100 %, keeping the ratios
    biggest = max(abs(s) for s in speeds.values())
    if biggest > 1.0:
        speeds = {name: s / biggest for name, s in speeds.items()}
    return speeds


def duties_for(vx, vy, w):
    """Signed duty (%) for every wheel. Positive = wheel forward."""
    if not (vx or vy or w):
        return dict(ZERO)
    speeds = mecanum_mix(vx, vy, w)
    return {
        name: max(-100.0, min(100.0, speeds[name] * SPEED * WHEEL_TRIM[name]))
        for name in WHEELS
    }


def ramp_step(current, target, dt, accel=None, decel=None):
    """Move all wheels toward target together, within ACCEL/DECEL limits.

    All wheels are scaled by the same factor so they arrive at the same time
    and the robot keeps its direction while ramping. Slowing down and
    reversing use DECEL_RATE, speeding up uses ACCEL_RATE.
    """
    factor = 1.0
    for name in WHEELS:
        delta = target[name] - current[name]
        if delta == 0:
            continue
        speeding_up = (current[name] * target[name] >= 0
                       and abs(target[name]) > abs(current[name]))
        rate = (accel or ACCEL_RATE) if speeding_up else (decel or DECEL_RATE)
        factor = min(factor, rate * dt / abs(delta))
    new = {}
    for name in WHEELS:
        value = current[name] + factor * (target[name] - current[name])
        if abs(target[name] - value) < 0.05:
            value = target[name]
        new[name] = value
    return new


def describe(duties, target, source, lift="stopped", estop=False,
             estop_source=None, estop_button="not fitted"):
    """Status dict from what the wheels (and lift) are actually doing right now."""
    s = SPEED or 1.0
    fl, fr, rl, rr = (duties[n] / s for n in WHEELS)
    # Undo the mecanum mix to get the body motion the wheels produce
    vx = (fl + fr + rl + rr) / 4
    vy = (fl - fr - rl + rr) / 4
    w = (fl - fr + rl - rr) / 4
    biggest = max(abs(vx), abs(vy), abs(w))

    def moving(c):                         # ignore small side effects of trim/rounding
        return biggest > 0 and abs(c) > 0.15 * biggest

    fwd = ("forward" if vx > 0 else "backward") if moving(vx) else ""
    side = ("right" if vy > 0 else "left") if moving(vy) else ""
    rotation = ("right" if w > 0 else "left") if moving(w) else "none"
    translation = "-".join(p for p in (fwd, side) if p) or "none"

    if fwd and side:
        move_text = f"diagonal {translation}"
    elif side:
        move_text = f"strafing {side}"
    else:
        move_text = fwd

    if translation == "none" and rotation == "none":
        motion = "stopped"
    elif rotation == "none":
        motion = move_text
    elif translation == "none":
        motion = f"spinning {rotation} in place"
    else:
        motion = f"{move_text} + turning {rotation}"

    if all(duties[n] == 0 for n in WHEELS):
        phase = "stopped"
    elif all(duties[n] == target[n] for n in WHEELS):
        phase = "steady"
    elif all(duties[n] * target[n] >= 0 and abs(target[n]) >= abs(duties[n]) for n in WHEELS):
        phase = "speeding up"
    else:
        phase = "slowing down"

    return {
        "motion": motion,
        "translation": translation,
        "rotation": rotation,
        "phase": phase,
        "lift": lift,
        "estop": estop,
        "estop_source": estop_source,
        "estop_button": estop_button,
        "source": source,
    }


# ================= The robot =================

class MecanumRobot:
    """Owns the wheel and lift drivers and runs the control loop in a background thread.

    drive()/lift()/stop() set what the robot should do; the loop ramps the
    motors there and enforces the lift/base interlock. status() says what it is
    actually doing. Safe to call from any thread.
    """

    def __init__(self):
        self._lock = threading.Lock()
        self._command = (0.0, 0.0, 0.0)
        self._deadline = None
        self._lift_cmd = 0
        self._lift_deadline = None
        self._source = None
        self._estop = False                # emergency stop latched
        self._estop_source = None          # what triggered it, e.g. "web", "physical button"
        self._button_pressed = False       # physical button state (debounced)
        # Serializes every write to the motor drivers, so an emergency stop from
        # another thread can never be overwritten by the control loop
        self._hw_lock = threading.Lock()
        self._closing = False
        self._closed = False
        self._listeners = []
        self._current = dict(ZERO)
        self._lift_duty = 0.0              # signed: + = raising, - = lowering
        self._status = describe(self._current, ZERO, None,
                                estop_button="not fitted" if ESTOP_PIN is None else "released")
        self._pwm = {}
        self._sent = {}
        self._lift_pwm = {}
        self._lift_sent = (0.0, 0.0)
        # Used only by the control thread
        self._still_since = None           # when the base last became fully stopped
        self._lift_run_start = None
        self._lift_locked = False          # LIFT_MAX_RUN reached; wait for release
        self._prev_lift_cmd = 0

        GPIO.setmode(GPIO.BOARD)
        try:
            for name in WHEELS:
                m = MOTORS[name]
                for pin in (m["R_EN"], m["L_EN"], m["R_PWM"], m["L_PWM"]):
                    GPIO.setup(pin, GPIO.OUT)
                    GPIO.output(pin, GPIO.LOW)
                fwd, rev = (m["L_PWM"], m["R_PWM"]) if m["invert"] else (m["R_PWM"], m["L_PWM"])
                self._pwm[name] = {"fwd": GPIO.PWM(fwd, PWM_FREQ), "rev": GPIO.PWM(rev, PWM_FREQ)}
                self._pwm[name]["fwd"].start(0)
                self._pwm[name]["rev"].start(0)
                self._sent[name] = (0.0, 0.0)
            for pin in (LIFT["R_EN"], LIFT["L_EN"], LIFT["R_PWM"], LIFT["L_PWM"]):
                GPIO.setup(pin, GPIO.OUT)
                GPIO.output(pin, GPIO.LOW)
            up_pin = LIFT[LIFT["raise"]]
            down_pin = LIFT["R_PWM"] if up_pin == LIFT["L_PWM"] else LIFT["L_PWM"]
            self._lift_pwm = {"up": GPIO.PWM(up_pin, PWM_FREQ), "down": GPIO.PWM(down_pin, PWM_FREQ)}
            self._lift_pwm["up"].start(0)
            self._lift_pwm["down"].start(0)
            if ESTOP_PIN is not None:
                GPIO.setup(ESTOP_PIN, GPIO.IN, pull_up_down=GPIO.PUD_UP)
                time.sleep(0.01)               # let the pull-up settle
                if self._read_button():        # pressed (or disconnected) at start-up: stay locked
                    self._button_pressed = True
                    self._estop = True
                    self._estop_source = "physical button"
            # Enables high for the whole run: 0 % duty = active brake, never coasting
            for m in list(MOTORS.values()) + [LIFT]:
                GPIO.output(m["R_EN"], GPIO.HIGH)
                GPIO.output(m["L_EN"], GPIO.HIGH)
        except Exception:
            self._release_hardware()
            raise

        self._stop_loop = threading.Event()
        self._thread = threading.Thread(target=self._loop, name="mecanum-control", daemon=True)
        self._thread.start()
        self._button_thread = None
        if ESTOP_PIN is not None:
            # Highest priority: its own fast thread, cuts the motors directly
            self._button_thread = threading.Thread(target=self._watch_button, name="estop-button", daemon=True)
            self._button_thread.start()

    # ---------- commands ----------

    def drive(self, vx, vy, w, source="unknown", timeout=None):
        """Drive with body motion (vx, vy, w), each -1..1. See the module docstring.

        timeout: stop automatically if drive() isn't called again within this
        many seconds (a failsafe for remote control). None = keep going.
        Ignored (base held stopped) while the lift is moving or asked to move.
        """
        clamp = lambda v: max(-1.0, min(1.0, float(v)))
        with self._lock:
            if self._closing or self._estop:
                return
            self._command = (clamp(vx), clamp(vy), clamp(w))
            self._deadline = time.monotonic() + timeout if timeout else None
            self._source = source

    def lift(self, direction, source="unknown", timeout=None):
        """Move the lift: 1 = raise, -1 = lower, 0 = stop.

        If the base is moving, it ramps down to a stop first and the lift
        starts once the base has been still for LIFT_SETTLE seconds.
        timeout works like drive().
        """
        direction = (direction > 0) - (direction < 0)
        with self._lock:
            if self._closing or self._estop:
                return
            self._lift_cmd = direction
            self._lift_deadline = time.monotonic() + timeout if timeout else None
            if direction:
                self._source = source

    def stop(self, source="unknown"):
        """Ramp the base down to a stop and stop the lift; brakes stay on."""
        self.drive(0, 0, 0, source=source)
        self.lift(0, source=source)

    def emergency_stop(self, source="unknown"):
        """Stop the wheels and lift at once (see ESTOP_DECEL_RATE), brakes on.

        Latches: every drive() and lift() command is ignored until
        reset_estop() is called, even if a key is still held.
        """
        with self._lock:
            self._latch_estop(source)
        self._hard_stop()                  # don't wait for the next control-loop cycle

    def _hard_stop(self):
        """Cut motor power right now (0 %, brakes on) from whichever thread calls it."""
        with self._hw_lock:
            if not self._pwm:
                return                     # drivers already released
            if ESTOP_DECEL_RATE is None:
                self._apply(dict(ZERO))
            self._apply_lift(0.0)          # the lift always stops instantly
            with self._lock:
                if ESTOP_DECEL_RATE is None:
                    self._current = dict(ZERO)
                self._lift_duty = 0.0

    def _watch_button(self):
        """Check the physical E-stop every ESTOP_POLL seconds and stop at once."""
        on = 0
        off_since = None
        try:
            while not self._stop_loop.is_set():
                now = time.monotonic()
                if self._read_button():
                    on += 1
                    off_since = None
                else:
                    on = 0
                    if off_since is None:
                        off_since = now
                if on >= ESTOP_PRESS_SAMPLES:
                    with self._lock:
                        new_press = not (self._estop and self._button_pressed)
                        self._button_pressed = True
                        self._latch_estop("physical button")
                    if new_press:
                        self._hard_stop()
                elif off_since is not None and now - off_since >= ESTOP_RELEASE_TIME:
                    with self._lock:
                        self._button_pressed = False   # released; Reset is now allowed
                time.sleep(ESTOP_POLL)
        except Exception as exc:
            # If the button can't be read it can't protect anyone: stop and stay locked
            with self._lock:
                self._button_pressed = True
                self._latch_estop("E-stop button error")
            try:
                self._hard_stop()
            except Exception:
                pass
            print(f"\nEmergency stop button watcher failed ({exc!r}): robot locked.")

    def _latch_estop(self, source):
        # call with self._lock held
        if not self._estop:
            self._estop_source = source
        self._estop = True
        self._command = (0.0, 0.0, 0.0)
        self._deadline = None
        self._lift_cmd = 0
        self._lift_deadline = None
        self._source = source

    def reset_estop(self, source="unknown"):
        """Clear the emergency stop. The robot stays stopped until a new command arrives.

        Returns False (and stays stopped) while the physical button is still
        pressed: release it first.
        """
        with self._lock:
            if self._button_pressed:
                return False
            self._estop = False
            self._estop_source = None
            self._command = (0.0, 0.0, 0.0)
            self._lift_cmd = 0
            self._source = source
            return True

    def estopped(self):
        """True while the emergency stop is latched."""
        with self._lock:
            return self._estop

    def estop_info(self):
        """Current emergency stop state, straight from the latch (no loop delay):
        {"estop": bool, "estop_source": "web"/"physical button"/... or None,
         "estop_button": "pressed"/"released"/"not fitted"}"""
        with self._lock:
            return {
                "estop": self._estop,
                "estop_source": self._estop_source if self._estop else None,
                "estop_button": self._button_text(),
            }

    def _button_text(self):
        if ESTOP_PIN is None:
            return "not fitted"
        return "pressed" if self._button_pressed else "released"

    def _read_button(self):
        """True if the physical button reads pressed (or, for NC, disconnected)."""
        level = GPIO.input(ESTOP_PIN)
        return bool(level) if ESTOP_CONTACT == "NC" else not level

    # ---------- status ----------

    def status(self):
        """What the robot is doing right now, e.g.
        {"motion": "forward + turning right", "translation": "forward",
         "rotation": "right", "phase": "speeding up", "lift": "stopped",
         "estop": false, "estop_source": null, "estop_button": "released",
         "source": "web"}"""
        with self._lock:
            return dict(self._status)

    def wheel_duties(self):
        """Current signed duty (%) of each wheel. Positive = forward."""
        with self._lock:
            return dict(self._current)

    def lift_duty(self):
        """Current signed lift duty (%). Positive = raising."""
        with self._lock:
            return self._lift_duty

    def on_change(self, callback):
        """Call callback(status) from the control thread whenever the status
        changes. Keep callbacks quick; they must not block."""
        with self._lock:
            self._listeners.append(callback)

    # ---------- shutdown ----------

    def close(self):
        """Ramp down, stop the lift, brake for BRAKE_HOLD, then turn the drivers off.
        Safe to call twice."""
        with self._lock:
            if self._closing:
                return
            self._closing = True
            self._command = (0.0, 0.0, 0.0)
            self._deadline = None
            self._lift_cmd = 0
            self._lift_deadline = None
        try:
            # Let the control loop ramp down (keeps the status updating), then brake
            give_up = time.monotonic() + 5.0
            while (self._thread.is_alive() and time.monotonic() < give_up
                   and (any(v != 0 for v in self.wheel_duties().values()) or self.lift_duty() != 0)):
                time.sleep(1 / LOOP_HZ)
            time.sleep(BRAKE_HOLD)
        finally:
            self._stop_loop.set()
            self._thread.join(timeout=1.0)
            if self._button_thread is not None:
                self._button_thread.join(timeout=1.0)
            with self._hw_lock:
                self._release_hardware()
            self._closed = True

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    # ---------- internals ----------

    def _loop(self):
        last = time.monotonic()
        try:
            while not self._stop_loop.is_set():
                time.sleep(1 / LOOP_HZ)
                now = time.monotonic()
                dt = min(now - last, 0.1)
                last = now
                # (The physical E-stop button is watched by its own faster thread.)
                with self._lock:
                    # Failsafes: commands stopped arriving
                    if self._deadline is not None and now > self._deadline:
                        self._command = (0.0, 0.0, 0.0)
                        self._deadline = None
                    if self._lift_deadline is not None and now > self._lift_deadline:
                        self._lift_cmd = 0
                        self._lift_deadline = None
                    command, source, lift_cmd = self._command, self._source, self._lift_cmd
                    estop = self._estop
                    estop_source = self._estop_source if estop else None
                    button_text = self._button_text()
                    current = dict(self._current)
                    lift_duty = self._lift_duty

                # --- Base: held stopped while the lift is wanted or still moving ---
                lift_busy = lift_cmd != 0 or lift_duty != 0
                target = dict(ZERO) if (lift_busy or estop) else duties_for(*command)
                if estop and ESTOP_DECEL_RATE is None:
                    new = dict(ZERO)                         # emergency stop: instant brake
                elif estop:
                    new = ramp_step(current, target, dt, decel=ESTOP_DECEL_RATE)
                else:
                    new = ramp_step(current, target, dt)

                if all(v == 0 for v in new.values()):
                    if self._still_since is None:
                        self._still_since = now
                else:
                    self._still_since = None
                settled = self._still_since is not None and now - self._still_since >= LIFT_SETTLE

                # --- Lift: only once the base has been still for LIFT_SETTLE ---
                if lift_cmd != self._prev_lift_cmd:          # new press or release
                    self._lift_locked = False
                    self._lift_run_start = None
                    self._prev_lift_cmd = lift_cmd
                lift_target = 0.0
                if lift_cmd != 0 and settled and not self._lift_locked:
                    if self._lift_run_start is None:
                        self._lift_run_start = now
                    if LIFT_MAX_RUN and now - self._lift_run_start > LIFT_MAX_RUN:
                        self._lift_locked = True
                    else:
                        lift_target = lift_cmd * LIFT_SPEED
                step = LIFT_RAMP_RATE * dt
                if estop:
                    new_lift = 0.0                           # emergency stop: lift stops instantly
                elif abs(lift_target - lift_duty) <= step:
                    new_lift = lift_target
                else:
                    new_lift = lift_duty + (step if lift_target > lift_duty else -step)

                with self._hw_lock:
                    with self._lock:
                        if self._estop and not estop:  # E-stop arrived while computing: obey it
                            estop = True
                            estop_source = self._estop_source
                            button_text = self._button_text()
                            target = dict(ZERO)
                    if estop:
                        if ESTOP_DECEL_RATE is None:
                            new = dict(ZERO)
                        new_lift = 0.0
                    self._apply(new)
                    self._apply_lift(new_lift)
                    with self._lock:
                        self._current = new
                        self._lift_duty = new_lift

                if new_lift > 0:
                    lift_text = "raising"
                elif new_lift < 0:
                    lift_text = "lowering"
                elif lift_cmd != 0 and self._lift_locked:
                    lift_text = "run limit reached"
                elif lift_cmd != 0:
                    lift_text = "waiting for base to stop"
                else:
                    lift_text = "stopped"
                status = describe(new, target, source, lift_text, estop, estop_source, button_text)

                with self._lock:
                    changed = status != self._status
                    self._status = status
                    listeners = list(self._listeners)
                if changed:
                    for callback in listeners:
                        try:
                            callback(dict(status))
                        except Exception as exc:
                            print(f"\nStatus listener error: {exc!r}")
        except Exception as exc:
            # Never leave the motors running on a crash: brake and ask the program to shut down
            try:
                with self._hw_lock:
                    self._apply(dict(ZERO))
                    self._apply_lift(0.0)
            except Exception:
                pass
            print(f"\nControl loop crashed: {exc!r}")
            os.kill(os.getpid(), signal.SIGTERM)

    def _apply(self, duties):
        for name in WHEELS:
            d = round(duties[name], 1)
            fwd, rev = (d, 0.0) if d >= 0 else (0.0, -d)
            if (fwd, rev) == self._sent[name]:
                continue
            # Always zero the side being turned off first: never drive both
            if fwd == 0:
                self._pwm[name]["fwd"].ChangeDutyCycle(0)
                self._pwm[name]["rev"].ChangeDutyCycle(rev)
            else:
                self._pwm[name]["rev"].ChangeDutyCycle(0)
                self._pwm[name]["fwd"].ChangeDutyCycle(fwd)
            self._sent[name] = (fwd, rev)

    def _apply_lift(self, duty):
        d = round(duty, 1)
        up, down = (d, 0.0) if d >= 0 else (0.0, -d)
        if (up, down) == self._lift_sent:
            return
        if up == 0:
            self._lift_pwm["up"].ChangeDutyCycle(0)
            self._lift_pwm["down"].ChangeDutyCycle(down)
        else:
            self._lift_pwm["down"].ChangeDutyCycle(0)
            self._lift_pwm["up"].ChangeDutyCycle(up)
        self._lift_sent = (up, down)

    def _release_hardware(self):
        for pair in list(self._pwm.values()) + [self._lift_pwm]:
            for p in pair.values():
                try:
                    p.ChangeDutyCycle(0)
                    p.stop()
                except Exception:
                    pass
        self._pwm.clear()                  # avoids the exit error on Pi 5
        self._lift_pwm = {}
        for m in list(MOTORS.values()) + [LIFT]:
            for pin in (m["R_EN"], m["L_EN"]):
                try:
                    GPIO.output(pin, GPIO.LOW)
                except Exception:
                    pass
        try:
            GPIO.cleanup()
        except Exception:
            pass
