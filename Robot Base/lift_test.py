"""
Scissor lift motor - direction test.

The lift moves ONLY while you hold a key, and stops when you let go:
    g / G   hold to LOWER the lift (drives R_PWM)
    h / H   hold to RAISE the lift (drives L_PWM)
    space   stop
    r       reset after the physical EMERGENCY STOP (release the button first)
    Ctrl-C  quit

Low power (MOVE_DUTY). It moves until the key is released (no time limit
unless MAX_RUN is set).

Watch the lift, not the screen, and stop before it reaches the top or
bottom of its travel (there are no limit switches yet).

Run from a terminal (e.g. the SSH session):
    python3 lift_test.py
"""

import os
import select
import signal
import sys
import termios
import time
import tty

import RPi.GPIO as GPIO

# Physical emergency stop button: same pin and wiring setting as the main scripts
from urb_robot import ESTOP_CONTACT, ESTOP_PIN, ESTOP_PRESS_SAMPLES, ESTOP_RELEASE_TIME

# ================= Pins (physical pin numbers) =================
# The lift's own driver (same pins as LIFT in urb_robot.py).
LIFT = {
    "R_EN": 23,    # GPIO11
    "L_EN": 7,     # GPIO4
    "R_PWM": 21,   # GPIO9  (lowers)
    "L_PWM": 19,   # GPIO10 (raises)
}

# ================= Movement settings =================
MOVE_DUTY = 30         # percent power while a key is held
RAMP_RATE = 300.0      # percent per second (300 = 0.1 s to reach 30 %), softer on current
MAX_RUN = None         # optional seconds of continuous movement before it stops by itself; None = no limit
BRAKE_HOLD = 0.5       # seconds of brake before releasing the driver on exit
PWM_FREQ = 1000        # Hz
LOOP_HZ = 100

# A terminal can't report key releases, only the auto-repeat while a key is
# held, so "released" = repeats stopped arriving (same as mecanum_movement.py).
# A quick tap therefore moves for about FIRST_PRESS_HOLD.
FIRST_PRESS_HOLD = 0.3   # seconds
REPEAT_HOLD = 0.15       # seconds

KEYS = {"g": "G", "G": "G", "h": "H", "H": "H", " ": "stop", "r": "reset", "R": "reset"}


def read_button():
    """True if the physical E-stop reads pressed (or, for NC, disconnected)."""
    level = GPIO.input(ESTOP_PIN)
    return bool(level) if ESTOP_CONTACT == "NC" else not level


def _quit_signal(signum, frame):
    raise KeyboardInterrupt


def safe_print(text, end="\n"):
    try:
        sys.stdout.write(text + end)
        sys.stdout.flush()
    except OSError:
        pass


def main():
    if len(set(LIFT.values())) != 4 or None in LIFT.values():
        print("Set four different lift pins at the top of this file first.")
        return
    if not sys.stdin.isatty():
        print("Run this from a terminal (e.g. your SSH session), not an output panel.")
        return

    signal.signal(signal.SIGHUP, _quit_signal)
    signal.signal(signal.SIGTERM, _quit_signal)

    fd = sys.stdin.fileno()
    old_term = termios.tcgetattr(fd)
    pwm = {}
    GPIO.setmode(GPIO.BOARD)
    try:
        for pin in LIFT.values():
            GPIO.setup(pin, GPIO.OUT)
            GPIO.output(pin, GPIO.LOW)
        pwm["G"] = GPIO.PWM(LIFT["R_PWM"], PWM_FREQ)
        pwm["H"] = GPIO.PWM(LIFT["L_PWM"], PWM_FREQ)
        pwm["G"].start(0)
        pwm["H"].start(0)
        GPIO.output(LIFT["R_EN"], GPIO.HIGH)   # enables high: 0 % = brake, lift held
        GPIO.output(LIFT["L_EN"], GPIO.HIGH)
        if ESTOP_PIN is not None:
            GPIO.setup(ESTOP_PIN, GPIO.IN, pull_up_down=GPIO.PUD_UP)

        tty.setcbreak(fd)
        print(__doc__)
        print(f"Ready. Hold g = lower, h = raise, at {MOVE_DUTY} %.")

        held = None            # "G", "H" or None: the key currently held
        repeated = False
        last_key = 0.0
        run_start = None       # when the current continuous movement started
        estop = False          # physical E-stop latched: nothing moves until r
        btn_pressed = False
        btn_on = 0
        btn_off_since = None
        reset_requested = False
        locked = False         # MAX_RUN reached: wait for the key to be released
        duty = 0.0             # signed: + = G side (lower), - = H side (raise)
        sent = (0.0, 0.0)      # (G, H) duty last sent to the driver
        last = time.monotonic()
        shown = None

        while True:
            ready, _, _ = select.select([fd], [], [], 1 / LOOP_HZ)
            now = time.monotonic()

            if ready:
                data = os.read(fd, 64)
                if not data:               # terminal closed
                    break
                for ch in data.decode(errors="ignore"):
                    key = KEYS.get(ch)
                    if key is None:
                        continue
                    if key == "stop":
                        held = None
                    elif key == "reset":
                        reset_requested = True
                    elif key == held:
                        repeated = True
                        last_key = now
                    else:
                        held = key
                        repeated = False
                        last_key = now
                        locked = False
                        run_start = None

            # Physical emergency stop button (debounced)
            if ESTOP_PIN is not None:
                if read_button():
                    btn_on += 1
                    btn_off_since = None
                else:
                    btn_on = 0
                    btn_off_since = btn_off_since or now
                if btn_on >= ESTOP_PRESS_SAMPLES:
                    btn_pressed = True
                    estop = True
                elif btn_pressed and btn_off_since and now - btn_off_since >= ESTOP_RELEASE_TIME:
                    btn_pressed = False
            if estop:
                if reset_requested and not btn_pressed:
                    estop = False
                held = None                # ignore g/h until reset
            reset_requested = False

            # Key released (no more repeats) -> stop
            hold = REPEAT_HOLD if repeated else FIRST_PRESS_HOLD
            if held is not None and now - last_key > hold:
                held = None
                locked = False

            # Continuous-run limit
            if held is not None and not locked:
                if run_start is None:
                    run_start = now
                elif MAX_RUN and now - run_start > MAX_RUN:
                    locked = True
            if held is None:
                run_start = None

            want = held if (held is not None and not locked) else None
            target = {"G": MOVE_DUTY, "H": -MOVE_DUTY, None: 0.0}[want]

            # Ramp toward the target (through zero when changing direction)
            step = RAMP_RATE * min(now - last, 0.05)
            last = now
            if estop:
                duty = 0.0                 # emergency stop: instant
            elif abs(target - duty) <= step:
                duty = target
            else:
                duty += step if target > duty else -step

            # Never drive both sides: zero the unused one first
            out = (round(max(duty, 0.0), 1), round(max(-duty, 0.0), 1))
            if out != sent:
                if out[0] == 0:
                    pwm["G"].ChangeDutyCycle(0)
                    pwm["H"].ChangeDutyCycle(out[1])
                else:
                    pwm["H"].ChangeDutyCycle(0)
                    pwm["G"].ChangeDutyCycle(out[0])
                sent = out

            if estop:
                text = ("*** EMERGENCY STOP *** release the button, then press r" if btn_pressed
                        else "*** EMERGENCY STOP *** press r to reset")
            elif locked:
                text = f"stopped: {MAX_RUN} s limit - let go and press again"
            elif duty > 0:
                text = "lowering"
            elif duty < 0:
                text = "raising"
            else:
                text = "stopped (brake on)"
            if text != shown:
                safe_print(f"\r{text:<60}", end="")
                shown = text

    except KeyboardInterrupt:
        pass
    finally:
        for sig in (signal.SIGINT, signal.SIGHUP, signal.SIGTERM):
            signal.signal(sig, signal.SIG_IGN)
        try:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_term)
        except termios.error:
            pass
        for p in pwm.values():
            p.ChangeDutyCycle(0)               # brake
        time.sleep(BRAKE_HOLD)
        for p in pwm.values():
            p.stop()
        pwm.clear()                            # avoids the exit error on Pi 5
        for pin in (LIFT["R_EN"], LIFT["L_EN"]):
            try:
                GPIO.output(pin, GPIO.LOW)
            except Exception:
                pass
        GPIO.cleanup()
        safe_print("\nLift motor off.")


if __name__ == "__main__":
    main()
