"""
Mecanum drive - keyboard control over the terminal (works over SSH).

Hold a key to move, let go to stop:
    Up / Down arrows      forward / backward
    Left / Right arrows   spin left / right in place (zero turn radius)
    a / d                 strafe left / right
    q / e                 diagonal forward-left / forward-right
    z / c                 diagonal backward-left / backward-right
    w / s                 lift up / down (the base ramps to a stop first)
    space                 stop
    r                     reset after an EMERGENCY STOP (physical button on pin 26
                          or the web page); the physical button must be released first
    Ctrl-C                quit (ramps down, brakes, then exits)

Run it from a real terminal (e.g. the SSH terminal), not an output panel:
    python3 mecanum_movement.py
For ROS 2 status as well, first run: source /opt/ros/jazzy/setup.bash

Speed, ramps, trim and pins are in urb_robot.py.
"""

import os
import select
import signal
import sys
import termios
import time
import tty

from urb_robot import LOOP_HZ, SPEED, MecanumRobot
from urb_log import start_status_log
from urb_ros import start_ros_status

# ================= Keyboard =================

# A terminal can't report key releases, only the auto-repeat while a key is
# held. So a key counts as "held" until its repeats stop arriving.
# The first repeat comes after the laptop's key-repeat delay (set to shortest,
# ~0.25 s), later ones come quickly, so the timeout is longer right after the
# first press. If the robot stutters right after pressing a key, raise this.
FIRST_PRESS_HOLD = 0.35  # seconds
REPEAT_HOLD = 0.2        # seconds

# If this script freezes, the robot stops after this long
COMMAND_TIMEOUT = 0.5    # seconds

KEYMAP = {
    b"\x1b[A": "forward",  b"\x1bOA": "forward",
    b"\x1b[B": "backward", b"\x1bOB": "backward",
    b"\x1b[D": "turn_left", b"\x1bOD": "turn_left",
    b"\x1b[C": "turn_right", b"\x1bOC": "turn_right",
    b"a": "strafe_left",  b"A": "strafe_left",
    b"d": "strafe_right", b"D": "strafe_right",
    b"q": "diag_fwd_left",  b"Q": "diag_fwd_left",
    b"e": "diag_fwd_right", b"E": "diag_fwd_right",
    b"z": "diag_back_left",  b"Z": "diag_back_left",
    b"c": "diag_back_right", b"C": "diag_back_right",
    b"w": "lift_up",   b"W": "lift_up",
    b"s": "lift_down", b"S": "lift_down",
    b" ": "stop",
    b"r": "reset", b"R": "reset",
}

# Each motion as (vx, vy, w), see urb_robot.py for the directions
MOTIONS = {
    "forward":         (1, 0, 0),
    "backward":        (-1, 0, 0),
    "turn_left":       (0, 0, -1),
    "turn_right":      (0, 0, 1),
    "strafe_left":     (0, -1, 0),
    "strafe_right":    (0, 1, 0),
    "diag_fwd_left":   (1, -1, 0),
    "diag_fwd_right":  (1, 1, 0),
    "diag_back_left":  (-1, -1, 0),
    "diag_back_right": (-1, 1, 0),
}

# Lift keys: 1 = raise, -1 = lower
LIFT_ACTIONS = {"lift_up": 1, "lift_down": -1}


def parse_keys(data):
    """Split raw terminal bytes into motion names (unknown keys ignored)."""
    keys = []
    i = 0
    while i < len(data):
        if data[i:i + 1] == b"\x1b":
            seq = data[i:i + 3]
            if seq in KEYMAP:
                keys.append(KEYMAP[seq])
                i += 3
                continue
            # Unknown escape sequence (F-keys, Home, ...): skip all of it
            i += 1
            if data[i:i + 1] in (b"[", b"O"):
                i += 1
                while i < len(data) and not 0x40 <= data[i] <= 0x7E:
                    i += 1
                i += 1                     # final byte of the sequence
            continue
        ch = data[i:i + 1]
        if ch in KEYMAP:
            keys.append(KEYMAP[ch])
        i += 1
    return keys


def _quit_signal(signum, frame):
    raise KeyboardInterrupt


def safe_print(text, end="\n"):
    # The terminal may be gone (e.g. SSH dropped); never let printing stop the shutdown
    try:
        sys.stdout.write(text + end)
        sys.stdout.flush()
    except OSError:
        pass


def main():
    if not sys.stdin.isatty():
        print("Run this from a terminal (e.g. your SSH session), not an output panel.")
        return

    # If the SSH connection drops or the process is killed, still ramp down and brake
    signal.signal(signal.SIGHUP, _quit_signal)
    signal.signal(signal.SIGTERM, _quit_signal)

    fd = sys.stdin.fileno()
    old_term = termios.tcgetattr(fd)
    robot = None
    ros = None
    log = None
    try:
        robot = MecanumRobot()
        log = start_status_log(robot, "terminal", f"(speed {SPEED} %)")
        ros = start_ros_status(robot)
        tty.setcbreak(fd)                  # read keys instantly, no echo; Ctrl-C still works
        print(__doc__)
        print(f"Ready. Speed {SPEED} %.")
        if robot.estopped():
            print("Physical EMERGENCY STOP reads PRESSED: robot locked. If the button isn't pressed,\n"
                  "check its wiring (pin 26 to GND) and ESTOP_CONTACT (\"NC\" or \"NO\") in urb_robot.py.")

        motion = None
        repeated = False
        last_key = 0.0
        shown = None

        while True:
            ready, _, _ = select.select([fd], [], [], 1 / LOOP_HZ)
            now = time.monotonic()

            if ready:
                data = os.read(fd, 64)
                if not data:               # terminal closed
                    break
                for key in parse_keys(data):
                    if key == "stop":
                        motion = None
                    elif key == "reset":
                        motion = None
                        if robot.estopped() and not robot.reset_estop(source="terminal"):
                            safe_print("\nCan't reset: the physical E-stop button is still pressed.")
                        shown = None           # redraw the status line
                    elif key == motion:
                        repeated = True
                        last_key = now
                    else:
                        motion = key
                        repeated = False
                        last_key = now

            # Key released (no more repeats) -> stop
            hold = REPEAT_HOLD if repeated else FIRST_PRESS_HOLD
            if motion is not None and now - last_key > hold:
                motion = None

            vx, vy, w = MOTIONS.get(motion, (0, 0, 0))
            robot.drive(vx, vy, w, source="terminal", timeout=COMMAND_TIMEOUT)
            robot.lift(LIFT_ACTIONS.get(motion, 0), source="terminal", timeout=COMMAND_TIMEOUT)

            status = robot.status()
            status.update(robot.estop_info())
            if status["estop"]:
                held_down = status["estop_button"] == "pressed"
                text = (f"*** EMERGENCY STOP ({status['estop_source']}) *** "
                        + ("release the button, then press r" if held_down else "press r to reset"))
            else:
                text = f"{status['motion']} ({status['phase']}) | lift: {status['lift']}"
            if text != shown:
                safe_print(f"\r{text:<75}", end="")
                shown = text

    except KeyboardInterrupt:
        pass
    finally:
        # Don't let a second Ctrl-C (or a dropped SSH) cut the stop sequence short
        for sig in (signal.SIGINT, signal.SIGHUP, signal.SIGTERM):
            signal.signal(sig, signal.SIG_IGN)
        try:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_term)
        except termios.error:
            pass
        if robot is not None:
            safe_print("\nStopping...")
            robot.close()                  # ramp down, brake, drivers off
            safe_print("Motors off.")
        if log is not None:
            log.close()                    # after robot.close(), so the final stop is logged
            safe_print(f"Status log saved: {log.path}")
        if ros is not None:
            ros.close()


if __name__ == "__main__":
    main()
