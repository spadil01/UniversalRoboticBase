"""
Emergency stop button check: shows which pin the button is really on.

Only READS pins (as inputs with the internal pull-up). It drives nothing, so
no motor can move. Stop the robot scripts first (only one program should use
the GPIO at a time).

    python3 button_check.py

Press and release the button a few times: the pin it's wired to changes
between "released" and "PRESSED". Ctrl-C to quit.
"""

import time

import RPi.GPIO as GPIO

from urb_robot import ESTOP_CONTACT, ESTOP_PIN

# Pins to watch (physical numbers): the configured one and the old one
CANDIDATES = {26: "GPIO7", 24: "GPIO8"}


def pressed(level):
    return bool(level) if ESTOP_CONTACT == "NC" else not level


def main():
    GPIO.setmode(GPIO.BOARD)
    for pin in CANDIDATES:
        GPIO.setup(pin, GPIO.IN, pull_up_down=GPIO.PUD_UP)
    time.sleep(0.05)
    print(__doc__)
    print(f"Code is set to: pin {ESTOP_PIN}, contact {ESTOP_CONTACT}. Watching pins "
          + ", ".join(f"{p} ({g})" for p, g in CANDIDATES.items()) + "\n")
    last = {}
    try:
        while True:
            now = {pin: pressed(GPIO.input(pin)) for pin in CANDIDATES}
            if now != last:
                print(time.strftime("%H:%M:%S  ") + "   ".join(
                    f"pin {p}: {'PRESSED ' if v else 'released'}" for p, v in now.items()))
                last = now
            time.sleep(0.01)
    except KeyboardInterrupt:
        pass
    finally:
        GPIO.cleanup()


if __name__ == "__main__":
    main()
