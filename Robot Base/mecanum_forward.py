import RPi.GPIO as GPIO
import time

GPIO.setmode(GPIO.BOARD)   # physical pin numbers (1-40)

# Sets motor speed in percent (100 = full speed)
speed = 30

# Sets how long to drive each direction (seconds)
run_time = 2

# ---- Motor setup (physical pin numbers, GPIO names in comments) ----
# Set "enabled" to True only for motors that are wired up.
# If a wheel spins backwards, set "invert" to True instead of rewiring.
motors = {
    # front_left:  R_EN GPIO16, L_EN GPIO6,  R_PWM GPIO12, L_PWM GPIO13
    "front_left":  {"enabled": True,  "R_EN": 36, "L_EN": 31, "R_PWM": 32, "L_PWM": 33, "invert": False},
    # front_right: R_EN GPIO26, L_EN GPIO20, R_PWM GPIO19, L_PWM GPIO21 (spun reversed)
    "front_right": {"enabled": True,  "R_EN": 37, "L_EN": 38, "R_PWM": 35, "L_PWM": 40, "invert": True},
    # rear_left:   R_EN GPIO22, L_EN GPIO18, R_PWM GPIO17, L_PWM GPIO27
    "rear_left":   {"enabled": True,  "R_EN": 15, "L_EN": 12, "R_PWM": 11, "L_PWM": 13, "invert": False},
    # rear_right:  R_EN GPIO5,  L_EN GPIO23, R_PWM GPIO24, L_PWM GPIO25 (spun reversed)
    "rear_right":  {"enabled": True,  "R_EN": 29, "L_EN": 16, "R_PWM": 18, "L_PWM": 22, "invert": True},
}

active = {name: m for name, m in motors.items() if m["enabled"]}

# Set the pins as outputs, starting low
for name, m in active.items():
    for pin in (m["R_EN"], m["L_EN"], m["R_PWM"], m["L_PWM"]):
        GPIO.setup(pin, GPIO.OUT)
        GPIO.output(pin, GPIO.LOW)

    # Forward uses R_PWM, unless the motor is inverted
    if m["invert"]:
        m["fwd"] = GPIO.PWM(m["L_PWM"], 1000)
        m["rev"] = GPIO.PWM(m["R_PWM"], 1000)
    else:
        m["fwd"] = GPIO.PWM(m["R_PWM"], 1000)
        m["rev"] = GPIO.PWM(m["L_PWM"], 1000)
    m["fwd"].start(0)
    m["rev"].start(0)


def stop_all():
    for m in active.values():
        m["fwd"].ChangeDutyCycle(0)
        m["rev"].ChangeDutyCycle(0)


def forward_all(duty):
    for m in active.values():
        m["rev"].ChangeDutyCycle(0)      # never drive both sides at once
        m["fwd"].ChangeDutyCycle(duty)


def backward_all(duty):
    for m in active.values():
        m["fwd"].ChangeDutyCycle(0)
        m["rev"].ChangeDutyCycle(duty)


# Try-Except block runs the test until done or keyboard interrupt (CTRL-C)
try:
    if not active:
        print("No motors enabled - set 'enabled' to True for at least one motor")
    else:
        for m in active.values():
            GPIO.output(m["R_EN"], GPIO.HIGH)
            GPIO.output(m["L_EN"], GPIO.HIGH)

        print("Testing:", ", ".join(active), "at", speed, "%")

        print("Forward")
        forward_all(speed)
        time.sleep(run_time)

        print("Stopping")
        stop_all()
        time.sleep(2)                    # let the motors slow down before reversing

        print("Backward")
        backward_all(speed)
        time.sleep(run_time)

        print("Braking")
        stop_all()                       # enables still on = active brake
        time.sleep(1)

        print("Done")

except KeyboardInterrupt:
    print("Stopped by user")

finally:
    # Always turn every motor off and release the pins
    for m in active.values():
        m["fwd"].ChangeDutyCycle(0)
        m["rev"].ChangeDutyCycle(0)
        m["fwd"].stop()
        m["rev"].stop()
        del m["fwd"], m["rev"]           # avoids the exit error on Pi 5
        GPIO.output(m["R_EN"], GPIO.LOW)
        GPIO.output(m["L_EN"], GPIO.LOW)
    GPIO.cleanup()