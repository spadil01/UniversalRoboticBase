import RPi.GPIO as GPIO
import time

GPIO.setmode(GPIO.BOARD)

# Define the physical pins for the BTS7960 motor driver
R_EN = 3     # right enable
L_EN = 5     # left enable
R_PWM = 11   # forward
L_PWM = 13   # backward

# Sets motor speed in percent (100 = full speed, 30 = 30%)
speed = 100

# Sets how long to run each direction (seconds)
run_time = 2

# Set the pins as output
GPIO.setup(R_EN, GPIO.OUT)
GPIO.setup(L_EN, GPIO.OUT)
GPIO.setup(R_PWM, GPIO.OUT)
GPIO.setup(L_PWM, GPIO.OUT)

# Set initial state of pins to low
GPIO.output(R_EN, GPIO.LOW)
GPIO.output(L_EN, GPIO.LOW)
GPIO.output(R_PWM, GPIO.LOW)
GPIO.output(L_PWM, GPIO.LOW)

# Set up PWM on both PWM pins at 1000 Hz, starting at 0% (stopped)
forward_pwm = GPIO.PWM(R_PWM, 1000)
backward_pwm = GPIO.PWM(L_PWM, 1000)
forward_pwm.start(0)
backward_pwm.start(0)

# Try-Except block runs the test until done or keyboard interrupt (CTRL-C)
try:
    # Enable both sides of the driver
    GPIO.output(R_EN, GPIO.HIGH)
    GPIO.output(L_EN, GPIO.HIGH)

    # Forward
    print("Forward")
    backward_pwm.ChangeDutyCycle(0)   # never drive both sides at once
    forward_pwm.ChangeDutyCycle(speed)
    time.sleep(run_time)

    # Stop briefly before reversing
    print("Stopping")
    forward_pwm.ChangeDutyCycle(0)
    time.sleep(2)

    # Backward
    print("Backward")
    forward_pwm.ChangeDutyCycle(0)
    backward_pwm.ChangeDutyCycle(speed)
    time.sleep(run_time)

    print("Done")

except KeyboardInterrupt:
    print("Stopped by user")

finally:
    # Always turn the motor off and release the pins
    forward_pwm.stop()
    backward_pwm.stop()
    del forward_pwm, backward_pwm   # release PWM objects before cleanup
    GPIO.output(R_EN, GPIO.LOW)
    GPIO.output(L_EN, GPIO.LOW)
    GPIO.cleanup()