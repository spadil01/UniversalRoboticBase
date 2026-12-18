# URB Robot: Project Notes

A record of the setup, wiring, decisions and code built so far (last updated 2026-12-02).
If something breaks or a session is lost, start here.

---

## 1. Hardware

| Part | Details |
|---|---|
| Computer | Raspberry Pi 5, Ubuntu 24.04, kernel `6.8.0-*-raspi` (no `raspi-config`; boot settings are in `/boot/firmware/config.txt`) |
| Motor drivers | 4× BTS7960 / IBT_2 for the wheels, plus 1 more planned for the scissor lift |
| Drive | 4 mecanum wheels |
| Power | 12 V supply, 50 A. Motors are rated above 12 V, so 100 % duty is about half of the motors' rated top speed (safe for the motors). |
| Geometry | Wheelbase (front to rear axle) about 28 cm, front track about 50 cm, rear track about 50.5 cm. The robot is wider than it is long. |
| Scissor lift | Motor-driven, 100 lb maximum payload. **No limit switches yet.** |
| Access | Over SSH from a laptop (no monitor or keyboard on the Pi) |

**Important:** never run the motor scripts without a person present. They drive real hardware on a 50 A supply.

---

## 2. Pin map

The scripts use **physical pin numbers** (`GPIO.setmode(GPIO.BOARD)`).

### Wheels

| Wheel | R_EN | L_EN | R_PWM | L_PWM | Invert |
|---|---|---|---|---|---|
| Front left | GPIO16 → **36** | GPIO6 → **31** | GPIO12 → **32** | GPIO13 → **33** | No |
| Front right | GPIO26 → **37** | GPIO20 → **38** | GPIO19 → **35** | GPIO21 → **40** | **Yes** |
| Rear left | GPIO22 → **15** | GPIO18 → **12** | GPIO17 → **11** | GPIO27 → **13** | No |
| Rear right | GPIO5 → **29** | GPIO23 → **16** | GPIO24 → **18** | GPIO25 → **22** | **Yes** |

- "Invert" was found by testing: both right-side wheels are inverted, which is expected because they're mounted mirrored to the left ones.
- All PWM pins start **low** at boot, so no wheel can move while the Pi boots.
- GPIO5 and GPIO6 normally start high at boot. `gpio=5,6=pd` in `config.txt` pulls them low instead.

### Scissor lift (its own driver, wired)

| Signal | GPIO | Physical pin | Function |
|---|---|---|---|
| R_PWM | GPIO9 | **21** | **Lower** (key `g`) |
| L_PWM | GPIO10 | **19** | **Raise** (key `h`) |
| R_EN | GPIO11 | **23** | |
| L_EN | GPIO4 | **7** | GPIO4 *can* be a clock output, but nothing on this Pi uses it. Don't enable 1-Wire, PPS or clock-output settings without moving this wire. |

The lift is on its own driver with these pins (`LIFT` in `urb_robot.py`, and in `lift_test.py`). Before that, it was temporarily on the front-left wheel driver for the direction test.

### Reserved pins

| GPIO | Physical pin | Reserved for |
|---|---|---|
| GPIO2, GPIO3 | 3, 5 | I2C: an ADS1115 board to read the drivers' current-sense outputs (future) |
| GPIO7 | 26 | **Physical emergency stop button** (in use since 2026-12-15): one side to pin 26, the other to GND (pin 25, next to it). See section 7. |
| GPIO8 | 24 | Free (the e-stop button's old pin). Could take a lift limit switch. |
| GPIO14, GPIO15 | 8, 10 | Serial console is on these pins. **Don't use them for motor PWM**: boot messages would make the motor move. Planned: turn the console off (`enable_uart`/`uart0_console` in `config.txt`; it isn't needed over SSH) to free these for the lift limit switches. |
| GPIO0, GPIO1 | 27, 28 | Reserved for HAT ID boards. Never use. |

### Wiring rules for each IBT_2
- Connect Pi GND to the driver's logic GND (common ground is required).
- Driver VCC: the Pi's 3.3 V (pin 1 or 17) gives the cleanest logic levels. **Never** connect it to the motor supply.
- Leave **R_IS and L_IS unconnected**: they can go above 3.3 V and damage the Pi. Read them later through an ADS1115 with a voltage divider.

---

## 3. Pi configuration (`/boot/firmware/config.txt`)

| Setting | Why |
|---|---|
| `#dtparam=spi=on` | SPI is **off**. Not needed, and it frees GPIO7–11. |
| `dtparam=i2c_arm=on` | I2C is on, for the future ADS1115. GPIO2/3 aren't wired to anything else. |
| `gpio=5,6=pd` | Pulls GPIO5/6 (EN pins) low at boot instead of high. |
| `enable_uart=1`, `dtparam=uart0_console` | Serial console on GPIO14/15. Leave those pins unused. |

To change any of these, edit the file with `sudo` and reboot.

When running `apt upgrade`, if it asks whether to replace a configuration file you changed, **keep your current version**. Afterwards, check that the settings survived:
```bash
grep -E "^gpio=|spi" /boot/firmware/config.txt
```

---

## 4. Software files (`~/Desktop/URB`)

| File | Purpose |
|---|---|
| `urb_robot.py` | **Core.** `MecanumRobot` class: pins, mecanum math, ramps, 50 Hz control loop, status. **All drive settings are here.** |
| `mecanum_web.py` | **Main way to drive.** Browser control (laptop or phone). Uses `MecanumRobot`. |
| `mecanum_movement.py` | Backup: keyboard control in the SSH terminal. Uses `MecanumRobot`. |
| `urb_ros.py` | Publishes the robot status to ROS 2. Started automatically by both control scripts if ROS is sourced. |
| `urb_log.py` | Writes every status change, with a timestamp, to `logs/<date>_<time>_<web or terminal>.log`. Started automatically by both control scripts; works with or without ROS. |
| `lift_test.py` | Standalone lift test: hold `g` to lower, `h` to raise. |
| `mecanum_forward.py` | Old wiring test: all wheels forward then backward at 30 %. Standalone, with its own settings. |
| `move_one_wheel.py` | Old single-wheel test. **Out of date:** it uses pins 3/5/11/13, which are no longer correct. |
| `backup_before_ros/` | Copies of `mecanum_web.py` and `mecanum_movement.py` from before the `MecanumRobot` refactor (they worked). |

Only **one** motor script can run at a time, because they all use the same GPIO.

---

## 5. How to run

### Drive from a browser (recommended)
```bash
cd ~/Desktop/URB
source /opt/ros/jazzy/setup.bash      # optional: also publishes ROS status
python3 mecanum_web.py
```
Open the printed link (`http://<pi-ip>:8000/?key=...`) on a laptop or phone on the same network. The key changes every run.

| Key | Action |
|---|---|
| ↑ / ↓ | Forward / backward |
| ← / → | Spin in place (or an arc, when combined with ↑/↓) |
| `a` / `d` | Strafe left / right |
| `w` / `s` | Lift up / down (the base ramps to a stop first) |
| Space | **EMERGENCY STOP** (same as the red button) |

Keys can be combined: ↑ + `a` drives diagonally, ↑ + → drives in an arc. On a phone, use the on-screen buttons. Ctrl-C in the terminal shuts down.

### Drive from the terminal (backup)
```bash
cd ~/Desktop/URB
python3 mecanum_movement.py
```
It uses the same keys (including `w`/`s` for the lift), plus `q`/`e`/`z`/`c` for diagonals. It can't handle two keys at once, and there's a short delay before it notices a key release.

### Watch the ROS status (second terminal)
```bash
source /opt/ros/jazzy/setup.bash
ros2 topic echo /urb/base/status            # or add: --field data
```

### Lift test
```bash
cd ~/Desktop/URB
python3 lift_test.py     # hold g = lower, h = raise; Space = stop; Ctrl-C = quit
```

### Use the robot from your own Python script
```python
from urb_robot import MecanumRobot
robot = MecanumRobot()
robot.drive(1, 0, 0, source="my_script")   # vx, vy, w each from -1 to 1
robot.lift(1, source="my_script")          # 1 = raise, -1 = lower, 0 = stop
print(robot.status())
robot.close()                              # ramp down, brake, drivers off
```
Directions: `vx` + = forward, `vy` + = **right**, `w` + = turn **right** (clockwise).

---

## 6. Current settings

### `urb_robot.py` (drive)
| Setting | Value | Meaning |
|---|---|---|
| `SPEED` | 80 | Top duty in %. History: 30, 50, 100, 75, 100, 90 (the wheels slipped at 100 % with no weight), 75, now 80. |
| `ACCEL_RATE` | 60 %/s | 0 → 80 % takes 1.33 s |
| `DECEL_RATE` | 100 %/s | Stopping from 80 % takes 0.8 s (1.3 s if the connection drops) |
| `STRAFE_SCALE` | 0.625 | Strafing at 62.5 % of `SPEED`, i.e. **50 %** at `SPEED` 80. Was 0.5, then 0.55; raised for carpet, where the side rollers drag more. If `SPEED` changes, strafing changes with it. |
| `BRAKE_HOLD` | 1.0 s | Brake time before the drivers turn off on exit |
| `WHEELBASE` / `FRONT_TRACK` / `REAR_TRACK` | 28 / 50 / 50.5 cm | Used to split turns between the wheels correctly |
| `WHEEL_TRIM` | all 1.0 | Lower the faster wheels if the robot drifts |
| `PWM_FREQ` / `LOOP_HZ` | 1000 Hz / 50 Hz | |
| `LIFT["raise"]` | `"L_PWM"` | Which lift PWM pin raises. Change to `"R_PWM"` if `w` lowers the lift. |
| `LIFT_SPEED` | 75 % | Lift power (tested at 30 % with `lift_test.py`) |
| `LIFT_RAMP_RATE` | 300 %/s | 0.25 s soft start and stop at 75 % |
| `LIFT_SETTLE` | 0.5 s | The base must be fully stopped this long before the lift moves |
| `LIFT_MAX_RUN` | `None` | No time limit: the lift moves until the key is released (team decision for the prototype). Set a number of seconds to add a limit. |

### `mecanum_web.py`
| Setting | Value | Meaning |
|---|---|---|
| `PORT` | 8000 | |
| `ARC_TURN` | 0.5 | Turn strength when combined with a move (0.5 = gentle arc) |
| `FAILSAFE_TIMEOUT` | 0.5 s | Stop if the browser goes quiet (Wi-Fi drop, tab closed) |
| `TAKEOVER_TIMEOUT` | 2.0 s | Another browser can take over after this much silence |

### `mecanum_movement.py`
| Setting | Value | Meaning |
|---|---|---|
| `FIRST_PRESS_HOLD` | 0.35 s | Release detection right after a key press. The laptop's key-repeat delay is set to its shortest. Raise this if the robot stutters. |
| `REPEAT_HOLD` | 0.2 s | Release detection once key repeats are arriving |
| `COMMAND_TIMEOUT` | 0.5 s | The robot stops if the script freezes |

### `lift_test.py`
| Setting | Value | Meaning |
|---|---|---|
| `MOVE_DUTY` | 30 % | Lift power while a key is held |
| `RAMP_RATE` | 300 %/s | 0.1 s soft start and stop |
| `MAX_RUN` | `None` | No time limit (moves until the key is released) |

---

## 7. How it works and key decisions

### Motion and safety
- **Mecanum math:** standard X roller layout. Strafe right = FL forward, FR backward, RL backward, RR forward. If strafing makes the robot spin instead, the wheels are mounted on the wrong corners.
- **No coasting:** both EN pins stay high while a script runs. 0 % duty means **active brake**. After a script exits, the drivers are off and the wheels turn freely.
- **Ramps** limit current spikes. The size of a spike depends on the **rate** (`ACCEL_RATE`/`DECEL_RATE`), not on `SPEED`. All four wheels ramp together so the robot keeps its direction. A reversal always goes through zero, at the deceleration rate.
- **Only one side of a driver is ever on:** the side being turned off is always set to 0 first.
- **Shutdown:** Ctrl-C, a dropped SSH connection (SIGHUP), being killed (SIGTERM) or a crash of the control loop all ramp down, brake, then turn the drivers off.
- **Web safety:**
  - A random access key on every run, because the Pi is on the university network.
  - Only one browser can drive at a time.
  - **EMERGENCY STOP** (red button or Space on the web page):
    - The wheels and lift stop **at once** (0 % with the brake on, within one 20 ms control cycle).
    - Every command is ignored, even keys still held, until **Reset** is pressed on the page.
    - It works from any browser with the link, even one that isn't driving.
    - `ESTOP_DECEL_RATE` in `urb_robot.py` (default `None` = instant) can soften the wheel stop.
    - The terminal script's Space is still a normal ramped stop. Reset there with `r`.
  - **Physical EMERGENCY STOP button** (GPIO7, pin 26, other side to GND, internal pull-up; it was on pin 24 / GPIO8 until 2026-12-15):
    - It triggers the same latched emergency stop in `mecanum_web.py`, `mecanum_movement.py` and `lift_test.py`. (The old test scripts `mecanum_forward.py` and `move_one_wheel.py` do **not** check it.)
    - `ESTOP_CONTACT = "NO"` in `urb_robot.py`: the button is wired through its **normally-open** contact (pressed = pin 26 to GND = LOW). **A broken or unplugged wire is NOT detected** with this wiring. Rewiring to the normally-closed contact and setting `"NC"` would make a broken wire stop the robot too.
    - **Highest priority:** the button has its own thread that checks it every 2 ms (`ESTOP_POLL`). The first "pressed" reading (`ESTOP_PRESS_SAMPLES = 1`) cuts every motor directly, without waiting for the 50 Hz control loop. A lock makes sure the control loop can never re-apply power afterwards. The web E-STOP uses the same direct path. Tested with fake GPIO: all motors at 0 % on average 1 ms after a press, 2.1 ms at worst, over 20 presses at full speed. (Before this change, detection could take up to about 40 ms.) A false trigger from electrical noise only stops the robot; if that happens often, add a 10 kΩ pull-up from pin 26 to 3.3 V.
    - **Reset is refused while the button is pressed**, and for 0.2 s after it's released.
    - If the button reads pressed at start-up, the robot starts locked and the script prints a warning.
    - Web page: a pulsing red banner at the top says **which** stop was used ("PHYSICAL STOP BUTTON pressed" or "Stop button pressed on the web page"). Reset is disabled while the button is held, and phones vibrate. Terminal scripts show `*** EMERGENCY STOP (physical button) ***`. The log and the ROS status record it too (`estop`, `estop_source`, `estop_button`).
    - **Still recommended:** the button only works while the Pi and the program are running. A second NC contact on the button should also cut motor power in hardware (a relay or contactor rated for the 50 A supply).
  - The browser checks in 10 times a second; the robot stops if that stops for 0.5 s.
  - Switching tabs or windows stops the robot.
- **Why a web page instead of the terminal:** a terminal can't report key releases or several keys at once. A browser can, so it stops instantly and allows diagonals and arcs.

### Tipping
Front to back is the **less stable** direction, since the wheelbase is only 28 cm against a 50 cm track. Hard acceleration and braking with a raised payload are the main risk. Test speeds with the lift down and no payload first, then increase gradually.

### Current draw
- The ramps handle start, stop and reversal spikes.
- The real risk is a **stall** at high duty: pushing against a wall, a stuck wheel, or strafing under load without moving. Four stalled motors can exceed 50 A. The motors' stall current is still unknown; check the motor specs.
- Recommended:
  - A fuse on each driver's power input, plus a main fuse.
  - A 1000–2200 µF (25 V or higher) capacitor across each driver's power input.
  - Thick wires for the 12 V and motor connections.
- Proper fix (future): an ADS1115 over I2C reading R_IS/L_IS, for current limiting and stall detection.
- When the robot slows down, the motors push energy back into the supply. A power supply (unlike a battery) may shut off or see a voltage jump. Gentle deceleration keeps this small. Watch for the supply cutting out when the robot stops with a payload.

---

## 8. ROS 2

- **ROS 2 Jazzy** (`ros-jazzy-ros-base`, plus `ros-dev-tools`) is installed. The communication layer (RMW) is the default, Fast DDS.
- **Status only for now.** The topic is `/urb/base/status`, a `std_msgs/String` containing JSON, published **only when the status changes** (e.g. stopped → forward, speeding up → steady). The topic is latched (transient local), so a listener that joins later still gets the current status straight away:
  ```json
  {"motion": "forward + turning right", "translation": "forward",
   "rotation": "right", "phase": "speeding up", "lift": "stopped", "source": "web"}
  ```
  - `translation`: `none`, `forward`, `backward`, `left`, `right`, `forward-left`, `forward-right`, `backward-left` or `backward-right`
  - `rotation`: `none`, `left` or `right`
  - `phase`: `stopped`, `speeding up`, `steady` or `slowing down`
  - `lift`: `stopped`, `raising`, `lowering`, `waiting for base to stop` or `run limit reached`
  - `estop`: `true` while the emergency stop is latched
  - `estop_source`: what triggered it (`web`, `physical button`, ...) or `null`
  - `estop_button`: `pressed`, `released` or `not fitted`
  - The status reports what the wheels are **actually** doing, worked out from their current duties, not what was commanded.
- **No units** (no encoders). Real speeds were left out on purpose.
- The `/urb/base/...` naming leaves room for an upper body under `/urb/upper/...`.
- **Network:** by default ROS lets machines on the same subnet (here, the university network) see the topics. Before ROS *control* is added, restrict this with `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, or set up a proper network configuration. University Wi-Fi may block discovery between machines; the options then are a discovery server or `rmw_zenoh`.
- Optional: add `source /opt/ros/jazzy/setup.bash` to `~/.bashrc`.

---

## 9. Lift

**Implemented** (in `urb_robot.py`, used by the web and terminal scripts):
- Keys `w` = raise and `s` = lower, hold to move and release to stop. There are on-screen buttons on the web page.
- Asking for the lift while the base is moving makes the base **ramp down** at the normal deceleration rate, then wait until it has been fully stopped for `LIFT_SETTLE` (0.5 s) before the lift starts.
- While the lift is asked to move or is still moving, drive commands are ignored. The base can drive again once the lift has fully stopped.
- Tested with fake GPIO: the wheels and the lift were never powered at the same time.

**Not yet implemented:** blocking the base from driving while the lift is **raised**. The Pi doesn't know the lift's position, because there are no limit switches.

**Decisions so far:**

- Direction: **`g` / R_PWM = lower, `h` / L_PWM = raise.** This assumes the motor wires stay on the same driver output terminals when the lift moves to its own driver.
- **Interlocks (agreed):**
  - The base can drive **only when the lift is fully lowered**.
  - The lift can move **only when the base is stopped**. A lift command while driving makes the base ramp to a stop first, then the lift moves.
- **Lift position without limit switches:** the plan is a running time-based estimate (time up minus time down). It would be cautious about lowering (assume the lift rises at its fastest speed and lowers at its slowest), save the estimate to a file, lock driving after a restart until a "lower fully" is run, and auto-stop at the estimated top.
  - This is acceptable for supervised testing **only**. A **bottom limit switch is strongly recommended** before using it as a safety lock with a payload (GPIO8 / pin 24 is free for it); add a top switch on GPIO15 (pin 10), after turning off the serial console.
- Measurements needed: the time for a full raise and a full lower, both unloaded and with a typical payload.
- Still to find out: **whether the lift holds its position when the driver is off.** If it drifts down, the control design has to change.
- The status will gain a `lift` field (`lowered`, `raised`, `moving up` or `moving down`) and `drive_allowed`.

---

## 10. Open items / next steps

1. Test the full system on the robot: drive, lift, and the interlock.
2. Check whether the lift holds its position when the driver is off.
3. Time a full raise and a full lower (unloaded and loaded).
4. Add the "can't drive while the lift is raised" lock (time-based estimate or limit switch).
5. Add limit switches (bottom on GPIO8 / pin 24, now free; top on GPIO15 / pin 10, after turning off the serial console). Wire the e-stop's second contact to cut motor power in hardware.
6. Get the motor stall-current spec, then add fuses and capacitors.
7. Optional: ADS1115 current sensing over I2C.
8. Later: ROS **control** (subscribe to `/cmd_vel`, convert to the ROS direction convention: y = left, positive turning = counter-clockwise), decide who wins between the web page and ROS, and possibly switch the JSON status to a custom message type.
9. Test at higher `SPEED` in steps, with the lift down and no payload first.
10. Update or delete `move_one_wheel.py` (it has outdated pins).

---

## 11. Conversation history (summary)

1. **Pin remap:** the user rewired the drivers. Pins were converted from GPIO numbers to physical numbers in `mecanum_forward.py`.
2. **I2C concern:** the rear-left EN pins on GPIO2/3 had hard-wired pull-ups and conflicted with I2C. They moved to GPIO22/18, and the front-left R_EN moved to GPIO16 and the rear-right R_EN to GPIO5.
3. **SPI turned off** in `config.txt`. Confirmed that the header SPI devices were gone after a reboot.
4. **`gpio=5,6=pd`** added so those EN pins start low. It can be changed to `pu` or `pn`, or the line removed.
5. **First test** at 30 %: the front right was reversed and set to invert. The other wheels were correct.
6. **`mecanum_movement.py` created:** terminal keyboard control with ramps, braking, strafing, diagonals and geometry. Laptop key-repeat delay set to shortest and `FIRST_PRESS_HOLD` set to 0.35 s.
7. **`mecanum_web.py` created** for instant release detection and multi-key control. It uses only Python's standard library, because no web packages were installed.
8. **Speed:** 30 → 50 → 100 → **75 %**, with the ramp rates kept the same. `STRAFE_SCALE = 0.5` added because of the lift.
9. **Power discussion:** 12 V is fine for the motors. Stall current is the main risk, and fuses, capacitors and an ADS1115 were recommended.
10. **Lift pins planned** (GPIO9/10/11/4). GPIO4's clock function was checked: not in use.
11. **ROS 2 plan:** status only, JSON, no units, lift interlocks agreed, then the lift was set aside to focus on the base.
12. **Refactor:**
    - `urb_robot.py` (`MecanumRobot`) and `urb_ros.py` created. Both control scripts were switched over, and the old versions backed up.
    - Tested with fake GPIO.
    - After the ROS install, `/urb/base/status` was verified with `ros2 topic echo`. A brief mismatch between "stopped" and "slowing down" was fixed.
13. **ROS 2 Jazzy installed** over SSH (in tmux, after `apt upgrade`). Boot settings were confirmed intact.
14. **Lift test:**
    - `lift_test.py` started as one pulse per key press, then changed to hold-to-move with a 1 s safety limit.
    - The lift was temporarily wired to the front-left driver.
    - Result: `g` = lower, `h` = raise.
15. **Lift moved to its own driver** (pins 21/19/23/7) and added to the main scripts:
    - Keys `w`/`s`, hold to move and release to stop.
    - The base ramps to a stop and settles before the lift moves.
    - A 3 s limit per hold, later removed (the team chose no limit for the prototype: the lift moves until the key is released).
    - A `lift` field in the status and ROS topic.
