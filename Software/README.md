# dot - Software

> **dot** is based on [Yertle](https://github.com/Jerome-Graves/yertle) by [Jerome Graves](https://github.com/Jerome-Graves), used under the MIT License.
<p>
<img src="https://img.shields.io/badge/c++-%2300599C.svg?style=for-the-badge&logo=c%2B%2B&logoColor=white" /> 
<img src="https://img.shields.io/badge/ros2-%230A0FF9.svg?style=for-the-badge&logo=ros&logoColor=white" /> 
<img src="https://img.shields.io/badge/opencv-%23white.svg?style=for-the-badge&logo=opencv&logoColor=white" /> 
<img src="https://img.shields.io/badge/ubuntu 20.04-%23550055.svg?style=for-the-badge&logo=ubuntu&logoColor=white" /></p>

<img  style=" display: block;margin-left: auto;margin-right: auto;width:400px;border: 5px solid grey;border-radius:20%;
" src="https://user-images.githubusercontent.com/12387040/177196016-99242a4f-4778-4c39-b6a1-576d3acc98ad.png">
# Table of Contents 
<p  style=" display: block;margin-left: auto;margin-right: auto;text-align:center;">
<a href="#wifi">WiFi</a><br>
<a href="#Robot Firmware">Firmware</a><br>
<a href="#bring-up-over-serial">Bring-up over serial</a><br>
<a href="#Control Software">Control Software</a><br>
<a href="#ros">ROS</a><br>

</p>


- - -
<br><br>
There are 2 options for controlling the robot. You can run The python GUI script from a remote device and connect to the robot via WiFi (recommended) or use a remote desktop application to run the script from the RPi.
<br><br>

# WiFi

There are a few references to IP addresses in the code. You will have to modify them in the python and the .ino file.  I am working on making this easier.
<br><br>
WiFi is **off by default** so the robot can be brought up over USB alone. Everything
network-related lives in <b>ESP32/firmware/yertle config.h</b>:

```c
#define YERTLE_ENABLE_WIFI   0          // 1 to also listen for UDP
#define YERTLE_WIFI_SSID     "dog-net"
#define YERTLE_WIFI_PASSWORD "dognet123"
#define YERTLE_ROBOT_IP      10, 0, 0, 88   // this ESP32
#define YERTLE_HOST_IP       10, 0, 0, 13   // the PC running YertleUI
```

Set `YERTLE_ENABLE_WIFI` to 1 once serial works. The connection is made in the
background and retried if it drops - the robot never waits for it, so serial stays
usable whether or not the access point is up.
<br><br>

</p>

- - -

<br>

# Firmware
This was written in <b>C++</b> using the <b>Arduino IDE</b>. It uses <b>FreeRtos</b> to separate tasks to different cores of the ESP32.
One task deals with WiFi and serial communication, while the other deals with I2C communication and inverse kinematics calculations. [Link](ESP32/firmware/firmware.ino)

- - -

<br>

# Bring-up over serial

Do this before the legs go on. Nothing here needs WiFi.

### 1. Flash

Open `ESP32/firmware/firmware.ino` in the Arduino IDE (board: **ESP32 Dev Module**), or
from the command line:

```
arduino-cli compile --fqbn esp32:esp32:esp32 Software/ESP32/firmware
arduino-cli upload  --fqbn esp32:esp32:esp32 -p /dev/cu.usbserial-XXXX Software/ESP32/firmware
```

Requires the `esp32` core plus the `FaBo_PWM_PCA9685` and `MPU9250` libraries.

### 2. Open a console

115200 baud, newline line-ending. Any terminal works - the Arduino Serial Monitor,
`screen /dev/cu.usbserial-XXXX 115200`, or the terminal pane in YertleUI.

You should see a banner and a status dump within a second of reset. If the banner
never appears, the board is not running - it is not a comms problem.

### 3. Check the hardware

| command | what it does |
|---|---|
| `?` | list every command |
| `v` | status: PCA9685, IMU, WiFi, current angles, uptime |
| `w` | scan the I2C bus |

`w` should report **0x40** (the PCA9685) and **0x68** (the MPU9250). If 0x40 is missing,
stop and fix the wiring - SDA/SCL, a common ground, and the servo driver's own logic
supply. Nothing else will work until it answers.

### 4. Zero the servos

**The offsets in `yertle config.h` are measured on dot and will not suit another
build.** Zero one servo at a time, with every other channel off and the robot propped
up so the feet hang free. Check every horn has its centre screw first - a horn without
one slips on the spline and the zero wanders.

The board boots with every channel unpowered (`YERTLE_START_IN_DEFAULT_POSE 0`), so
nothing moves until you ask it to.

For each of the twelve channels:

1. Command the centre: `s <channel> 1200`. 1200 counts is what an angle of 0 deg
   maps to, in both servo directions.
2. Nudge until the joint sits at its zero: `s <channel> 1240`, `s <channel> 1180`, and
   so on (about 9 counts per degree). The zeros are:
   - **shoulder (theta1):** leg hanging straight down, seen from the front
   - **femur (theta2):** upper leg straight down, seen from the side
   - **tibia (theta3):** lower leg horizontal, pointing to the front end. The knee
     linkage cannot straighten the leg fully, so this is the reference to use.
3. Note the value. The offset for that joint is **that value minus 1200**. If it is
   more than about 150 counts from 1200, refit the horn a spline tooth or two closer
   instead - otherwise the joint runs out of travel.

If a servo hums without moving, it is pushing against a stop: send `s <channel> 0`
straight away.

Channel map:

| joint | lf | rf | lb | rb |
|---|---|---|---|---|
| theta1 (shoulder) | 15 | 14 | 13 | 12 |
| theta2 (femur)    | 11 | 10 |  9 |  8 |
| theta3 (tibia)    |  7 |  6 |  5 |  4 |

Write the twelve results into `YERTLE_OFFSET_*` in `yertle config.h` and reflash. Then
`d` should square all twelve joints up at once. `p` prints the live PWM of every
channel, and `k` cuts all pulses if something looks wrong.

Then check the directions before anything else: `a 0 -55 35 0 -55 35 0 -55 35 0 -55 35`
is the standing shape - every upper leg angled back, every lower leg forward, each foot
roughly under its shoulder. If every joint goes the wrong way, flip
`YERTLE_SERVO_REVERSE` (servo brands disagree on direction; dot's MG996R need 1).

> Pulse widths are always in "counts at 200 Hz": one count is about 1.22 us, so 1200
> counts is a ~1.46 ms pulse and the 250..2150 clamp is roughly 0.30..2.62 ms. The
> PCA9685 itself runs at `YERTLE_PWM_HZ` (50 Hz on dot - MG996R shake at 200 Hz).

### 5. Then the legs

Only after `d` looks right on a bare frame. Bolt the legs on, keep the robot held off
the ground, and try `f` / the YertleUI foot-position sliders before letting it take its
own weight.

### 6. Then WiFi

Set `YERTLE_ENABLE_WIFI` to 1, reflash, and watch for the `[comms] WiFi up` line. The
robot only sends UDP telemetry once it is actually connected.


- - -

<br>

# Control Software
YertleUI is the robot's brain. It generates the walk, the body pose and the balance
correction, and streams foot positions (`f` commands) to the ESP32 over USB serial or
WiFi. A PyBullet simulator runs the exact same leg maths, so you can try everything
before the real legs move.

```
cd Software/YertleUI
python3 -m pip install -r requirements.txt
python3 YertleUI.py
```

### Top bar
| control | what it does |
|---|---|
| Serial ▾ / ↻ / Connect | pick the ESP32's USB port and connect |
| Start simulator | opens the 3D digital twin in its own window |
| Send to robot | **off at start.** Nothing goes to the robot until you tick it. The simulator always follows the controls, so you can preview first |
| STOP (Esc) | halts walking, cuts every servo (`k`) and pauses robot output |

### Tabs
| tab | use it to |
|---|---|
| Drive | walk: hold the pad buttons or use **W/S** forward/back, **A/D** turn, **Q/E** side-step, **Space** stand. Gait sliders set step height, stride, turn and step rate |
| Body | shift and tilt the body; applied live, also while walking |
| Balance | PID that tilts the body against the IMU's roll and pitch (uses the simulator's IMU when it is running) |
| Feet | place each foot directly (cm from its shoulder) |
| Servos | set joint angles directly, read PWM, default pose, servos off |
| IMU | calibrate, and re-send the saved calibration after every robot restart |
| Console | the log, plus a box for any firmware command (`v`, `w`, `s 15 1200`, ...) |

Walking runs on the Drive, Body, Balance, IMU and Console tabs. The Feet and Servos
tabs pause it and send only when you move a slider, so switching tabs never makes the
robot jump. Gait settings, balance gains and the IMU calibration are kept in
`config.ini`.

### Code layout
| file | contents |
|---|---|
| `YertleUI.py` | the window and the 50 Hz control loop (all on the Tk main thread) |
| `kinematics.py` | Python port of the firmware IK and joint limits, body-pose maths |
| `gait.py` | trot gait: diagonal pairs, arced swing, constant-speed stance, turning |
| `links.py` | serial, WiFi (UDP) and simulator connections, each with its own reader thread |
| `sim_process.py` | the PyBullet simulator, run as a separate process (needed on macOS) |
| `test_kinematics.py` | `python3 -m unittest -v test_kinematics` - IK, gait and simulator tests |

If you change the IK or joint limits in the firmware, change `kinematics.py` to match.
The tests check that the simulator puts each foot exactly where it is told to.

## Zeroing servos
Use the **Console** tab: `s <channel> 1200` and nudge the value, as described in
<a href="#bring-up-over-serial">Bring-up over serial</a>. **Servos → Read PWM** prints the
live values.

- - -
<br>

# ROS
(python)
(todo)
- - -

<br>