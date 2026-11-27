# dot

**A 3D printed, 12-servo quadruped robot for locomotion experiments.**

dot is my build of [Yertle](https://github.com/Jerome-Graves/yertle), the open-source quadruped
designed by [Jerome Graves](https://github.com/Jerome-Graves). The frame, legs and parts list are
Yertle's. I have reworked the software: a safer bring-up path for the firmware, a rebuilt control
app, a new walking gait, and a simulator that runs the same leg maths as the robot.

![The original Yertle robot walking](https://user-images.githubusercontent.com/12387040/159661633-2cda4357-3ed2-483c-bc63-b13c3e34d269.gif)

*The original Yertle robot, by Jerome Graves.*

---

## Build progress

- [x] Parts 3D printed
- [x] Frame and legs assembled
- [x] Firmware: serial bring-up console, compiles for the ESP32
- [x] Control app, trot gait and simulator
- [ ] Electronics wired (ESP32, PCA9685 servo driver, MPU9250 IMU, power)
- [ ] Servos zeroed for this build
- [ ] First steps on the real robot
- [ ] WiFi control
- [ ] Balance tuning

---

## How it works

The PC is the brain and the robot follows. The control app generates the walk, the body pose and
the balance correction, and streams foot positions to the robot over USB serial or WiFi, many
times a second. The ESP32 turns each foot position into three joint angles per leg and drives the
twelve servos through a PCA9685 board.

| part | what it does |
|---|---|
| ESP32 | runs the firmware: joint maths, limits, servo output, IMU |
| PCA9685 | 16-channel servo driver on I2C |
| MPU9250 | 9-axis IMU for roll and pitch |
| 12 × 35 kg servos | 3 per leg: shoulder, femur, tibia |
| 2S LiPo + 6 V BEC | power for the servos |
| PC with Python | the control app and simulator |

Full parts list, print settings and assembly: [Design/README.md](Design/README.md).

---

## Quick start

### Try it in the simulator (no robot needed)

```bash
cd Software/YertleUI
python3 -m pip install -r requirements.txt
python3 YertleUI.py
```

Click **Start simulator**, open the **Drive** tab and hold **W** to walk. **A/D** turn, **Q/E**
step sideways, **Space** stands still, **Esc** is STOP.

On macOS use the python.org Python (`python3`). Homebrew's Python does not include Tk, which the
app needs.

### Flash the firmware

```bash
arduino-cli compile --fqbn esp32:esp32:esp32 Software/ESP32/firmware
arduino-cli upload  --fqbn esp32:esp32:esp32 -p /dev/cu.usbserial-XXXX Software/ESP32/firmware
```

Needs the `esp32` board core and the `FaBo PWM PCA9685` and `MPU9250` (hideakitai) libraries.
Then follow the [bring-up guide](Software/README.md#bring-up-over-serial): check the I2C bus, zero
each servo with the legs off, and only then attach the legs.

### Run the tests

```bash
cd Software/YertleUI
python3 -m unittest -v test_kinematics
```

---

## What I changed from Yertle

**Firmware**
- A serial command console for bring-up: status, I2C scan, drive one servo channel, read PWM,
  servos off, and more (type `?`)
- Servos stay unpowered at boot, and every pulse is clamped to a safe range
- WiFi is optional and never blocks the robot; all per-build settings (WiFi, servo offsets) are
  in one file, `yertle config.h`

**Control app**
- Tabbed window with a status bar, a STOP button, keyboard driving and a console
- Output to the robot starts paused, so nothing moves until you say so
- All window updates happen on one thread, which ended the freezes and crashes

**Walking**
- A trot gait: diagonal legs move together, the lifted foot swings forward in an arc and the
  planted foot pushes back at a steady speed
- Smooth start and stop, side-stepping and turning on the spot

**Simulator**
- Uses a Python port of the firmware's leg maths and joint limits, so it moves the way the robot
  is told to; tests check each simulated foot lands where it should
- Runs in its own process, which makes it work on macOS

Source files keep their original `yertle` names so the history stays easy to follow.

---

## Repository layout

| folder | contents |
|---|---|
| [Design](Design/README.md) | STL files, bill of materials, assembly (original Yertle design) |
| [Software/ESP32/firmware](Software/README.md#firmware) | ESP32 firmware (Arduino) |
| [Software/YertleUI](Software/README.md#control-software) | control app, gait, kinematics, simulator, tests |
| [Simulation](Simulation/README.md) | URDF model of the robot |

---

## Credits

- **[Yertle](https://github.com/Jerome-Graves/yertle) by Jerome Graves.** The robot design, 3D
  printed parts, URDF model and the original firmware and control software. dot is a fork of it.
- Contributions to the original repository by Aurther-Nadeem.
- Yertle builds on [Kangal](https://grabcad.com/library/diy-quadruped-robot-1),
  [SpotMicro](https://spotmicroai.readthedocs.io/en/latest/) and
  [Open Quadruped](https://github.com/adham-elarabawy/open-quadruped).

## License

MIT. See [LICENSE](LICENSE), which keeps the original Yertle copyright notice.
