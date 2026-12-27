# Firmware

ESP-IDF 5.5.1, C++ without exceptions, LVGL 9.6 for text only. One firmware
image; the robot part sits on top of the character firmware and switches
nothing of it off.

## 1. Source map

```
main/
  main.cpp            start-up order
  board.*             pins, LCD, backlight, button, shared I2C bus (with bus recovery)
  gfx2d.*             anti-aliased 2D drawing into the frame buffer
  pip.*               the character: moods, springs, eyes, walk
  scenes.*            the 7 screens + calibration
  ui.*                frame loop, text overlay, console keys, health line
  imu.*               QMI8658: attitude, yaw rate, shake, free fall
  gps.*               u-blox UBX parser, fix state, trail
  camera.*            esp32-camera wrapper: frame hand-over without copies, views
  web/index.html      the phone page (embedded in the image)
  robot/
    robot_config.h    every tunable of the robot in one place
    pca9685.*         PWM extender driver + output-enable gate
    motors.*          backends: simulation / H-bridge / ESC
    battery.*         cell voltage, percent, low / critical
    drive.*           safety + motion control (pure core + 50 Hz task)
    vision.*          free space, image motion, colour target (pure functions + pipeline)
    nav.*             position and heading estimate, go-to controller (pure)
    brain.*           modes and behaviour (pure policy + 20 Hz task), remarks for Pip
    net.*             Wi-Fi access point, web server, API, video
    selftest.*        on-device tests
tools/                serial_run.py, measure.py, webmock/, preview/, idf_env.bat
mech/                 Blender model, STL files, renders
docs/robot/           this documentation
```

"Pure" means: no hardware access, inputs in, results out. Those functions are
what the self-test runs with made-up inputs.

## 2. Tasks

| Task | Core | Priority | Stack | Rate | Job |
|---|---|---|---|---|---|
| `drive` | 0 | 7 | 4096 | 50 Hz | safety chain, ramps, yaw loop, motors, odometry model, battery sampling |
| `imu` | 0 | 6 | 4096 | 100 Hz | sensor read, attitude filter |
| `gps` | 0 | 5 | 4096 | on data | UBX parser |
| `brain` | 0 | 5 | 6144, in PSRAM | 20 Hz | pose, behaviour, commands to `drive`, remarks |
| `httpd` (API, port 80) | 0 | 5 | 6144, in PSRAM | on request | page, JSON, commands, snapshot |
| `camera` | 0 | 4 | 5120 | 20 Hz | newest frame, `vision_process()`, hand-over |
| `httpd` (video, port 81) | 0 | 3 | 6144, in PSRAM | up to 10 Hz | JPEG encoding and sending |
| `selftest` | 0 | 3 | 10240, in PSRAM | on key `t` | |
| `taskLVGL` | 1 | 4 | 9216 | 30 Hz | character, scenes, text, LCD transfer |
| Wi-Fi, TCP/IP, camera driver | 0 | system | | | |

Order of priority is order of importance: stopping the wheels beats sensing,
sensing beats talking to the phone, perception beats video. The display has
core 1 to itself, so the face keeps its frame rate whatever the robot does.

Tasks whose stacks are in PSRAM must not write to flash (NVS): the cache is
off during a flash write and PSRAM with it. Settings are therefore saved from
the UI task only.

## 3. Memory

The ESP32-S3R8 has 8 MB of PSRAM but only about 340 KB of fast internal RAM,
and the 150 KB frame buffer must be internal (drawn at full speed, sent by
DMA). Internal RAM is the scarce resource of this project.

| | Internal RAM | PSRAM |
|---|---|---|
| Static (frame buffer 150 KB, drivers, code kept in RAM) | 259.5 KB of 341.8 KB | - |
| Free heap at run time, idle | about 51 KB | 7.06 MB |
| Lowest free heap seen (self-test with video, or phone connected) | 41-48 KB | - |
| Largest free block | 25 KB | |

What lives in PSRAM: camera frames (4 x 205 KB), text coverage plane (77 KB),
video work buffers (154 + 48 KB), vision history planes, Wi-Fi/TCP buffers,
every `malloc` of 1 KB or more, three task stacks.

Flash: image 1.46 MB in a 4 MB application partition (16 MB chip).

History worth knowing: adding Wi-Fi first left 0 bytes and a boot loop, then
18 KB. What bought the room back (all in `sdkconfig.defaults`, with comments):
general `malloc` into PSRAM, Wi-Fi and FreeRTOS code out of RAM, unused camera
sensor tables removed, flash driver from ROM, stacks in PSRAM. If internal
heap ever drops below about 25 KB, Wi-Fi is the first thing to fail.

## 4. Safety-related behaviour in code

| Rule | Code |
|---|---|
| Motors simulated unless the builder changes one line | `ROBOT_MOTOR_BACKEND` in `robot_config.h` |
| Arming only from a neutral stick, never into a fault | `drive_core_step()` |
| Dead-man 0.4 s | `drive_core_step()`, `DRIVE_CMD_TIMEOUT_MS` |
| Latched faults: emergency stop, tilt over 38 degrees for 0.25 s, free fall, empty battery, driver missing | `drive_core_step()` |
| Driver stops answering: three failed writes cut the outputs | `motors.cpp`, `MOTOR_I2C_FAIL_LIMIT` |
| Hardware gate: PWM outputs enabled only while armed | `pca9685_output_enable()`, GPIO18 |
| A hung task restarts the firmware (5 s), motors off after any restart | task watchdog with panic, `motors_init()` |
| I2C bus held by a device after a reset is cleared before use | `board_i2c_bus()` |
| Autonomous modes need a usable picture and a phone seen within 20 s | `brain_policy()` |
| Self-test refuses to run with a real motor backend | `selftest.cpp` |

Two of these exist because of faults found while testing on the board:

* After a reset in the middle of an IMU read, the IMU kept SDA low and the
  ESP-IDF I2C driver waited for a free bus forever (firmware dead at start).
  Now the bus is clocked free by hand first; the log says
  `I2C bus was held by a device after the reset ... cleared` when it happened.
* Video encoding could keep one core busy for more than 5 s. The video task
  now has the lowest priority of the robot tasks and always sleeps between
  pictures.

## 5. Configuration

Everything about the robot is in `main/robot/robot_config.h`: motor backend
and wiring, wheel size and track, speed and acceleration limits, yaw-loop
gains, fault thresholds, battery thresholds, camera mounting, vision
distances, autonomy speeds, Wi-Fi name and key. Geometry values come from the
CAD model (`mech/check_report.json`); values marked "measure it" or
"calibrate" in the comments are placeholders until the body exists.

Project-wide settings are in `sdkconfig.defaults`. After changing it, delete
`sdkconfig` and rebuild.

## 6. Build, flash, talk

```
build.bat                      build
build.bat -p COM3 flash        build and flash (the port is listed in Device Manager)
build.bat size                 memory summary
python tools/serial_run.py "t" 60        self-test
python tools/serial_run.py "" 12         health line
python tools/measure.py                  frame rate of every screen
```

`build.bat` expects ESP-IDF 5.5.1 at the paths written at its top. Console
keys are listed in `TESTING.md`.

## 7. Measured on the board (this firmware, simulation backend)

| | |
|---|---|
| Display | 30-32 fps on every screen, 28-30 with vision running |
| Camera | 18-20 fps, 320x320 |
| Vision | 12-14 ms per frame |
| Video to the phone | 10 pictures per second at 160x120 (7 ms copy + 42 ms JPEG, 4 KB each); 4.4 per second at 320x240 (30 ms + 160 ms, 5.5 KB each) - both measured over the robot's own network stack, not over the air |
| Self-test | 53 of 53 pass, 28 s |
| Start-up to access point up | 1.4 s |

## 8. Known gaps

* No motor has ever been driven by this firmware. The H-bridge and ESC
  backends compile and have been read through; that is all.
* Battery reading without a cell: on USB the BAT pin floats near 4 V through
  the charger, which reads as "cell present". Not distinguishable in software.
* Waypoints are kept in RAM only.
* The tilt reference is the attitude at arming. A robot armed while lying on
  its side accepts that as "level".
* Without an IMU the robot still drives (no tilt cut-off, no yaw loop). It
  says so in the state (`imu=0` in the health line), it does not refuse.
* The Python preview in `tools/preview` still draws six screens; the Robot
  screen was not added to it.
* The browser test (`tools/webmock`) was last run before the "Sharp video"
  switch and the three new table cells were added to the page; those were
  only syntax-checked. Loading the new page on a phone is still open.
