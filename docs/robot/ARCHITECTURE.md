# Pip rover — system architecture

Pip started as an animated character on a 2" LCD. This document describes how
the same firmware becomes the head and brain of a small vision-driven robot,
without replacing what already worked.

## 1. The robot in one picture

```
                        phone browser (no app, no internet)
                                   |  Wi-Fi, robot is the access point
                                   v
 +---------------------------------------------------------------------+
 |  Waveshare ESP32-S3-LCD-2  (head + brain)                            |
 |                                                                     |
 |   net      web app, JSON API, MJPEG video                            |
 |    |                                                                |
 |   brain    modes: idle / manual / explore / follow / waypoints       |
 |    |  ^    obstacle arbitration, recovery, hints for the face        |
 |    |  |                                                             |
 |    |  +--- vision   free space, image motion, colour target  <- camera (OV5640, looks forward)
 |    |  +--- nav      position + heading estimate, go-to       <- GPS (u-blox M10, UART)
 |    |  +--- imu      attitude, yaw rate, shake, free fall     <- QMI8658 (I2C)
 |    v                                                                |
 |   drive    dead-man, arming, faults, ramps, yaw-rate loop, mixer    |
 |    |                                                                |
 |   motors   SIM | H-bridge | ESC backend                              |
 |    |                                                                |
 |   ui + pip + scenes + gfx2d   the character on the LCD (looks back/up)|
 +----|----------------------------------------------------------------+
      |  I2C (SDA 48 / SCL 47)
      v
   PCA9685 PWM extender --> DRV8833 --> two N20 gear motors (differential drive)
      ^ output enable, GPIO18: wheels can only turn while the firmware holds this line
```

One microcontroller does everything. A second processor is not needed for
version 1 and the interfaces are cut so that one can be added later
(section 7).

## 2. Decisions and why

| Topic | Decision | Reason |
|---|---|---|
| Layout | Differential drive, 2 wheels + skids | turns on the spot, two motors, smallest |
| Motors | N20 gear motors on one Li-ion cell | drone motors cannot run slowly; see `DRIVETRAIN_AND_POWER.md` |
| Motor signals | through the PCA9685 on I2C | the camera leaves one free GPIO on the header |
| The one free GPIO | hardware cut-off for the motor outputs | the PWM chip keeps its last value when the ESP32 crashes; see `HARDWARE.md` |
| Wheel feedback | none in v1 (gyro + camera + GPS instead) | no pins without giving something up; encoders are the next step |
| Battery | 1S 18650 on the board's own BAT input | charger, regulator and gauge are already on the board |
| Phone link | Wi-Fi access point + web page | no app, works on any phone, carries video; BLE cannot |
| Perception | camera first, classical vision on the ESP32-S3 | measured 13 ms per frame at 18-20 fps; what does not fit is listed in `VISION.md` |
| Face direction | LCD faces rear/up, camera faces forward | the camera is soldered to the back of the LCD board |
| Safety default | motor backend = simulation | nothing can move until the builder changes one line on purpose |

### Wi-Fi or BLE?

| | Wi-Fi access point + HTTP | BLE |
|---|---|---|
| Phone side | any browser | needs an app (Web Bluetooth is missing on iPhone) |
| Video | yes (MJPEG) | no |
| Latency | 10-30 ms on a local link | 10-50 ms |
| Range indoors | 20-40 m | 10-20 m |
| Power | about 100 mA more | a few mA |
| Internet needed | no | no |

Wi-Fi wins because of the browser and the video. The cost is power and
internal RAM; both are budgeted (see `FIRMWARE.md`, memory).

## 3. Tasks and data flow

| Task | Core | Rate | Job |
|---|---|---|---|
| `imu` | 0 | 100 Hz | QMI8658, attitude filter, yaw rate, shake |
| `gps` | 0 | event | UBX parser, fix state, trip |
| `camera` | 0 | 20 Hz | newest frame only, run `vision_process()` on it, hand it on |
| `drive` | 0 | 50 Hz | safety + motion control, motors, odometry |
| `brain` | 0 | 20 Hz | behaviour, pose, talks to `drive` |
| `httpd` x2 | 0 | event | phone API (above the camera in priority), video stream (below it) |
| `taskLVGL` | 1 | 33 Hz | character animation, stage rendering, LCD |

Shared state is passed as small structs copied under a mutex (`imu_get`,
`gps_get`, `vision_get`, `drive_get`, `brain_get`). No task blocks another on
I/O. The LCD keeps its own core, so the face stays at about 30 fps whatever
the robot is doing. Priorities, stacks and the memory budget: `FIRMWARE.md`.

## 4. Safety chain (in the order it acts)

1. **Motor backend** is `sim` unless changed in `robot_config.h`.
   With a real backend, the PWM chip's outputs are gated by GPIO18 and only
   enabled while armed; reset, crash or flashing leave them off.
2. **Arming**: the motors only switch on by an explicit request, from a
   neutral stick, with no fault present.
3. **Dead-man**: a drive command older than 0.4 s counts as "stop". The phone
   must keep talking.
4. **Emergency stop**: the red button in the web app, a long press of the
   robot's own button on the Robot screen, or console key `x`. Latches until
   the motors are switched off and on again.
5. **Tipped / picked up**: more than 38 degrees away from the attitude at
   arming for 0.25 s, or free fall, cuts the motors. (The reference is taken
   at arming, so switch the motors on with the robot standing on its wheels.)
6. **Battery**: below 3.25 V the motors disarm.
   **Driver lost**: three failed I2C writes in a row cut the outputs.
   **Hung firmware**: the watchdog restarts it after 5 s; motors are off
   after every restart.
7. **Autonomous modes** additionally need: usable camera picture, a phone seen
   within the last 20 s, and they stop at whatever the camera calls blocked.
8. **Speed**: full scale is about 0.4 m/s with the planned motors; the web app's
   speed limit starts at 60 %.
9. Independent of firmware: cell protection board and fuse.

Items 2-6 (without the two additions under 6) are one pure function,
`drive_core_step()`, and are covered by the on-device self-test. The hardware
gate, the lost-driver rule and the first motor run are untested: there is no
motor hardware yet (`TESTING.md`, level 2).

## 5. Operating modes

| Mode | Who steers | Camera's role | Ends when |
|---|---|---|---|
| Idle | nobody, motors off | off | - |
| Manual | phone joystick | "assist": slows and stops before obstacles (can be switched off) | - |
| Explore | robot | finds free floor, steers into it; backs off and turns when blocked or stuck | told to stop |
| Follow | robot | tracks a colour learned from the middle of the picture | target lost for 5 s -> waits |
| Waypoints | robot | obstacle veto and avoidance | last marked place reached |

## 6. Position and heading

| Source | Gives | Limits |
|---|---|---|
| Gyro (IMU) | smooth relative heading, turn rate | drifts slowly, no north |
| GPS position | metres outdoors | 1.5-3 m error, useless indoors |
| GPS "course" | north, only when moving fast | this robot is too slow for it |
| GPS displacement over a straight run | north | needs a 4 m+ straight run; implemented in `nav.cpp` |
| Camera image shift | turn rate cross-check, "am I moving" | coarse; not a position |
| Wheel command model | rough speed | no feedback until encoders exist |
| Compass in the GPS module (QMC5883) | north at standstill | not used yet: needs calibration next to the motors |

Indoors the robot therefore navigates **reactively** (what the camera sees
now), not by map or coordinates. Waypoint driving is an outdoor function and
only meaningful over distances well beyond the GPS error (10 m and more).

## 7. Growing beyond the ESP32-S3

The seams are in place:

* `vision.h`: everything behind `VisionState` can be produced elsewhere. A
  stronger vision processor (ESP32-P4, K230, a Raspberry Pi Zero 2, or the
  phone itself) only has to deliver the same struct over UART/Wi-Fi; `brain`
  does not care where it came from.
* `motors.h`: three backends today; a UART motor controller with encoders
  would be a fourth.
* `nav.h`: pure functions; wheel odometry or a compass become extra inputs to
  `nav_pose_update()`.
* Free connections left on the board: the I2C bus, and GPIO43 if the GPS
  satellite-list request is dropped. GPIO18 is taken by the motor cut-off.

See `ROADMAP.md` for the staged plan, `HARDWARE.md` for wiring, `PHONE.md`
for the phone interface, `TESTING.md` for test procedures and
`../../mech/MECHANICS.md` for the body.
