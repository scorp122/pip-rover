# Testing

Three levels, in this order. Nothing in level 3 has been done yet: it needs
the robot body, and moving hardware is only tested by a person who decided to.

## Level 1 - on the bench, no moving parts (done, repeatable)

The firmware is built with the simulated motor backend. Connect USB.

### 1.1 Self-test on the device

```
python tools/serial_run.py "t" 60
```

or press `t` in any serial terminal. It prints one line per check
(`TEST <name> PASS|FAIL <measured values>`) and a summary
`SELFTEST DONE pass=.. fail=..` (53 checks, about 30 s). It refuses to run if
a real motor backend is compiled in. The three camera checks (`api.snapshot`,
`api.stream`, `live.explore`) fail when no camera is connected: 50 of 53 pass then
(last run 2026-12-27). With the camera, 53 of 53 passed on 2026-12-18. It switches modes and arms the virtual
motors, so do not run it while someone is using the phone page.

| Group | What is exercised | How |
|---|---|---|
| `drive.*` | arming rules, dead-man timeout, acceleration limits, emergency stop latch, tilt, free fall, battery and missing-driver faults, mixer saturation, yaw-rate loop | the real control function `drive_core_step()` fed with made-up sensor values |
| `nav.*` | distance/bearing maths, heading from GPS displacement, go-to controller | pure functions |
| `vision.*` | free-space detection, obstacle side and distance, blocked and nose-blocked cases, distance geometry, image shift and expansion, colour target found / lost | synthetic 80x60 scenes drawn in memory |
| `brain.*` | every mode's decisions: obstacle assist, avoid / back off / stuck recovery, learning the floor afresh when boxed in, follow and search, link-loss and blind pauses | the real policy function with made-up inputs |
| `mission.*` | a 3-place outdoor route (about 70 m) with simulated GPS noise (1.2 m, slowly wandering) and gyro drift, from "north unknown" to "arrived"; no obstacles on the route | the real policy, navigation and drive code closed around a kinematic model; path printed as `SIM` lines |
| `api.*` | the web page, state JSON, arming, joystick, dead-man, emergency stop, places, camera snapshot, video stream | real HTTP requests to the robot's own server over its TCP/IP stack |
| `live.*` | camera -> vision -> behaviour -> drive running together in Explore mode on real camera frames | reads back the state after a few seconds |

What it does **not** prove: anything about real motors, real floors, real
obstacles or real GPS. The simulated robot has no wheel slip, no mass and an
ideal camera.

### 1.2 Health line

Every 10 s the firmware prints one line; `python tools/serial_run.py "" 12`
shows it:

```
ui: page=1 fps=.. draw=..ms ... heap=.. min=.. largest=.. psram=..k stack(lvgl/imu/gps/drive/brain/cam)=.. imu=1 gps=.. robot=idle/sim vis=..fps,..ms wifi=0
```

Things to watch: `fps` near 30, `heap` (free internal RAM) above 50000, no
stack figure below 500, `imu=1`.

### 1.3 Looking through the robot's eyes

```
python tools/serial_run.py "V" 2
python tools/serial_run.py "F" 10 --thumb out.png
```

`V` switches perception on without the phone, `F` dumps the 80x60 picture the
algorithms work on; the tool draws the detected floor edge (green) and the
reference patch (yellow) into `out.png`. Other keys: `1`-`7` screens, `n` next
screen, `i` list I2C devices, `x` emergency stop, `r`/`m` rotate/mirror the
camera view, `c` IMU calibration.

### 1.4 Web page without the robot

```
python tools/webmock/mock_robot.py        (serves the page + a fake robot on http://localhost:8765/)
node tools/webmock/cdp_test.mjs           (drives it in headless Edge, 16 checks)
```

## Level 2 - electronics of the body, wheels off the ground (not done)

Before this level: read `HARDWARE.md`, section "Why the cut-off pin matters".

1. **No cell yet.** Wire PCA9685 and DRV8833 as in `HARDWARE.md`, motors
   connected, robot on a stand so the wheels turn freely. Power from USB only.
2. Press `i`: the list must show `0x40` (and `0x6B`, `0x70`).
3. With a meter: OE of the PCA9685 reads above 2.4 V. Hold RESET: still above
   2.4 V.
4. Set `ROBOT_MOTOR_BACKEND` to `MOTOR_BACKEND_HBRIDGE` in
   `main/robot/robot_config.h`, build, flash. The Robot screen must say
   `wheels: h-bridge`, without `missing` behind it.
5. Connect the cell through fuse and switch. Check 3.3 V on the board and the
   cell voltage on DRV8833 VM. The battery pill on the phone must show a
   percentage.
6. Phone: speed limit 30 %, *Drive*, *Motors ON*. Push the pad forward: both
   wheels must turn forward. If one turns backward set its `..._INVERT` to 1.
   If left and right are swapped, swap the motor plugs.
7. Release the pad: wheels stop at once. Close the browser tab while pushing:
   wheels stop within half a second (dead-man).
8. Press **STOP** while driving: wheels stop, the page shows the fault until
   the motors are switched off and on.
9. While the wheels turn, pull the SDA wire: wheels must stop within a quarter
   of a second (three failed writes), the page shows "motor driver missing".
10. While the wheels turn, press RESET on the board: wheels must stop
    immediately and stay stopped during restart (cut-off pin).
11. Lift and tilt the stand beyond 40 degrees while driving: wheels stop
    ("tipped or lifted").

Only when 6-11 all behave: level 3.

## Level 3 - on the floor (not done)

Start in a cleared area of 2 x 2 m, speed limit 30 %, one hand near the robot.

| Step | Expectation | If not |
|---|---|---|
| Drive straight 2 m | deviation under 20 cm | check `MOTOR_*_INVERT`, tune `DRIVE_YAW_KP/KI` |
| Measure speed at 100 % over 2 m | set `WHEEL_RPM_AT_FULL` from it | |
| Slowest command that still moves the robot | set `HBRIDGE_MIN_DUTY` just below it | |
| Turn on the spot, 5 turns | stays within a 10 cm circle | wheel diameters or tyres differ |
| Camera view on the phone while driving toward a wall | green line drops as the wall comes closer; "free" distance within 30 % of a tape measure at 0.3 m | measure the real lens height and tilt, set `CAM_HEIGHT_M`, `CAM_PITCH_DOWN_DEG`, `CAM_VFOV_DEG` |
| Drive mode with assist toward a box | slows from 0.35 m, stops at about 0.12 m | adjust `VIS_SLOW_DIST_M`, `VIS_STOP_DIST_M` |
| Explore for 5 minutes on the intended floor | no collision with objects that differ in colour from the floor | note which objects it misses (see `VISION.md`, limits) |
| Follow a bright ball | turns toward it, keeps distance, searches when lost | learn the colour in the room's own light |
| Outdoors: mark 3 places 15 m apart | finds north after a straight run, visits all three within 3 m | needs a good fix (`acc` under 6 m) |
| Battery: run until the low warning | Pip announces it; motors disarm at 3.25 V | |

Known floors and objects the camera method cannot handle are listed in
`VISION.md`. Glass, table legs thinner than a finger and objects the colour of
the floor are the usual ones; a cheap distance sensor is the planned second
opinion.
