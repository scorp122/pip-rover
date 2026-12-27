# Status and roadmap

Written 2026-12-18. "Verified" means measured or run on the real board;
everything else is labelled.

## 1. Where the project stands

| Area | State | How it is known |
|---|---|---|
| Character, 7 screens, IMU, GPS | working, 29-32 fps on every screen | measured on the board |
| Camera, "Pip's eye" screen | working, 18-20 fps | measured |
| Robot firmware: drive safety, vision, navigation, behaviour, phone link | written, running in simulation | on-device self-test, 53 of 53 pass |
| Vision on real camera frames | runs at frame rate, picture correct | measured; looked at a desk only |
| Phone page | works on a real phone: joins, shows video, changes modes | tried once by the owner; first try showed high video delay and a sluggish link, both addressed afterwards, **re-test pending** |
| Phone page logic | 16 of 16 browser checks against a mock robot | automated, last run before the latest page additions |
| Mechanical design | complete CAD model, 13 printable parts, checked for collisions, clearances, camera view, centre of gravity | Blender script checks; **nothing printed** |
| Power and drivetrain design | calculated | datasheet-level numbers, **no measurements** |
| Motor driver code (H-bridge, ESC backends, cut-off pin, lost-driver rule) | compiles | **never run on hardware** |
| Driving on a floor, obstacle avoidance, follow, waypoints on the real robot | - | **not possible yet: no body** |

## 2. Parts still to buy

Nothing below is in the current parts box. The full shopping list with the
sizes each part must match and Taobao search words is `BOM.md`. Reasons:
`DRIVETRAIN_AND_POWER.md` (section 5), `HARDWARE.md`, `../../mech/MECHANICS.md`.

| Part | Qty |
|---|---|
| N20 gear motor 6 V, 300 rpm, 3 mm D-shaft, without encoder | 2 |
| DRV8833 dual H-bridge breakout | 1 |
| Protected 18650 cell (or a 1S protection board for an existing cell) | 1 |
| 18650 contacts (spring + flat), resettable fuse 3 A (leaded), slide switch | 1 set |
| 2-pin 1.25 mm battery pigtail for the board (check polarity) | 1 |
| Resistor 2.2 kΩ (cut-off pin pull-up), capacitors 100 µF + 3 x 100 nF | - |
| O-rings 3 mm section, 34-35 mm inner diameter (tyres) | 2 |
| Screws: M2 x 8 and M2 x 10 self-tapping, one M3 x 8 - already owned | see mechanics |
| Wire 26 AWG silicone, 22-24 AWG for the motor supply | - |
| Recommended: VL53L0X distance sensor x 2 (forward, and downward at the nose) | 2 |

Already owned and used: the Waveshare board with camera, the GPS module, the
PCA9685 PWM extender, 18650 cells (if protected), the 3D printer.
Owned and deliberately not used: 1408 motors, ESCs / AIO board, UART extender.

## 3. Before printing

The model is built from a vendor drawing and typical part sizes. Measure the
items in `mech/MECHANICS.md` ("Verify before printing") with calipers, correct
the parameters at the top of `mech/pip_rover.py`, rebuild, then print one part
(the head front) as a fit test before the set. The most uncertain numbers:
PCB length (49.0 mm, estimated), camera lens position, header pin length,
which short edge carries the USB socket.

Known compromises of the body:

* The face looks backwards (the camera is soldered to the back of the LCD
  board). Turning the head round collides with the GPS tray.
* No encoders: encoder motors do not fit the 78 mm width.
* The head is screwed on from below the deck: the deck comes off to remove it.
* No bumper and no drop sensor in the model yet.

## 4. Order of work once parts arrive

1. Caliper check, parameter update, fit-test print, full print.
2. Bench wiring without the cell, `TESTING.md` level 2 (wheels off the
   ground): driver found, cut-off pin, directions, dead-man, emergency stop,
   lost-driver, reset while driving, tilt.
3. Cell, fuse, switch. Battery reading on the phone. Charge through the
   board's USB-C under supervision; measure the charge current.
4. Floor tests, `TESTING.md` level 3: straight line, speed calibration,
   minimum duty, camera distance calibration, assist stop distance.
5. Explore on the floor it will live on. Note what the camera misses.
6. Outdoors: waypoints.

## 5. Software steps after that, by value

| Step | Why | Size |
|---|---|---|
| Drop sensor + forward distance sensor on I2C, fused into "blocked" | the camera cannot see stairs or floor-coloured walls (`VISION.md`, section 3) | small |
| Stored "level" attitude instead of "attitude at arming" | refuse to arm lying on the side | small |
| Refuse to arm without IMU | today it drives without tilt protection | tiny |
| Waypoints and settings saved to flash | survive a restart | small |
| Ground-plane visual odometry | real distance without encoders | medium |
| Compass in the GPS module | north at standstill, better waypoint start | medium |
| Markers (AprilTag) as named places indoors | indoor "go to" without GPS | medium |
| Small person detector as a background task | follow a person instead of a colour | medium, uncertain |
| Sounds (I2S amplifier needs pins: not available with the camera fitted; a piezo on a PCA9685 channel is) | character | small |
| Servo for the antenna or head tilt on PCA9685 channels | character | small |
| Camera frames by DMA straight into PSRAM | frees processor time for video | medium, touches the working camera path |
| CAD in build123d (STEP export, true fillets) | easier edits than Blender meshes | optional |

## 6. Decisions that were made, with the alternative

| Decision | Alternative kept open |
|---|---|
| N20 motors + DRV8833 on one cell | ESC backend exists in `motors.cpp` for a geared brushless drive |
| Wi-Fi access point + web page | BLE not implemented; the HTTP API is small enough to mirror |
| All vision on the ESP32-S3 | `VisionState` is the contract for an external processor |
| No wheel encoders | pins named in `HARDWARE.md`, section 4 |
| Blender Python for CAD | the parameter block ports to build123d |
