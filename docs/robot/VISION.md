# Vision

The camera is the robot's main sense. This file says what the ESP32-S3 does
with it today, what was measured, where the method fails, and what needs a
stronger processor.

## 1. What runs today

```
OV5640 --20 fps--> 320x320 RGB565 frame in PSRAM (existing camera driver, unchanged)
                     |
                     |  camera task: always the newest frame, older queued ones are dropped
                     v
              80x60 colour grid of the upright 320x240 view      6 ms
                     |
        +------------+-------------+----------------+
        v            v             v                v
   free space    image motion   colour target    picture health
   (floor)       (key frames)   (follow-me)      (dark / covered)
     1-3 ms         4 ms         0-2 ms            <1 ms
        |            |             |                |
        +------------+------+------+----------------+
                            v
                   VisionState (one struct)  -->  brain (20 Hz)  -->  drive
                            |
                            +--> phone overlay, Pip's eyes, "Pip's eye" screen
```

Measured on the board (camera looking at a desk, Wi-Fi on, display running):

| Quantity | Value |
|---|---|
| Perception rate | 18-20 frames per second (the camera's own rate) |
| Time per frame | 12-14 ms (was 21 ms before the pixel fetch was halved) |
| Share of one processor core | about 25 % |
| Rate while the phone watches video (160x120) | 18 frames per second |
| Rate while the phone watches "sharp" video (320x240) | about 12 frames per second (measured with a real phone, before the newest-frame rule was added) |
| Extra internal RAM | 19 KB (the grid); 10 KB in PSRAM |
| Display frame rate with vision running | 28-30 fps (30-32 without) |

The largest single cost is not arithmetic but fetching pixels out of PSRAM.

### Free space

The bottom-centre patch of the picture is the floor directly in front of the
wheels. Its brightness-normalised colour is the reference. Every picture
column is followed upwards until two cells in a row stop looking like that
reference; that row is where the floor ends in that direction. Through the
known camera height (58.6 mm) and tilt (20 degrees down) a row becomes a
distance on the floor. Sixteen sectors of distances go to the behaviour.

* A slow-moving memory of the floor colour catches the case "something stands
  right at the nose": the patch then differs from what the floor looked like
  a moment ago, and the robot backs off instead of learning the obstacle as
  floor.
* The memory is not trusted for the first 10 pictures after the camera starts
  (old pictures from the driver's queue, exposure not settled). Found on the
  real camera: without this rule the robot sometimes started "blocked" and
  stayed so.
* If the robot has turned and backed up twice and still sees no floor, the
  behaviour orders the floor colour to be learned afresh (new room, lamp
  switched on).

### Image motion

Twelve 16x16 blocks are matched against a key frame (search of +-4 cells).
The median shift is the picture's global motion: sideways shift = the robot
is turning (a cross-check for the gyro), blocks moving apart = something is
getting closer. A plain "did the picture change" figure tells the behaviour
that the robot is not actually moving although the wheels are told to (stuck).

### Colour target

"Learn what is in the middle" stores the colour of the centre of the view. The
tracker finds all cells of that colour, shrinks a window onto the blob three
times and reports position and apparent size. Follow mode turns toward it and
drives to hold the size at 6 % of the view.

### Health

Mean brightness below 22 of 255 = too dark; contrast below 4 = lens covered or
looking at a blank surface. Either one pauses every autonomous mode.

## 2. What has been verified, and how

| Claim | Evidence |
|---|---|
| The algorithms give the right answer on known scenes | 10 on-device tests on synthetic pictures: open floor, obstacle on one side, blocked, nose blocked, distance geometry, shift, no shift, approach, target found, target lost |
| The whole chain runs on real camera frames at frame rate | on-device test `live.explore`: Explore mode with virtual wheels, 18-20 fps, behaviour decides "driving" / "avoiding" from the real picture |
| The picture the algorithms see is upright and correctly coloured | thumbnail dump from the device: `img/vision_thumb_real.png` |
| The robot avoids real obstacles on a real floor | **not tested**: there is no robot body yet, the camera has only looked at a desk |
| Distances in metres are right | **not tested**; they depend on lens height, tilt and field of view (`CAM_*` in `robot_config.h`), of which only height and tilt are known from the CAD model. The field of view (60 x 47 degrees) is an estimate |

![what the robot sees](img/vision_thumb_real.png)

## 3. Where this method fails

Colour-based floor detection is the cheapest useful method, not a safe one.

| Situation | What happens | Mitigation |
|---|---|---|
| **Stairs, table edges** | a drop is not an obstacle to this method: the lower floor has the same colour. **The robot will drive off.** | never run it on a table or near stairs; a downward distance sensor at the nose is the real fix (roadmap) |
| Obstacle of the floor's colour (white wall on white tiles, same-colour furniture) | not seen until the picture stops moving, then "stuck" recovery | distance sensor |
| Glass, mirrors, glossy floors with reflections | reflections count as obstacles or as floor at random | - |
| Thin things: chair legs, cables | narrower than 2 picture columns (8 mm at 0.3 m, 26 mm at 1 m) they are filtered out as noise; seen only when close | slow speed; bumper |
| Patterned carpet, strong shadows, sun patches | pattern edges count as obstacles; confidence drops and the robot pauses ("cannot see") | re-learn; plain floors work best |
| Low light | pauses below a brightness threshold | room light |
| Floor changes colour (carpet to wood) | treated as an obstacle line; after two failed rounds the floor is learned afresh | - |
| Fast turns | motion blur; block matching loses lock, the gyro carries on | turn rate is limited |

The robot is slow (about 0.4 m/s at most) and light (0.18 kg) on purpose: when
perception is wrong, the result is a bump.

## 4. What the ESP32-S3 can and cannot do

Internal RAM is nearly full (50 KB free), PSRAM has 7 MB free. One core is
about 85 % busy with the display (measured: 28 ms of drawing per 33 ms
frame); the other carries camera, vision, control and Wi-Fi (estimated at
half to two thirds busy, not measured).

| Capability | On the ESP32-S3 | Status |
|---|---|---|
| Free-space / obstacle detection by colour | yes, 13 ms | done |
| Approach ("looming") detection | yes, coarse | done |
| Colour-blob tracking, follow a toy or a coloured vest | yes | done |
| Turn-rate check from the picture | yes, coarse (0.75 degree cells) | done |
| "Am I moving" / stuck detection | yes | done |
| Speed over ground from floor texture (visual odometry on the ground plane) | plausible: track floor patches at full resolution near the bottom of the picture, a few ms; needs textured floors | not started |
| Fiducial markers (AprilTag / ArUco) as "home", "kitchen", docking target | plausible at 320x240 and a few detections per second | not started |
| Person or face detection with a small quantised neural network (ESP-DL) | plausible only as a slow background task, a few results per second at reduced resolution; model in flash (the app partition has 2.5 MB free), tensors in PSRAM. **No figure here is measured** - it has to be tried | not started |
| Recognising arbitrary objects, reading scenes | no | needs another processor |
| Dense depth, visual-inertial odometry, SLAM, maps | no: memory traffic and compute are far beyond this chip | needs another processor |

## 5. Using a stronger processor later

Everything the rest of the firmware knows about the world visually is the
struct `VisionState` in `main/robot/vision.h`; `brain` reads it through
`vision_get()` and nothing else. Whoever fills that struct is the vision
system. Three ways to replace or extend the on-board one, none implemented:

| Option | Link | Note |
|---|---|---|
| The phone or a PC as the eyes | Wi-Fi: reads `/stream`, posts results to a new `/api/vision` endpoint | no extra hardware; adds 100-300 ms of delay, so the on-board free-space check must stay in charge of stopping |
| A camera module with its own processor (ESP32-P4, Kendryte K230, Raspberry Pi Zero 2 W + camera) on the robot | I2C (the robot polls a small result block) or Wi-Fi | the board has no free UART; I2C at 100 kHz carries a 100-byte result 20 times a second easily |
| Replace the head board by a stronger one | - | `brain`, `drive`, `nav`, the web app and the mechanics stay |

Rule for all of them: slow, clever perception may *suggest* (where the person
is, what the object is); the fast, simple on-board check keeps the right to
stop the wheels.

Result block for an external processor (proposal, mirrors `VisionState`):
16 free distances in cm, confidence, blocked flags, target position and size,
optional detections (class, box), a counter and a time stamp so stale data can
be rejected after 0.3 s.

## 6. The camera in Pip's character

| What the camera reports | What Pip does |
|---|---|
| Free direction while exploring | eyes look that way (mirrored, because the face looks backwards) |
| Target found in Follow mode | eyes follow it, happy face, "There you are!" |
| Target lost | "Where did you go?", searching turn toward the side it left |
| Something close ahead | worried face, "Whoa, something's there!" |
| Backing off | "Let me back up..." |
| Boxed in twice | "Hmm, is this a new floor?" |
| Too dark / covered lens | pauses, note "cannot see" |

## 7. Next steps for vision, in order of value

1. Mount the camera at its real height on the printed body and repeat section
   2 on the floor it will live on (see `TESTING.md`, level 3).
2. Calibrate `CAM_VFOV_DEG` / `CAM_HFOV_DEG` with a tape measure.
3. Add a downward-looking distance sensor at the nose for drops, and a
   forward one for floor-coloured obstacles.
4. Ground-plane visual odometry for speed and distance (replaces the motor
   model as odometer).
5. Fiducial markers for named places indoors.
6. Try a small person detector as a background task; if it reaches 2-3
   results per second, "follow a person" replaces "follow a colour".
7. Capture frames straight into PSRAM by DMA (a mode of the camera driver)
   to free processor time; it changes the working camera path, so it comes
   with its own test round.
