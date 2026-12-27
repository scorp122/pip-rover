# Phone control

No app, no internet, no account. The robot is a Wi-Fi access point and serves
one web page.

## 1. Connecting

1. Switch the robot on. Its **Robot** screen (press the button until it shows)
   lists the network name, the key and the address.
2. On the phone: Wi-Fi settings, join `Pip-XXXX` (XXXX differs per board), key
   `change-me` unless you set your own. The phone will say "no internet"; choose to stay connected.
3. Open `http://192.168.4.1/` in the browser. Add it to the home screen to get
   a full-screen icon.

Change the key in `main/robot/robot_config.h` (`NET_AP_PASSWORD`, eight
characters or more) before the robot leaves the house. Two devices can be
connected at once.

## 2. The page

![driving](img/webapp_driving.png)

| Part | What it does |
|---|---|
| Battery pill | charge in percent, red when low; "USB power" without a cell |
| Status pill | green dot = the robot answered within the last 1.5 s; mode and what it is doing |
| Camera view | tap once to start the video (160x120, up to 10 pictures per second). The line drawn over it is where the robot thinks the floor ends; the yellow triangle is the direction it would choose; a teal box marks the thing it follows |
| Speech bubble | what Pip says on its own screen, and the reason for its last decision |
| **STOP** | emergency stop. Motors off, mode back to resting. Always works, in every mode |
| Motors off / ON | arming. Nothing moves while this is off |
| Drive | you steer with the round pad. Up = forward, left = turn left |
| Explore | Pip drives around on its own, steering toward open floor |
| Follow | hold something colourful in the middle of the picture, press *Learn what is in the middle*; Pip turns toward it and keeps its distance |
| Places | outdoors with GPS: press *Remember this place* at each spot, then switch the motors on; Pip visits them in order |
| Rest | back to idle |
| Speed limit | 10-100 % of full speed (full speed is about 0.4 m/s with the planned motors) |
| Camera stops me at obstacles | in Drive mode Pip slows down and refuses to drive into what it sees. Untick to drive without that help |
| Sharp video (slower) | 320x240 instead of 160x120. Four times the work for the robot: about 4 pictures per second, more delay, and its own perception slows down. For looking, not for driving |
| Table at the bottom | speed, heading, position, GPS, what the camera sees, target, places, tilt, motor driver, video and camera rate, signal strength of the phone as the robot hears it (above -65 dBm good, below -75 weak) |

A yellow line "Simulation" is shown while the firmware is built without a
motor driver (the default): everything on the page works, the robot that moves
is a virtual one.

## 3. What happens when the link is lost

| Situation | Reaction | Where |
|---|---|---|
| No joystick message for 0.4 s in Drive mode | wheels stop (still armed, continues when messages return) | `drive.cpp`, dead-man |
| No request of any kind for 20 s in an autonomous mode | Pip stops and waits (note "phone out of range"), continues when the page is back | `brain.cpp` |
| Phone screen locks / browser tab in the background | the same two rules apply: browsers stop the page's timers | |
| Robot restarts | motors off, mode Rest; the page reconnects by itself | |

The emergency stop on the phone needs the link. The stop that does not is the
robot's own button: a long press on the Robot screen.

## 4. Why Wi-Fi and not Bluetooth

See the comparison in `ARCHITECTURE.md`. In short: a web page works on every
phone without installing anything and can show the camera; Bluetooth LE would
need an app (iPhones have no Web Bluetooth) and cannot carry video. The price
is about 100 mA more current.

## 5. API (for other clients)

All requests are HTTP GET on port 80 and answer `{"ok":1}` unless noted.
Any request counts as "the phone is there".

| Request | Meaning |
|---|---|
| `/` | the web page |
| `/api/state` | everything as JSON (below); the page polls it four times a second |
| `/api/drive?v=..&w=..` | joystick, both -1..1; `v` forward, `w` positive = turn left. Repeat at least every 0.4 s |
| `/api/mode?m=N` | 0 rest, 1 drive, 2 explore, 3 follow, 4 places |
| `/api/arm?on=1` / `on=0` | motors on / off. Switching off also acknowledges a fault |
| `/api/stop` | emergency stop |
| `/api/set?speed=0.6` | speed limit 0.1..1 |
| `/api/set?assist=0` | obstacle assist in Drive mode off / on (1) |
| `/api/set?hd=1` | video at 320x240 (0 = 160x120, the default) |
| `/api/target?learn=1`, `?clear=1` | learn / forget the colour to follow |
| `/api/wp?mark=1`, `?clear=1` | remember the current position / forget all places |
| `/snap.jpg` | one camera picture, 320x240 JPEG |
| port 81 `/stream` | MJPEG video (160x120 or 320x240), one viewer |

`/api/state` fields:

| Field | Meaning |
|---|---|
| `mode`, `act`, `note` | mode number, activity (`stopped`, `driving`, `avoiding`, ...), reason in words |
| `armed`, `fault` | motors enabled; `ok` or the latched fault in words |
| `backend`, `sim`, `drv_ok` | `sim` / `h-bridge` / `esc`; 1 if simulated; driver chip answering |
| `assist`, `scale` | obstacle assist, speed limit |
| `v`, `w`, `mps`, `tilt` | shaped commands, estimated speed (m/s), tilt since arming (degrees) |
| `bat` | `v` volts, `pct`, `present`, `low` |
| `pose` | `x`, `y` metres (east, north from the start), `hdg` degrees, `ok`, `hok` validity, `sim`, `odo` metres driven |
| `gps` | `state`, `sats`, `lat`, `lon`, `acc` metres, `fix` |
| `vis` | `ok`, `conf` 0..1, `free` metres ahead, `dir` -1..1, `blocked`, `fps`, `ms`, `luma`, `yaw` deg/s seen, `exp` approach rate, `moving`, target (`tset`, `tfound`, `tx`, `ty`, `tsize`, `trgb`), `fs` free distance in cm for 16 sectors left to right |
| `wp` | `n` places, `i` next one, `d` metres to it, `pts` list |
| `say`, `say_seq`, `gaze` | Pip's last remark, its counter, where the eyes look |
| `up`, `heap`, `clients`, `sfps`, `hd`, `rssi` | seconds since start, free internal memory, phones connected, video rate, sharp video on, phone signal in dBm (0 = unknown) |

There is no authentication beyond the Wi-Fi key and no encryption beyond
WPA2: anyone who knows the key can drive the robot. That is acceptable for a
toy on its own network; do not bridge it to the home network.

## 6. What has been verified

| Check | Result |
|---|---|
| Page logic in a real browser engine (Edge, headless) against a mock of the API: joystick, buttons, modes, overlay, link-loss display | 16 of 16 checks pass (`tools/webmock/cdp_test.mjs`) |
| The robot's own web server and API, through its real TCP/IP stack, driving the simulated robot: page, state, arming, joystick, dead-man, emergency stop, places, snapshot, video | pass (on-device self-test, `TEST api.*`) |
| Video rate at the robot | 10 pictures per second at 160x120, 4.4 at 320x240 (self-test, over the robot's own network stack, not over the air) |
| A real phone joined to the access point | done once (2026-12-18): page loads, video shows, mode changes arrive. The owner reported **high video delay and a weak-feeling link** with the first version (320x240 video only, stale camera frames, receive buffers cut down, server out of sockets). All four were changed afterwards; **the re-test on the phone is still open** |
| Delay of the video on a phone, in numbers | **not measured** |
| Range | **not measured** |
