# Drivetrain and power

Numbers in this file are calculations from datasheet-level figures, not
measurements. Items marked **verify** must be checked on the real parts.

## 1. What the robot has to do

| Quantity | Value | Why |
|---|---|---|
| Mass, ready to run | 0.18 kg in the CAD model; 0.3 kg used below as the budget | one 18650 (47 g), board + LCD + camera (~25 g), two motors, 60 g of prints |
| Wheel diameter | 42 mm | smallest wheel that still clears the motor body and leaves 4 mm under the hull |
| Design speed | 0.3 m/s | fast walking pace for a toy this size; indoors, near a child. The chosen motors reach about 0.4 m/s; the app's speed limit holds it lower |
| Crawl speed wanted | 0.05 m/s | approaching obstacles, following |
| Wheel speed at 0.3 m/s | 136 rpm | v / (pi D) |
| Wheel speed at 0.05 m/s | 23 rpm | |
| Drive force, 10 degree ramp + rolling | 0.6 N total | m g (0.03 + sin 10) at 0.3 kg |
| Wheel torque for that | 6.3 mN·m per wheel | F r / 2 |
| Design torque (x3 for carpet edges, cables, starts) | 20 mN·m per wheel | |

## 2. Are the 1408 3000KV brushless motors suitable?

From the motor's data sheet (supplied by the owner, 2026-12-18):

| | |
|---|---|
| Kv | 3000 rpm/V, so Kt = 60 / (2 pi Kv) = **3.2 mN·m/A** |
| Configuration | 9N12P = 9 slots, 12 magnets = **6 pole pairs** |
| Rated supply | **3-4S** (11.1-14.8 V nominal) |
| Winding resistance | 161.5 mΩ |
| Maximum current / power | 11.9 A / 190 W for 60 s |
| Size, mass | Ø18.2 x 17.9 mm, 15.6 g with wires |
| Output | rotating bell with a propeller mount: 4 x M2 on a 5 mm circle, Ø1.5 mm stub 4 mm long. There is no plain shaft to press a pinion on |
| Fixing | 4 x M2 on a 12 mm circle in the base |

| Supply | No-load speed |
|---|---|
| 1S (3.7 V), below the rated range | 11 100 rpm |
| 2S (7.4 V), below the rated range | 22 200 rpm |
| 3S (11.1 V) | 33 300 rpm |
| 4S (14.8 V) | 44 400 rpm |

### Direct drive: no

* Wanted wheel speed is 23-136 rpm. That is 0.07-0.4 % of the no-load speed
  on 3S.
* Drone ESCs are sensorless: they read the motor's back-EMF to commutate, and
  there is almost none at that speed. At 136 rpm the electrical speed is about
  820 eRPM; BLHeli/AM32 class ESCs need a few thousand eRPM to run cleanly and
  start by "kicking" the motor open loop.
* If the slowest stable speed is around 700 rpm (4200 eRPM), the slowest
  controllable robot speed with a 42 mm wheel is 1.5 m/s. That is five times
  the wanted top speed, with nothing below it.
* No holding torque, no smooth reversal, no speed feedback without extra
  hardware.

### With a gearbox: possible, not recommended for this robot

| Reduction | Motor speed at 0.05 m/s | at 0.3 m/s | Share of full throttle on 3S | Motor torque for 20 mN·m at the wheel (70 % efficient) | Current |
|---|---|---|---|---|---|
| 20:1 | 450 rpm = 2 700 eRPM (too slow to commutate) | 2 700 rpm | 1.4-8 % | 1.4 mN·m | 0.45 A |
| 50:1 | 1 140 rpm = 6 800 eRPM (runs, barely above idle) | 6 800 rpm | 3.4-20 % | 0.57 mN·m | 0.18 A |
| 80:1 | 1 820 rpm = 10 900 eRPM (ok) | 10 900 rpm | 5.5-33 % | 0.36 mN·m | 0.11 A |

So the torque is easily there; the problem is everything else:

* It needs a 50-80:1 reduction per wheel: two or three spur stages, or a worm
  stage. The first pinion has to be bolted to the propeller mount (4 x M2 on a
  5 mm circle), because the motor has no usable shaft. That gearbox is bigger
  than the motor and adds backlash and noise - a 1408 at 6000+ rpm through
  printed gears whines, and printed PLA teeth at that speed wear fast.
* The whole speed range of the robot sits in the lowest third of the
  throttle, starting a few percent above zero, where ESCs are least precise.
* The ESC must run bidirectional ("3D") firmware. Around neutral there is a
  dead band and a restart kick, exactly where a small robot spends its time.
* The motor is specified for 3-4S. That means a three-cell pack with a 3S
  protection and balancing board and a 5 V regulator for the electronics
  instead of one cell on the board's own charger: three times the cells in a
  robot that was asked to be as small as possible.
* The data sheet allows 11.9 A. A stalled motor on 3S is limited only by its
  0.16 Ω winding (about 69 A in theory) and whatever the ESC does about it.
  The planned gear motors stall at under 1 A. That is the wrong failure mode
  for a toy; cells, wiring and protection would all have to be sized for it.
* Most "AIO" boards (flight controller + 4-in-1 ESC) carry a flight controller
  the robot does not need.

**Decision:** the 1408 motors are not used: no gearbox, mount or wiring for
them exists in this design. Keep them and the ESCs for something that flies.
The firmware still has an ESC backend (`MOTOR_BACKEND_ESC`, servo pulses
through the PWM extender, capped at 25 % of the ESC range) so the option stays
open if a geared brushless drive is built later; it has never run.

## 3. Recommended drive: two N20 gear motors, differential

* **Differential drive**, two driven wheels on a common axis, one or two
  passive skids. It turns on the spot, needs two motors and no steering
  linkage, and the control maths is trivial. Mecanum or four-wheel layouts add
  size and motors for no gain at this scale.
* **Motors: N20 6 V, 300 rpm at 6 V** (sellers reach that speed with
  different gear ratios; choose by the rpm at 6 V, not by the ratio). On one
  Li-ion cell (3.7 V) that is roughly 180 rpm = 0.4 m/s with a 42 mm wheel.
  Stall torque is estimated at 17 mN·m per wheel (scaled from the 25 mN·m
  estimated earlier for the 200 rpm version): 2.7 times the ramp load in
  section 1, slightly under its 20 mN·m design torque (**verify** with the
  actual motors). `WHEEL_RPM_AT_FULL` in `robot_config.h` is still 120, from
  the 200 rpm plan: set it to the measured value when the motors are fitted,
  otherwise speed and distance read too low.
* **Driver: DRV8833** (works from 2.7 V, 1.2 A per channel, has current
  limiting and thermal shutdown) or TB6612.
* **PWM source: the I2C PWM extender you already have** (PCA9685). The camera
  uses almost every GPIO of the board, so the four driver inputs come from
  four extender channels. Twelve channels remain for servos or lights.
* **Speed feedback:** version 1 has none on the wheels. Heading is held by the
  gyro (a yaw-rate loop in `drive.cpp`), obstacles and "am I moving" come from
  the camera, position outdoors from GPS. N20 motors with a magnetic encoder
  can be added later: one pulse channel per wheel on GPIO18 and GPIO43 (GPS TX,
  only needed for the optional satellite-list request) into the ESP32 pulse
  counter. That is the next hardware step for real odometry. Encoder motors
  are about 6 mm longer each and do not fit back to back in the 78 mm wide
  robot: the motor bay width follows from the motor length parameters in
  `mech/pip_rover.py`, so the model has to be rebuilt wider for that step.

## 4. Battery and power rails

### Architecture: one cell (1S), not a multi-cell pack

```
 18650 (protected) --+-- fuse 3 A -- switch --+--> board BAT connector (PH1.25)
                     |                        |      on-board charger + buck -> 3.3 V
                     |                        |      BAT voltage on GPIO5 (already wired)
                     |                        +--> DRV8833 VM  (motors, raw cell voltage)
                     |                                 + 100 uF and 100 nF at the driver
                     +-- (charging: USB-C on the board)
```

Why 1S:

* The Waveshare board is built for it: a single-cell charger, a buck converter
  from the cell and a divider to GPIO5 are already on the PCB, so charging and
  the battery gauge need no extra parts.
* No balancing, no multi-cell BMS, lowest stored energy at a child's hands.
* N20 motors and the DRV8833 run fine on 3.0-4.2 V.
* It is the smallest: one cell is 18.5 x 65 mm.

### Current and runtime (estimates)

| Consumer | Average | Peak |
|---|---|---|
| ESP32-S3 with Wi-Fi access point | 110 mA @3.3 V | 350 mA |
| Camera OV5640 streaming | 100 mA | 140 mA |
| LCD backlight at 85 % | 50 mA | 60 mA |
| GPS, IMU, PWM extender | 40 mA | 50 mA |
| **Electronics, at the cell (90 % buck)** | **about 330 mA** | 650 mA |
| Two N20 motors, driving on a flat floor | 200 mA | 1.6 A (both stalled) |
| **Total at the cell** | **about 0.55 A** | **about 2.2 A** |

One 3000 mAh cell, 85 % usable: about **4.5 h of driving**, 8 h awake and
parked. A cell rated for 5 A continuous or more is plenty; any decent 18650
qualifies. Two cells in parallel (1S2P) double the runtime if size allows;
join only cells at the same voltage.

### Protection

* **Cell protection (PCM)**: use a protected cell or a 1S protection board
  (over-discharge about 2.5-2.8 V, over-current 3-5 A, short circuit).
* **Fuse**: resettable, 3 A, in the positive lead, next to the cell.
* **Firmware**: warning below 3.45 V, autonomous driving stops and the motors
  disarm below 3.25 V (`battery.cpp`, `drive.cpp`). This is a comfort feature,
  not the protection.
* **Charging**: through the board's USB-C. The charge current is set by a
  resistor on the board (**verify** the value; expect a slow charge of a
  3000 mAh cell, several hours). Charge on a non-flammable surface, attended.
* **Noise**: motors take their current straight from the cell through the
  driver, not through the board. Put the bulk capacitor at the driver, join
  the grounds at the cell, keep the GPS module away from the motors (its
  compass is useless next to their magnets anyway).

### If a brushless drive is built later

It needs its own rail: a 3S pack (the motor's rated minimum) with a 3S
protection and balancing board, ESCs on the pack, a 5 V regulator feeding the
board's 5 V pin, a larger fuse, and a pack-voltage monitor (the on-board gauge
only sees a single cell; use an INA219 on I2C). Signal wiring: PCA9685
channel 0 to the left ESC, channel 1 to the right one, grounds joined,
output enable on GPIO18 as for the H-bridge (`robot_config.h`).

## 5. Parts to buy (nothing here is in the current inventory)

| Part | Qty | Note |
|---|---|---|
| N20 gear motor, 6 V, 300 rpm, 3 mm D-shaft | 2 | plain version; the encoder version needs a wider hull |
| DRV8833 dual H-bridge breakout | 1 | TB6612 also works |
| 1S Li-ion protection board 3-5 A, or a protected 18650 | 1 | |
| Resettable fuse (polyfuse) 3 A, leaded, 16 V or more; slide switch 2 A | 1 + 1 | |
| JST PH1.25 2-pin pigtail | 1 | for the board's BAT connector, check polarity against the silk print |
| Electrolytic capacitor 100 uF 10 V + 100 nF | 1 + 1 | at the motor driver |
| O-rings for tyres; screws M2 x 8 / x 10 self-tapping and one M3 x 8 (already owned) | - | sizes in `mech/MECHANICS.md` |
| Optional: VL53L0X distance sensor (I2C) | 1 | an independent check on the camera for close obstacles |
| Optional: WS2812 LED | 1 | antenna beacon on GPIO18 |
