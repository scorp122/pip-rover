# Hardware connections

Status: the head (board, LCD, IMU, camera, GPS) is built and running. Everything
below the line "robot body" is a design that has **not been wired or powered
yet**; check each **verify** item on the real parts before connecting a cell.

## 1. What uses which pin

| GPIO | Used by | Note |
|---|---|---|
| 39, 38, 40, 42, 45, 1 | LCD (SPI clock, data out, data in, D/C, CS, backlight) | on the board |
| 41 | SD card CS | held high, the card slot is not used |
| 48, 47 | I2C SDA, SCL | IMU on the board (0x6B); the robot body hangs on the same bus |
| 44, 43 | GPS UART (board RX, board TX) | u-blox M10, 230400 baud |
| 12, 13, 15, 11, 14, 10, 7, 2, 8, 9, 6, 4, 21, 16, 17 | camera (8 data, clocks, sync, control bus, power-down) | on the board's camera connector |
| 5 | battery voltage (divider on the board) | reads the cell on the BAT input |
| 0 | BOOT button | next screen / long press = calibrate or emergency stop |
| **18** | **motor cut-off** (PCA9685 output enable) | the only free GPIO with the camera fitted |
| 19, 20 | USB | console, flashing |

Nothing else is free. Additional devices have to go on the I2C bus.

I2C addresses in use or reserved: 0x6B IMU, 0x40 PWM extender (it also answers
on 0x70), 0x0D compass inside the GPS module (if its two extra wires are ever
connected), 0x29 a VL53L0X distance sensor (optional).

## 2. Robot body wiring

```
                           fuse 3 A      switch
 18650 cell (+) ------------[===]--------o/ o----+---------------------------+
 (protected cell or                              |                           |
  1S protection board)                           |  BAT + (2-pin 1.25 mm)    |  VM
                                          +------+---------+          +------+--------+
                                          | Waveshare      |          |   DRV8833     |
                                          | ESP32-S3-LCD-2 |          |               |
                                          |                |          | AIN1 AIN2     |---> left motor  (AOUT1/2)
                                          | 3V3  ----------+--+       | BIN1 BIN2     |---> right motor (BOUT1/2)
                                          | GPIO48 SDA ----+--|--+    | nSLEEP -> 3V3 |
                                          | GPIO47 SCL ----+--|--|-+  +--^--^--^--^---+
                                          | GPIO18 --------+--|--|-|-+   |  |  |  |
                                          | GPIO44 RX <----+-+|  | | |   |  |  |  |
                                          | GPIO43 TX -----+-||  | | | ch0 ch1 ch2 ch3
                                          | GND  ----------+ ||  | | | +-+--+--+--+---+
                                          +----------------+ ||  | | | |   PCA9685    |
                                                 |           ||  | | +-> OE  (2.2 k   |
                              GPS M10 <----------|-----------+|  | +---> SCL  pull-up |
                              (VCC 3V3, GND,     |            |  +-----> SDA  OE->3V3)|
                               TX->44, RX<-43)   |            +--------> VCC          |
                                                 |                     | V+ not used  |
 18650 cell (-) ---------------------------------+---------------------+ GND          |
                 one ground point at the cell: board BAT -, DRV8833 GND, PCA9685 GND  +
```

Connection list:

| From | To | Wire |
|---|---|---|
| Cell + | fuse, then switch | 22-24 AWG |
| Switch | board BAT + **and** DRV8833 VM | 22-24 AWG to the driver, 26 AWG to the board |
| Cell - | board BAT -, DRV8833 GND, PCA9685 GND | join at the cell |
| Board 3V3 | PCA9685 VCC, DRV8833 nSLEEP (if the breakout does not pull it up itself) | 26-28 AWG |
| GPIO48 / GPIO47 | PCA9685 SDA / SCL | keep under 10 cm, away from the motor leads |
| GPIO18 | PCA9685 OE | plus **2.2 kΩ from OE to 3V3** |
| PCA9685 ch 0, 1 | DRV8833 AIN1, AIN2 (left motor) | |
| PCA9685 ch 2, 3 | DRV8833 BIN1, BIN2 (right motor) | |
| DRV8833 AOUT1/2, BOUT1/2 | motors | twist each pair |
| 100 µF + 100 nF | across DRV8833 VM / GND, at the driver | mind the polarity of the electrolytic |
| 100 nF | across each motor's terminals | suppresses brush noise |

If a wheel turns the wrong way, set `MOTOR_LEFT_INVERT` / `MOTOR_RIGHT_INVERT`
in `main/robot/robot_config.h` instead of re-soldering.

### Why the cut-off pin matters

The PCA9685 is a separate chip: it keeps producing its last PWM values whether
or not the ESP32 is still alive. Without a hardware gate, a firmware crash or
a loose I2C wire while driving would leave the wheels running.

* OE high = every PWM output low = both DRV8833 inputs low = motors coast.
* The firmware holds GPIO18 high from the first moment of start-up and pulls
  it low only while the motors are armed.
* The 2.2 kΩ pull-up keeps OE high while the ESP32 is in reset or being
  flashed (its pin floats then). Common PCA9685 breakouts carry a 10 kΩ
  pull-**down** on OE; 2.2 kΩ against 10 kΩ still gives 2.7 V, a valid high.
  **Verify** with a meter: OE must read above 2.4 V while the RESET button of
  the board is held.
* Independent of that, three failed I2C writes in a row cut the outputs and
  raise the fault "motor driver missing".

### Power notes

* The board charges the cell from USB-C and makes its own 3.3 V; the battery
  gauge on GPIO5 needs nothing extra. Details and current budget:
  `DRIVETRAIN_AND_POWER.md`.
* Running from the cell there is **no 5 V** on the board's 5V pin (**verify**).
  Power the GPS from 3V3. The Foxeer M10Q is specified for 3.3-5 V
  (**verify** on the module's label before moving its supply wire).
* The 3.3 V regulator also feeds camera, LCD and radio. PCA9685 logic and GPS
  add about 40 mA. The regulator's rating is not documented by the vendor
  drawing used here (**verify** it does not get hot after 10 minutes with the
  camera streaming).
* Motor current never flows through the board, only through fuse, switch and
  driver.
* Polarity of the board's battery connector: **verify against the silk print
  with a meter before the first connection**. Ready-made pigtails exist in
  both polarities.

## 3. Things that are deliberately not connected

| Item from the parts box | Why not |
|---|---|
| 1408 3000 KV motors, ESCs, AIO board | wrong speed range, wrong failure mode for a toy (`DRIVETRAIN_AND_POWER.md`) |
| UART extender | no free UART pins to put it on; I2C covers the planned additions |
| More 18650 cells in series | the board, charger and gauge are single-cell |

## 4. Optional additions (bus and pins already planned)

| Addition | Connection | Firmware state |
|---|---|---|
| VL53L0X / VL53L1X distance sensor looking forward | I2C | not written; would be a second opinion for `vision` at close range |
| Compass in the GPS module (QMC5883) | I2C, two more wires from the GPS | not written; needs calibration away from the motors |
| Wheel encoders | need two pins: give up the motor cut-off pin and the GPS TX line, or add an I2C counter chip | not written; a wider hull is needed for encoder motors |
| Servo for a moving antenna or head | PCA9685 ch 4-15 (servo power from its own 5 V supply on V+) | `pca9685_set_pulse_us()` exists |
