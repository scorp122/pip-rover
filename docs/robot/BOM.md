# Shopping list (Taobao)

For the robot body in `mech/` and the wiring in `HARDWARE.md`. Listings and
prices were **not** checked: compare each listing with the "must match"
column, because the printed parts are modelled on those sizes.

## 1. Buy

| # | Part | Qty (spares incl.) | Must match | Taobao search |
|---|---|---|---|---|
| 1 | N20 metal gear motor | 4 (2 used) | **6 V, 300 rpm**, no encoder, 3 mm D-shaft, body 12 x 10 x 24 mm. Buy all from one seller | `N20 减速电机 6V 300转 金属齿轮` (choose 不带编码器) |
| 2 | DRV8833 motor driver module | 2 (1 used) | small 2-channel board, about 18 x 16 mm | `DRV8833 电机驱动模块` |
| 3 | 18650 contact plates (spring + flat) | 4 sets | plate 10 mm wide or less | `18650 电池弹片 弹簧片` |
| 4 | Resettable fuse 3 A | 3 | leaded, 16 V or more | `自恢复保险丝 3A 16V 插件` |
| 5 | Slide switch | 3 | 2 A or more, body about 12 x 6 x 6 mm | `拨动开关 SS12D00` (check the current rating) |
| 6 | Battery lead for the board | 3 | 1.25 mm pitch, 2 pin, one end bare | `MX1.25 2P 端子线 单头` |
| 7 | O-rings for the tyres | 5 of each size | cord 3 mm; buy outer diameter 40 **and** 41 mm, use the one that sits better | `O型圈 外径40 线径3 硅胶` |
| 8 | Small parts | 1 each pack | 2.2 kΩ resistor, 100 µF 16 V electrolytic, 100 nF ceramic ("104") | `2.2K 电阻`, `电解电容 100uF 16V`, `瓷片电容 104` |
| 9 | Silicone wire | 1 m each | 26 AWG (signals), 24 AWG red + black (battery, motors) | `硅胶线 26AWG`, `硅胶线 24AWG` |

Only if your 18650 cells are **not** protected (an unprotected cell is 65 mm
long, a protected one 68-70 mm):

| 10 | 1S protection board | 2 | single cell, 3 A class | `单节 18650 锂电池保护板 3A` |
|---|---|---|---|---|

Optional, later: 2 x VL53L0X distance module (`VL53L0X 激光测距模块`) for
stairs and table edges, which the camera cannot see. Its firmware is not
written yet.

## 2. From your own stock

| Item | Qty | Where |
|---|---|---|
| M2 x 8 self-tapping, pan head | 8 | deck (2), motor clamp (4), PCA9685 board front (2); its rear holes sit on printed pegs |
| M2 x 8 self-tapping, countersunk | 3 | battery door (1), head to deck (2) |
| M2 x 10 self-tapping, pan head (head 4 mm or less) | 3 | joining the two head halves |
| M3 x 8, pan or button head | 1 | the small "foot" under the nose (see below) |
| PCA9685 board | 1 | remove its pin headers and screw terminal |
| one 18650 cell | 1 | |
| PLA, about 60 g | | orange, cream, coral, yellow |

**The M3 screw under the nose** is not holding anything together. The robot
stands on two wheels and a printed dome at the back; if it brakes hard it tips
forward. The round head of this screw sticks out 2 mm under the nose and
catches it. Any material works; nylon would only be quieter on tiles.
