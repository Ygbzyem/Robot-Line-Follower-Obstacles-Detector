# Measured Results

Values measured on the robot and used by the contest firmware. The test sketches and their pass criteria are in [test_plan.md](test_plan.md).

## Robot geometry

| Quantity | Value | Source |
|---|---:|---|
| Wheel diameter (`wheel`) | 48 mm | Measured with a ruler, tire included |
| Track width (`track`) | 128 mm | Measured with a ruler, wheel center to wheel center |
| Sensor bar to wheel axle (`sens`) | 115 mm | Measured with a ruler |
| Sensor bar width, D1 edge to D8 edge | 88 mm | Measured with a ruler; channel pitch about 12 mm |
| Robot width | about 157 mm | Firmware constant `ROBOT_HALF_W` (80 mm) |

## Motors and wheel speed

| Quantity | N20 500 rpm, 29.4:1 (v1.0.0) | Faster gearbox, about 20.7:1 | Source |
|---|---:|---:|---|
| Encoder counts per wheel turn (`cpr`) | 816.9 | 576.3 | Encoder count per wheel turn (`cprcnt` / `Test_N20`) |
| Top wheel speed (`vfull`) | 1157.63 mm/s | 1583 mm/s | `wcal` floor run |
| Start-up dead band (`dband`) | 0 % | about 28 % PWM | `wcal` / `Test_WheelSpeed` |
| Loaded wheel speed at 40 / 60 / 80 / 100 % PWM | – | 330 / 695 / 1150 / 1583 mm/s | `Test_WheelSpeed` floor run |

At 1157.63 mm/s a 48 mm wheel turns at 60 × 1157.63 / (π × 48) ≈ 460.6 rpm, 92 % of the 500 rpm no-load rating.

## Line sensor

| Quantity | Value | Source |
|---|---:|---|
| Sensor lag (`lag`) | 8 ms | Set from the `Test_LineSensor` latency test |
| Channels covered by a 16–20 mm line | about 1 | `CAPTURE 2mm` log of firmware C3.30 on the track |

## Power

| Quantity | Value | Source |
|---|---:|---|
| Battery reading correction (`vk`) | 0.964 | `vcal <volts>` against a multimeter (November 2026). The `USER_CFG` of v1.0.0 keeps `vk 1`; run `vcal` on each robot. |
| Low-battery warning | 7.0 V | Firmware constant `VBAT_LOW` (2S pack) |

## Contest

| Event | Firmware | Result |
|---|---|---|
| F-Chip F-Maze-Solving final, December 2026 | v1.0.0 (C3.33) | 1st place, 56 s |
