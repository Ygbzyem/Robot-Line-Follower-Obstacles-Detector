# Simulator

**English** | [Tiếng Việt](vn.md)

Firmware-in-the-loop simulator: it compiles the unmodified contest sketch (`src/competition/Robot_Competition`) on a PC and runs it on simulated tracks. Stub headers replace the Arduino core, I2C, NVS, Wi-Fi and the sensor libraries; a planar model of the robot closes the loop through the line sensor bar, the encoders, the gyro and the VL53L0X.

It is optional: building and flashing the robot does not need it, and CI does not run it.

```
test/sim/
├── README.md / vn.md
├── sim.cpp                 # robot, sensor and track model + main()
├── stubs/                  # Arduino.h, Wire.h, Preferences.h, WiFi.h, WebServer.h, Adafruit headers
├── tracks/                 # track files: one segment per line "x1 y1 x2 y2" (mm); *.tgt = target point
├── tools/
│   └── line_deviation.py   # largest distance between the sensor bar and the line along a run
└── bench/
    └── run.sh              # benchmark suite
```

## Requirements

`g++` (C++17), `python3`, `awk` and a POSIX shell: Linux, macOS, WSL or Git Bash on Windows.

## Build

From the repository root:

```sh
D=src/competition/Robot_Competition
cat $D/Robot_Competition.ino $D/[a-z]_*.ino > test/sim/fw_all.ino      # merge the tabs like the Arduino tools
g++ -O2 -std=gnu++17 -w -Itest/sim/stubs -DFWFILE='"fw_all.ino"' test/sim/sim.cpp -o test/sim/robot_sim
```

## Run one track

```sh
TRK=test/sim/tracks/c5r113.txt ENDX=852 TRACE=trace.txt test/sim/robot_sim
```

The last line printed is `@@ RESULT why=<stop reason> t=<s> X=<mm> Y=<mm> TH=<deg> contact=<n> simT=<s>`. `trace.txt` holds `time x y heading phase` every 20 ms (wheel axle position). Add `DUMP=1` to print the event log of the run.

| Variable | Default | Meaning |
|---|---:|---|
| `TRK` | – | Track file (required) |
| `ENDX`, `ENDY` | 2400, off | Stop when the robot passes this x or y (mm) |
| `TMAX` | 30 | Time limit (s) |
| `X0`, `Y0`, `TH0` | -300, 0, 0 | Start position (mm) and heading (deg) |
| `CMD` | – | Parameter line applied after `USER_CFG`, e.g. `kp 14;vmax 90` |
| `VMAXS` | 1157 | Top wheel speed (mm/s) |
| `TAU` | 0.1 | Wheel speed response time constant (s) |
| `DBAND` | 0 | Motor dead band (% PWM) |
| `WSKEW` | 0 | Mismatch between the two wheels (0.03 = 3 %) |
| `SENSP` | 115 | Sensor bar distance ahead of the axle (mm) |
| `PITCH` | 12 | Channel pitch of the sensor bar (mm) |
| `SRS` | 4.5 | Half width of the sensing spot (mm) |
| `LHW` | 10 | Half width of the line (mm): 10 = 20 mm contest line, 8 = 16 mm |
| `SDLY` | 0.008 | Sensor lag (s) |
| `OBX`, `OBY`, `OBL`, `OBW` | off | Brick: x of its near face, y of its center, length along x, width along y (mm) |
| `TRACE` | trace.txt | Trace output file |

## Benchmarks

```sh
sh test/sim/bench/run.sh            # all benches, about 10 minutes
sh test/sim/bench/run.sh line square
JOBS=8 CMD="kp 14" sh test/sim/bench/run.sh hexagon
```

Each bench runs a family of tracks under several physics variants (wheel response, sensor lag, wheel mismatch, lower top speed, start distance). Results of release v1.0.0:

| Bench | What passes | v1.0.0 |
|---|---|---:|
| `line` | Pulses, zigzags and a wave line to the end | 45 / 45 |
| `square` | Square clusters, three sizes, five offsets | 265 / 270 |
| `circle_pairs` | Pairs of touching circles | 54 / 54 |
| `hexagon` | Hexagon (honeycomb) clusters | 137 / 150 |
| `circle_exit` | Leaves a circle on the exit branch | 39 / 45 |
| `circles` | Touching-circle cluster with the sensor bar within 15 mm of the line | 96 / 96 |
| `crossing` | Self-crossing loop driven round the loop | 21 / 60 |
| `avoid` | Brick along / across a straight line: avoidance time and contact samples | along: 11 / 12 without contact; across: contact in 12 / 12 |

## Limits

The model has no wheel slip, mat texture or lighting changes. The sensor model was calibrated against a 2 mm capture from the real robot (C3.30); the touching-circle cluster passes 96 / 96 here but was not reliable on the real track. Treat the benches as a regression check, not as proof of track behavior.
