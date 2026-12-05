# Changelog

All notable changes to the contest firmware. Format based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/); releases follow [Semantic Versioning](https://semver.org/) from 1.0.0 (see [CONTRIBUTING.md](CONTRIBUTING.md#versioning-and-releases)).

## [Unreleased]

## [1.0.1] - 2026-12-05

Same firmware behavior as 1.0.0 (checked in the simulator: `line` bench 45/45). Not re-tested on the track: the robot's ESP32 has been reused for another project.

### Fixed
- README: the battery note now matches the balance board in the parts list.

### Removed
- Migration code for the NVS parameter layouts of firmware older than 7 November 2026 (14 old structs and their load branches, about 460 lines). A robot that still holds such data loads the defaults and `USER_CFG` instead.

### Added
- `.gitattributes`: LF line endings for every text file.
- `CITATION.cff` with the four team members.
- `docs/testing/results.md`: values measured on the robot.
- `test/sim/`: firmware-in-the-loop simulator and benchmark script. CI builds it and runs the `line` bench.
- `test/sim/vn.md`: Vietnamese table of the simulator variables.
- Photos of the final round and the certificates (`media/photos/final_team.jpg`, `final_certificates.jpg`), shown in the README Results section.

### Changed
- Contest sketch split into 13 tabs by function (`a_config.ino` … `l_app.ino`); `setup()` / `loop()` in the main file call `robotSetup()` / `robotLoop()`. The merged code is the same as v1.0.0 apart from the items below; simulator runs give byte-identical event logs.
- Sketch header shortened from 233 to 26 lines; the version history lives in this file.
- Code comments no longer address the reader as "you".
- `LICENSE` lists the four team members.
- `CONTRIBUTING.md` defines the version numbers and the release steps.

## [1.0.0] - 2026-12-02

**Best-performing release.** Firmware used in the F-Chip F-Maze-Solving final: 1st place, completion time 56 s. Code = C3.33; `USER_CFG` = the parameters used in the final on the N20 500 rpm motors (gearbox 29.4:1). Git tag `v1.0.0`.

### Changed
- `USER_CFG` of the final: `kp 14.5`, `kd 0.55`, `sp 80`, `vmax 100`, `cspd 54`, `cpr 816.9`, `vfull 1157.63`, `dband 0`, `vclust 40`, `avmode 2`, `obs 280`, `lat 165`, `pass 80`, `par 500`, `retm 1`, `vout 70`, `vpar 70`, `vret 60`, `vturn 70`, `brev 35`, `bms 50`. After flashing run `reset`, then `cal`.
- Serial and web banner show `C3.33 v1.0.0`.
- `src/archive/Robot_Competition_C334`: X-crossing experiment written after the final (not raced).

### Removed
- `src/competition/ditmequequa.txt` (parameter backup note); its values are now in `USER_CFG` and [docs/tuning](docs/tuning/README.md).

## Pre-1.0 firmware builds

Contest firmware builds before the first release, named by their internal build number (shown in the Serial and web banner). They have no Git tags; the archived sketches are in `src/archive/`.

### [C3.33] - 2026-12-02

#### Fixed
- After a line loss the robot could turn the wrong way, spin 190–230° and catch the old line backward: the corner lock is now released with one centered channel and expires 200 mm after the corner. The dashed-line glide accepts a one-channel line.

### [C3.32] - 2026-11-28

#### Changed
- The `CIRCLES` summary line goes into the web log, not only to USB Serial.

### [C3.13 – C3.31] - 2026-11-21 to 2026-11-28

Development on a faster gearbox (about 20.7:1, 576.3 counts per wheel turn). Some versions share one commit: C3.28 and C3.29 are inside the C3.30 commit, and C3.31 is inside the commit labelled C3.32.

#### Added
- C3.31: circle cluster entry detected from the raw sensor channels: a separate trace at D8 or D1 that slides in and merges with the line while the robot drives straight. Arcs are followed with the measured 12 mm sensor pitch.
- C3.30: `CAPTURE 2mm` log: the 8 analog channels and heading every 2 mm around the circle cluster entry.
- C3.29: circle cluster handled by following the arcs through the touching points.
- C3.27: circle cluster detection (log `E` / `e`).
- C3.23–C3.24: ARC avoidance watches the VL53L0X while driving out and parallel; a blocked lane switches to the other side; stall recovery backs up and turns further out; entry speed limited by the distance to the brick.
- C3.19: ARC obstacle avoidance (`avmode 3`): out, parallel and back in one smooth curve without stopping.
- C3.17: web command box on `192.168.4.1` to send any `name value` command from a phone without the USB cable.
- C3.16: `dband` (start-up dead band, %) and feed-forward in the wheel speed control.
- `Test_WheelSpeed`: floor test for the odometer and loaded wheel speed at 40/60/80/100 % without the USB cable.

#### Changed
- C3.25: ARC return follows the line with PD as soon as the line is under the sensor bar.
- C3.22: ARC return follows `retm` (`1` = stop, center, turn; `0` = merge without stopping).
- C3.20–C3.21: ARC return slows by the sensor bar position and meets the line at a shallower angle so the photoresistors catch it.
- C3.17: `wcal` measures at 40 % and 80 % and fits `vfull` and `dband` (needs about 2.5 m clear ahead).
- C3.14: longer `wcal` run for the new motors.
- `USER_CFG` of 28/11: `kp 10.6`, `kd 0.4`, `cspd 39`, `vfast 73`, `obs 400`, `avmode 3`, `lat 190`, `pass 40`, `par 300`, `retm 0`, `brev 75`, `bms 90`, `vfull 1583`, `vclust 22`, `dband 25`.

#### Fixed
- C3.28: circle cluster entry at the first one-sided split, exit by the measured circle radius.
- C3.26: square-grid mode no longer latches at the touching points of the circle cluster.
- C3.18: OLED speed buttons stop at their limits (`sp` 80, `vmax` 100).
- C3.15: hexagon detection only on a symmetric split; pivots adjusted for the lower-torque gearbox; fewer false "running backward" turns after a circle.

### [C3.13] - 2026-11-21

For the new motors (gearbox about 20.7:1, both wheels 576.3 counts per turn, about 1.4 times faster). Same code as C3.11b; only the defaults change.

#### Changed
- `USER_CFG` for the new motors: `cpr 576.3`, `vfull 1640` (estimate, run `wcal`), speed percentages × 0.71 to keep the same real speed in corners, clusters and avoidance (`cspd 38`, `vclust 25`, `vout 49`, `vpar 49`, `vret 42`, `vturn 49`), `kp 10.2`, `kd 0.39`, `sp 80`.
- After flashing run `reset` (loads `USER_CFG`), `cal`, `wcal`, `lag`.

### [C3.11b] - 2026-11-16

Best version for the 500 rpm motors (tag `best-500rpm`). Kept in `src/archive/Robot_Competition_C311b`.

#### Added
- Hexagon (honeycomb) cluster: a Y-junction switches to hexagon mode, which locks the main heading to the heading at the cluster entry and picks the branch that brings the robot back to it (log `H`).
- Start inside the black box (from C3.10): drive straight on the gyro heading until the sensor bar leaves the box plus `START_GO` (60 mm), then follow the line (log `P`).

#### Changed
- Hexagon entry right after a bend uses the robot heading at the first Y-junction.
- Circle-exit rule is disabled inside hexagon clusters, re-enabled after more than 10 cm of continuous curving.
- Tuned defaults: `track 128`, `aout 58`, `out 76`, `par 500`.

### [C3.9] - 2026-11-10

Kept in `src/archive/Robot_Competition_C39`.

#### Added
- Circle-cluster exit: while curving, junctions take the branch on the outer side of the arc.
- Anti-stall when pivoting: PWM ramps up to +30 % if both wheels stay still.

#### Changed
- Obstacle on a bend: avoid toward the bend and catch the line as soon as it appears on that side.
- Line search after avoidance sweeps toward where the line continues.
- Spin guard only counts rotation when turning nearly in place.

### [v3.9.1-B] - 2026-11-07

Branch `version-b`.

#### Added
- Fast single 90-degree corners (`fastcnr 1`).

#### Fixed
- Saving parameters on the web page changed `avmode 2` to 1.

### [v3.8-C] - 2026-11-04

#### Added
- Version C: line-following algorithm with wrong-way guard.

#### Changed
- Obstacle avoidance and line re-catch returned to the v3.8 logic.

### [v3.5.1-A]

#### Added
- Per-wheel speed PID (`wcal`, `wpid`), sensor-lag compensation (`lag`).
- Parameter export (`export`) and `USER_CFG` defaults.
- Flowing obstacle avoidance (`avmode 2`).

### [v3.1]

#### Added
- Run modes NORMAL, DEMO (records the track map) and FAST (replays the map).

[Unreleased]: https://github.com/Ygbzyem/Robot-Line-Follower-Obstacles-Detector/compare/v1.0.1...HEAD
[1.0.1]: https://github.com/Ygbzyem/Robot-Line-Follower-Obstacles-Detector/compare/v1.0.0...v1.0.1
[1.0.0]: https://github.com/Ygbzyem/Robot-Line-Follower-Obstacles-Detector/releases/tag/v1.0.0
