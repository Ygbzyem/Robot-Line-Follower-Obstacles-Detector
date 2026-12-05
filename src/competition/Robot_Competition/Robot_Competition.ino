/*
  LINE ROBOT - CONTEST FIRMWARE                                  release v1.0.1 (build C3.33)
  ------------------------------------------------------------------------------------------
  Best-performing contest firmware. Achievement: 1st place in the F-Chip F-Maze-Solving final (December 2026, 56 s).
  ESP32-S3 (Arduino-ESP32 3.0.7), 8-channel photoresistor line sensor, 2 x N20 500 rpm encoder motors on a TB6612FNG,
  MPU6050 gyro, VL53L0X distance sensor, SSD1306 OLED, 3 buttons, buzzer, 2S Li-ion pack.

  The sketch is split into tabs. The Arduino IDE and PlatformIO merge them into one file, this file first and the
  others in alphabetical order, so the letter prefixes keep the declaration order:
    Robot_Competition.ino  includes, shared types, USER_CFG, constants, pin map, setup() / loop()
    a_config.ino           parameters stored in NVS: layout, defaults, load, save
    b_hardware.ino         encoders, motors and wheel speed PI, MPU6050, VL53L0X, buzzer, buttons, 3 ms update()
    c_sensor.ino           line sensor: normalization, lag compensation, line position, junctions
    d_motion.ino           event log, trace, gyro-assisted turns and straight moves, line search
    e_avoid.ino            obstacle avoidance and line re-catch
    f_calibration.ino      line sensor calibration
    g_map.ino              DEMO / FAST track map
    h_run.ino              contest run: line following, corners, clusters, start and finish
    i_serial.ino           wheel speed measurement, Serial commands, parameter export
    j_ui.ino               OLED pages
    k_web.ino              Wi-Fi access point and web page
    l_app.ino              button and screen loop, robotSetup() and robotLoop()

  Version history: CHANGELOG.md | tuning commands: docs/tuning/README.md | pin map: docs/hardware/pinout.md
  Firmware structure: docs/architecture/system_architecture.md
*/
#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <Adafruit_VL53L0X.h>
#include <Adafruit_GFX.h>
#include <WiFi.h>
#include <WebServer.h>
#define SSD1306_WHITE 1
#define SSD1306_BLACK 0
// Types are declared at the TOP of the file: the Arduino IDE generates function prototypes above, if the struct is below it reports 'does not name a type'
struct Ev { float d; float t; char c; float h; uint8_t nb; };
struct Tr { uint16_t t; int32_t d; int8_t p; uint8_t v; char ph; uint8_t nb; uint16_t vl; int16_t h; uint8_t m; };
// ================= TUNED PARAMETERS (USER_CFG) =================
// Loaded on the first flash (no parameters stored yet) or after 'reset'; parameters already stored in NVS are kept.
// To update: run 'export' (Serial or web page), copy the whole line and paste it between the double quotes below.
const char* USER_CFG = "kp 14.5;kd 0.55;sp 80;vmax 100;cspd 54;vfast 100;mpre 250;tlead 20;jmode 1;pref 0;mask 0;auto 1;cpr 816.9;wheel 48;track 128;sens 115;fin 500;fgo 180;vk 1;obs 280;lat 165;pass 80;nobs 0;side 0;avmode 2;aout 58;aback 65;out 76;par 500;vout 70;vpar 70;vret 60;vturn 70;retm 1;brev 35;bms 50;dec 50;roled 0;wifi 1;lag 8;wpid 1;wkp 1.5;wki 6;alat 3800;vfull 1157.63;curve 1;brake 0.78;kpb 1.45;piv 1.75;uturn 1;avscan 0;jnmode 1;cluster 1;vclust 40;pclust 2;dband 0";   // setup used in the final (02/12): 500 rpm N20 gearbox 29.4:1, stop-and-turn avoidance (avmode 2)
// ================= HARDWARE AND ALGORITHM CONSTANTS =================
bool REV_L = true;     // LEFT motor reversed (confirmed)
bool REV_R = false;
const float PIVOT_PCT = 34;     // line search / corner turn speed
const float AV_PCT = 60;        // straight speed while avoiding obstacles
// C3.19 ARC avoid (avmode 3): steering gains and geometry
const float ARC_KH = 2.5f;      // % wheel difference per degree of heading error
const float ARC_KD = 0.04f;     // damping on the gyro turn rate
const float ARC_LOOK = 120;     // look-ahead (mm) when steering onto the lateral offset 'lat'
const float ARC_CATCH_DEG = 35;  // C3.21: approach angle over the last ARC_SLOW mm before the line
const float ARC_SLOW = 70;      // C3.20: slow to the catch speed when the sensor bar is this close (mm) to the line
const float ARC_DECEL = 2500;   // C3.24: braking the robot can really do on the mat (mm/s2, log: it SLIDES when braked harder)
const float ARC_CLEAR = 110;    // C3.24: room (mm) still needed in front of the brick to curve out once the speed is safe
const float ARC_LANE = 200;     // C3.23: object closer than this (mm) in the avoid lane -> lane blocked, use the other side
const float ARC_FACE = 30;      // the wheel axle must be 'lat' out when the nose is still this far (mm) before the brick face
const float AV_TURN = 60;       // max turn speed while avoiding
const float AV_SPEED_BOOST = 1.30f; // speed up the avoid segments without changing the wheel ratio
const float ROBOT_HALF_W = 80;  // half the robot width (robot ~157 mm wide)
const float REAR_MM = 35;       // robot tail behind the wheel axle
const float OB_LONG = 205, OB_SHORT = 95;   // OBSTACLE = BRICK 205 x 95 x 95 mm
const float CATCH_PCT = 38;     // speed right after touching the line on return
const float TURN_MIN = 32,   // C3.16: 26 -> 32 (loaded robot does not move below ~28 % PWM) | C3.15: 20 -> 26: the 20.7:1 gearbox stalled 0.3-0.5 s at the end of turns
            TURN_TOL = 3.0f, KP_T = 1.4f, KD_T = 0.07f;   // gyro-controlled turning
const float CX_V = 34;          // C3.29: speed (%) while following the circle arcs
const float CX_HYS = 8;         // C3.29: line heading must pass hRef by this much (deg) before the followed edge changes side
const float CX_BASE = 24;       // C3.29: line heading measured over this length of the followed line (mm)
const float CX_FORK = 1.3f;     // C3.29: two line candidates within this (channels) of the followed line = it forks -> chosen side
const float CX_ARM = 90;        // C3.31: a separate trace at D8 / D1 must merge with the line within this (mm) = circle cluster entry
const float CX_HOLD = 16;       // C3.31: ... and stay beside the line (black beyond the line on that side) this long (mm); T branch: <= 9
const float CX_PITCH = 12;      // C3.31: sensor spacing (mm, measured: D1-D8 edges 88 mm); the line on the bar -> world position
const float CX_STR = 50;        // C3.29: straight line on hRef this long (mm) = exit line
const float CX_MAX = 1400;      // C3.27: no exit line by then -> back to normal line following
const float CIRC_NO_REV = 600; // C3.15: this far (mm) after going round a circle, 'running backward' needs 120 mm of evidence instead of 60
const float HEX_GAP = 4;       // C3.11: white gap between the 2 branches (channels) ...
const float HEX_SPLIT = 30;    // ... must appear within this many mm from the start of the junction
const float HEX_GZ = 400;      // C3.11b: a Y-junction still counts as hexagon while the robot is curving (|gzSlow| < 400 deg/s, i.e. almost always). Previously 70 -> right after a bend into the hexagons
                               //  hexagon mode did NOT turn on -> the circle rule ran inside the cluster -> circling. Touching circles are already told apart by the branch-split gap (HEX_GAP/HEX_SPLIT). Old way: 70
const float HEX_CV = 100;      // C3.11: curving continuously for more than this distance (mm) = circle, temporarily disable hexagon mode
const float HEX_MM = 450;      // C3.11: how far (mm) after the last Y-junction counts as OUT of the hexagon cluster
const float START_GO = 60;     // C3.10: after the sensor bar leaves the START box, drive straight this many mm more before following the line
const float START_MAX = 600;   // C3.10: maximum straight distance (mm) from the start (black box too long / misplaced -> give up)
const float CIRC_COMMIT = 45;  // C3.9: curving threshold to COMMIT to the outer branch (old 90 deg/s -> large circles / slow runs never committed)
const float CIRC_GZ = 40;      // C3.9: curving > 40 deg/s -> at junctions take the branch on the OUTER side of the arc (circle exit). 0 = off (as C3.8)
const bool AVOID_ON_CURVE = true;      // C3.7: obstacle on a bend -> avoid toward the bend + catch the line as soon as it appears on the avoid side. false = always by 'side'
const float SWEEP_DEG = 120;    // line search turn of at most 120 deg each way (anti-spin)
// Guard after line loss: if the line is re-caught but the robot has turned close to 180 deg
// compared with the heading at line loss, it is the old line in reverse -> turn 180 deg to fix.
// Use 145 deg so it is not confused with a 90-degree corner skewed by inertia.
const float WRONG_WAY_DEG = 145.0f;
const float WRONG_WAY_FIX_PCT = 42.0f;
const uint8_t WRONG_WAY_MAX_FIX = 3;       // limit per run, avoids an infinite loop
// Target line catch while avoiding: no fixed timing. Uses the sensor coordinates
// relative to the original line, to ignore the opposite line while going around.
const float AV_EXIT_TOL_MM = 55.0f;        // lateral tolerance around the target line (mm)
const bool VL_LONG = true;      // v3.8: VL53 LONG RANGE mode (sees the brick earlier, ~30 reads/s). If the VL53 reports wrong / noisy -> false
const float SLOW_MM = 350;      // VL53 sees an object < 35 cm -> slow down
const float FIN_LEN = 45;       // mm of continuous black to accept the finish box
const float GAP_MM = 60;        // v2.9.6: line lost in the MIDDLE (not a corner) -> drive straight up to 60 mm to find it before turning
const float FLOOR_CUT = 0.35f;  // background level removed when computing the line position (the floor is not perfectly white)
const uint32_t I2C_HZ = 400000; // if I2C is flaky (MPU/VL53 lost) lower to 100000
const float VBAT_RATIO = 4.33f; // battery divider ratio (from code that measured it correctly)
const float VBAT_LOW = 7.0f;    // 2S battery below this -> LOW BATTERY warning
// ===============================================
#define PIN_PWMA 38
#define PIN_AIN2 39
#define PIN_AIN1 40
#define PIN_BIN1 41
#define PIN_BIN2 42
#define PIN_PWMB 2
#define ENC_LA 21
#define ENC_LB 47
#define ENC_RA 48
#define ENC_RB 1
#define PIN_SDA 8
#define PIN_SCL 9
#define BTN_START 18
#define BTN_SET 17
#define BTN_MODE 16
#define PIN_BUZ 15
#define PIN_VBAT 4
#define MPU_ADDR 0x68
const uint8_t LPIN[8] = {14, 13, 12, 11, 10, 7, 6, 5};
const int PWM_FREQ = 20000, PWM_BITS = 10, PWM_MAX = 1023;
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  #define PWM_ATTACH(pin, ch) ledcAttach(pin, PWM_FREQ, PWM_BITS)
  #define PWM_OUT(pin, ch, d) ledcWrite(pin, d)
#else
  #define PWM_ATTACH(pin, ch) do { ledcSetup(ch, PWM_FREQ, PWM_BITS); ledcAttachPin(pin, ch); } while (0)
  #define PWM_OUT(pin, ch, d) ledcWrite(ch, d)
#endif
// setup() and loop() live here so every tool treats this file as the main sketch file;
// the real start-up and loop code is in l_app.ino, after every function it uses.
void robotSetup();
void robotLoop();
void setup();
void loop();
void setup() { robotSetup(); }
void loop() { robotLoop(); }
