// ---------- parameters stored in NVS ----------
struct Cfg {
  uint32_t magic;
  uint16_t lmin[8], lmax[8];
  uint8_t blackHigh, calOk, flip, pref, side, nobs;
  int8_t sgnL, sgnR, gsgn;
  float kp, kd; int base, vmax;
  float cpr, wheel, track;
  float obs, lat, pass, sensAx, finMin;
  float vcal;
  float aout, aback; uint8_t wifi;
  uint8_t avMode;          // 0 = AUTO (measure the brick with the VL53), 1 = MANUAL (fixed distances out / par)
  float outMm, parMm;      // MANUAL: diagonal-out distance, parallel distance (mm)
  float avSpd;             // (v2.2) avoid speeds - kept for compatibility
  // v2.8: per-segment avoid speeds + BRAKING
  float spdOut, spdPar, spdRet, spdTurn;   // % speed: diagonal out, parallel, diagonal back, turn
  float brkRev, brkMs, decMm;              // braking: reverse force (%), time (ms), slowdown distance before the stop point (mm)
  // v2.8
  uint8_t retMode;     // return-to-line method: 0 = FOLLOW DIRECTLY (arc, v2.4) | 1 = STOP - CENTER - TURN (v2.3, stable)
  uint8_t runOled;     // 1 = screen updates while running | 0 = off (more regular line loop)
  float turnLead;      // turn inertia compensation (ms): stop early based on turn rate
  float cornerSpd;     // v2.8: speed when approaching a 90-degree corner / sharp bend (%)
  uint8_t maskBits;    // v2.9: disable channels manually (bit0 = D1 ... bit7 = D8)
  uint8_t jMode;       // v2.9: junctions inside a CLUSTER (squares / hexagons): 1 = KEEP HEADING (pick the branch that brings the robot back to the main heading), 0 = always by 'pref'
  uint8_t noAuto;      // v2.9.4: 0 = AUTO-disable stuck channels while running (default), 1 = no auto-disable (stored in a pad byte, size unchanged)
  float finGo;         // v2.9.6: sensor bar touches the FINISH BOX edge -> drive this many mm further then stop (so the robot sits in the MIDDLE of the box)
  float mFast, mPre;   // v3.0 FAST RUN by map: straight speed (%), look-ahead distance to slow down (mm)
  // v3.2 SMOOTH RUN
  float sdly;          // sensor latency (ms): per-channel lag compensation (command 'lag'). 0 = off
  uint8_t wpid;        // 1 = per-wheel SPEED PID (encoder) | 0 = direct PWM like v3.1
  float vfull;         // wheel speed at 100% PWM (mm/s) - measured with command 'wcal'. 0 = not measured -> PID turns itself off
  float wkp, wki;      // wheel speed PID gains
  float alat;          // lateral acceleration limit when entering bends (mm/s2): the sharper the bend the slower. 0 = off
  uint8_t curveOld;    // v3.4: 0 = curve/S-bend line loss -> brake + turn NOW (new) | 1 = like a 90-degree corner (old)
  // v3.6 SMOOTH CORNERING (learned from Tung's code): the larger the line error the SLOWER + STRONGER steering, near the edge PIVOT so the line is not lost
  float brakeK;          // brake by error: 0.45 (old) .. 0.85 (new): at 2.5 channels error -> (1 - hamK) of the speed remains
  float kpBoost;       // error >= 1.8 channels: kp x kpBoost (1.0 = old, 1.25 = new)
  float pivE;          // line touches the edge (|error| >= pivE) and it is NOT a junction -> pivot with the inner wheel reversing. 0 = off
  uint8_t cornerMode;  // C3: command 'uturn': 1 = ANTI U-TURN (remember the driven path) | 0 = off. (C2 used this slot for 'xv' - removed)
  uint8_t avScan;      // C2: 1 = read the line also while GOING OUT / PARALLEL | 0 = only when RETURNING (narrow track, no false catch of the border line)
  uint8_t jnMode;      // C2: 1 = within 60 cm of a JUNCTION / CLUSTER: v3.8-style following (correct branch turns: touching circles, squares) | 0 = gemini always
  uint8_t clusterMode;     // C3.1: 1 = inside a SQUARE CLUSTER / consecutive junctions: OLD v3.8 handling (keep heading compensating left/right + reach the apex then turn) | 0 = as C3
  uint8_t vCluster;        // C3.5: speed (%) inside a SQUARE CLUSTER (grid). Slower means less overshoot from inertia
  uint8_t pCluster;        // C3.5: side chosen at a perpendicular T inside a SQUARE CLUSTER: 0 left, 1 right, 2 = by pref
};
const uint32_t MAGIC = 0xF1A1D01A;   // marks the NVS parameter layout of this firmware
Cfg cfg; Preferences prefs;
void runCmdLine(String s, bool verbose);
void cfgSave();
void cfgDefault() {
  cfg = Cfg(); cfg.magic = MAGIC;
  for (int i = 0; i < 8; i++) { cfg.lmin[i] = 0; cfg.lmax[i] = 4095; }
  cfg.blackHigh = 1; cfg.calOk = 0; cfg.flip = 0; cfg.pref = 0; cfg.side = 0; cfg.nobs = 2;
  cfg.sgnL = 1; cfg.sgnR = 1; cfg.gsgn = 1;
  cfg.kp = 14; cfg.kd = 0.35f; cfg.base = 40; cfg.vmax = 55;
  cfg.cpr = 1400; cfg.wheel = 48; cfg.track = 130;
  cfg.obs = 120; cfg.lat = 185; cfg.pass = 455; cfg.sensAx = 120; cfg.finMin = 500;   // per the real robot pin map
  cfg.vcal = 1.0f;
  cfg.lat = 165; cfg.pass = 80; cfg.aout = 45; cfg.aback = 45; cfg.avMode = 1; cfg.outMm = 260; cfg.parMm = 280; cfg.avSpd = 60; cfg.wifi = 1;
  cfg.spdOut = 60; cfg.spdPar = 50; cfg.spdRet = 45; cfg.spdTurn = 55; cfg.brkRev = 35; cfg.brkMs = 50; cfg.decMm = 50;   // diagonal avoid 45/45 (simulation: no contact, faster than square avoid)
  cfg.retMode = 1; cfg.runOled = 0; cfg.turnLead = 20;
  cfg.cornerSpd = 45; cfg.maskBits = 0; cfg.jMode = 1; cfg.noAuto = 0; cfg.finGo = 180; cfg.mFast = 100; cfg.mPre = 250;
  cfg.sdly = 15; cfg.wpid = 1; cfg.vfull = 0; cfg.wkp = 1.5f; cfg.wki = 6; cfg.alat = 0; cfg.curveOld = 1; cfg.brakeK = 0.85f; cfg.kpBoost = 1.25f; cfg.pivE = 2.5f; cfg.cornerMode = 1; cfg.avScan = 0; cfg.jnMode = 1; cfg.clusterMode = 1; cfg.vCluster = 40; cfg.pCluster = 2;
  runCmdLine(USER_CFG, false);   // tuned parameters (USER_CFG in Robot_Competition.ino) override the defaults
}
void cfgLoad() {
  prefs.begin("thidau", false);   // NVS name kept from the first firmware so data already stored on the robot survives updates
  Cfg t;
  if (prefs.getBytes("c", &t, sizeof(t)) == sizeof(t) && t.magic == MAGIC) {
    cfg = t;
    if (cfg.avMode > 3) { cfg.avMode = 2; cfgSave(); }   // C3.19: avmode 3 = ARC avoid (new); anything above -> flowing avoid
    return;
  }
  cfgDefault();   // nothing stored in this layout (first flash or an older firmware): defaults + USER_CFG
}
void cfgSave() { prefs.putBytes("c", &cfg, sizeof(cfg)); }
