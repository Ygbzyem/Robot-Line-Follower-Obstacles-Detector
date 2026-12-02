// ---------- encoder ----------
volatile int32_t rawL = 0, rawR = 0;
volatile uint8_t prevL = 0, prevR = 0;
const int8_t QDEC[16] = {0, +1, -1, 0, -1, 0, 0, +1, +1, 0, 0, -1, 0, -1, +1, 0};
void IRAM_ATTR isrL() { uint8_t s = (digitalRead(ENC_LA) << 1) | digitalRead(ENC_LB); rawL += QDEC[(prevL << 2) | s]; prevL = s; }
void IRAM_ATTR isrR() { uint8_t s = (digitalRead(ENC_RA) << 1) | digitalRead(ENC_RB); rawR += QDEC[(prevR << 2) | s]; prevR = s; }
float mmL() { return cfg.sgnL * rawL * PI * cfg.wheel / cfg.cpr; }
float mmR() { return cfg.sgnR * rawR * PI * cfg.wheel / cfg.cpr; }
float dist() { return (mmL() + mmR()) * 0.5f; }
// ---------- motor ----------
void motorOne(int side, float pct) {
  uint8_t pwm = side ? PIN_PWMB : PIN_PWMA, in1 = side ? PIN_BIN1 : PIN_AIN1, in2 = side ? PIN_BIN2 : PIN_AIN2;
  if (side ? REV_R : REV_L) pct = -pct;
  pct = constrain(pct, -100.0f, 100.0f);
  digitalWrite(in1, pct > 0); digitalWrite(in2, pct < 0);
  PWM_OUT(pwm, side, (int)(fabsf(pct) * PWM_MAX / 100.0f));
}
float vL = 0, vR = 0;                    // measured wheel speed (mm/s), updated in update()
// C3.9 ANTI-STALL WHEN PIVOTING: a turn command (wheels opposite) but both wheels still STOPPED > 150 ms (static friction, weak battery)
// -> ramp up PWM (+10%/100 ms, max +30%) until the wheels turn; keep that boost until the end of the turn.
// (log 10/11: 180-degree turn 'D' stuck at -325 deg -> stood still for 7 s because 38% turn PWM could not move the robot)
float kickB = 0; uint32_t tKick = 0;
void drive(float l, float r) {
  if (l * r < 0 && fabsf(l) >= 10 && fabsf(r) >= 10) {
    uint32_t now = millis();
    if (fabsf(vL) > 30 || fabsf(vR) > 30) tKick = now;
    else if (now - tKick > 80) kickB = max(kickB, min(30.0f, (now - tKick - 80) * 0.2f));   // C3.15: start after 80 ms, +20%/100 ms (was 150 ms, +10%)
    l += l > 0 ? kickB : -kickB; r += r > 0 ? kickB : -kickB;
  } else { kickB = 0; tKick = millis(); }
  motorOne(0, l); motorOne(1, r);
}
// v3.2 PER-WHEEL SPEED PID: command % -> target speed (mm/s) = % x vfull. PWM = % (as before) + correction from the speed error
// measured by the encoders -> both wheels turn at the RIGHT speed: a weak wheel / sagging battery / different friction does not pull the robot aside, faster acceleration.
float wiL = 0, wiR = 0; uint32_t tDV = 0;
bool wpidOk() { return cfg.wpid && cfg.vfull > 100; }
// C3.24: the highest speed (mm/s) from which the robot can still slow down and curve out before an object 'mm' ahead
float vSafeMM(float mm);
// C3.24: % of the old-gearbox speed (C3.11b tuned the raw numbers at vfull 1158) -> same REAL speed through the wheel PID
float oldPct(float pct) { return wpidOk() ? pct * 1158.0f / cfg.vfull : pct; }
float dBand = 25.0f;   // C3.16: PWM % below which the loaded robot does not move (measured by 'wcal', stored apart from cfg: key "db")
// C3.16: measured speed is a straight line above the dead band: v = vfull x (PWM - dband) / (100 - dband) -> PWM needed for pct
float feedFwd(float pct) { return fabsf(pct) < 1 ? pct : (pct > 0 ? 1 : -1) * (dBand + fabsf(pct) * (100.0f - dBand) / 100.0f); }
float wheelPid(float pct, float v, float &integ, float dt) {
  if (pct * integ < 0 || fabsf(pct) < 1) integ = 0;            // direction change / stop -> clear the integral
  float err = (pct * cfg.vfull / 100.0f - v) * 100.0f / cfg.vfull;   // speed mismatch as %
  integ = constrain(integ + cfg.wki * err * dt, -25.0f, 25.0f);
  return feedFwd(pct) + cfg.wkp * err + integ;
}
void driveV(float l, float r) {
  if (!wpidOk()) { drive(l, r); return; }
  uint32_t now = micros(); float dt = (now - tDV) * 1e-6f; tDV = now;
  if (dt > 0.05f) { wiL = wiR = 0; dt = 0; }                    // not called for a while (just turned / braked) -> restart
  drive(wheelPid(l, vL, wiL, dt), wheelPid(r, vR, wiR, dt));
}
void coast() { drive(0, 0); }
void brake() {
  digitalWrite(PIN_AIN1, HIGH); digitalWrite(PIN_AIN2, HIGH); PWM_OUT(PIN_PWMA, 0, PWM_MAX);
  digitalWrite(PIN_BIN1, HIGH); digitalWrite(PIN_BIN2, HIGH); PWM_OUT(PIN_PWMB, 1, PWM_MAX);
}
// ---------- MPU ----------
bool mpuOk = false; float gz = 0, bgz = 0, hdg = 0, encHPrev = 0; int gyroFail = 0;
void mpuWrite(uint8_t r, uint8_t v) { Wire.beginTransmission(MPU_ADDR); Wire.write(r); Wire.write(v); Wire.endTransmission(); }
bool mpuInit() {
  Wire.beginTransmission(MPU_ADDR); if (Wire.endTransmission() != 0) return false;
  mpuWrite(0x6B, 0x80); delay(100); mpuWrite(0x6B, 0x01); mpuWrite(0x1A, 0x03); mpuWrite(0x19, 0x00); mpuWrite(0x1B, 0x18);
  return true;
}
bool readGz(float &o) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x47);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, 2) != 2) return false;
  int16_t h = Wire.read(); int16_t r = (h << 8) | Wire.read(); o = r / 16.4f; return true;
}
float encHeading();
void calibrateGyro() {
  coast(); double s = 0; int n = 0; float g; uint32_t t0 = millis();
  while (millis() - t0 < 1000) { if (readGz(g)) { s += g; n++; } delay(2); }
  bgz = n ? s / n : 0; hdg = 0; encHPrev = encHeading();
}
// ---------- VL53 (non-blocking) ----------
uint16_t vlMinRun = 8190; uint32_t vlN = 0;   // v3.4.1: nearest VL53 reading during the run + read count (diagnoses missing avoidance)
Adafruit_VL53L0X vl; bool vlOk = false, vlOn = true; uint16_t vlMM = 8190; uint32_t vlT = 0;
void vlPoll() {
  if (!vlOk || millis() - vlT < 10) return;
  vlT = millis();
  if (!vl.isRangeComplete()) return;          // continuous ranging: only read when a new result exists, no waiting
  uint16_t r = vl.readRangeResult();
  vlMM = (r != 0xFFFF && vl.readRangeStatus() == 0) ? r : 8190;
  vlN++; if (vlMM < vlMinRun) vlMinRun = vlMM;
}
// ---------- buzzer + buttons ----------
void beep(int n, int on = 70) { for (int i = 0; i < n; i++) { digitalWrite(PIN_BUZ, HIGH); delay(on); digitalWrite(PIN_BUZ, LOW); delay(70); } }
// C3.5 (from version B) AT FINISH: plays HAPPY BIRTHDAY (~8 s). Press any button to stop. PASSIVE buzzer -> correct pitch;
// ACTIVE buzzer (beeps by itself) -> only the rhythm is right. Disable the song: FIN_SONG = false.
const bool FIN_SONG = true;
void syncButtons();
void playBirthday() {
  const uint16_t G4 = 392, A4 = 440, B4 = 494, C5 = 523, D5 = 587, E5 = 659, F5 = 698, G5 = 784;
  const uint16_t nt[] = {G4, G4, A4, G4, C5, B4,   G4, G4, A4, G4, D5, C5,   G4, G4, G5, E5, C5, B4, A4,   F5, F5, E5, C5, D5, C5};
  const float    du[] = {.75, .25, 1, 1, 1, 2,     .75, .25, 1, 1, 1, 2,     .75, .25, 1, 1, 1, 1, 2.5,    .75, .25, 1, 1, 1, 3};
  const int beat = 380;   // ms / beat
  for (unsigned i = 0; i < sizeof(nt) / sizeof(nt[0]); i++) {
    int d = (int)(du[i] * beat);
    tone(PIN_BUZ, nt[i]);
    uint32_t t0 = millis(); bool stop = false;
    while (millis() - t0 < (uint32_t)(d * 0.85f)) { if (digitalRead(BTN_START) == LOW || digitalRead(BTN_SET) == LOW || digitalRead(BTN_MODE) == LOW) { stop = true; break; } delay(2); }
    noTone(PIN_BUZ);
    if (stop) break;
    delay((int)(d * 0.15f));
  }
  noTone(PIN_BUZ); pinMode(PIN_BUZ, OUTPUT); digitalWrite(PIN_BUZ, LOW);
  syncButtons();
}
const uint8_t BTN[3] = {BTN_START, BTN_SET, BTN_MODE};
bool bDown[3] = {false, false, false}; uint32_t bT[3] = {0, 0, 0};
int pressed() {
  for (int i = 0; i < 3; i++) {
    bool r = digitalRead(BTN[i]) == LOW;
    if (r != bDown[i] && millis() - bT[i] > 30) { bDown[i] = r; bT[i] = millis(); if (r) return i; }
  }
  return -1;
}
void syncButtons() { for (int i = 0; i < 3; i++) { bDown[i] = digitalRead(BTN[i]) == LOW; bT[i] = millis(); } }
// ---------- common update ----------
void traceTick();
bool aborted = false, spinStop = false, tracing = false;
float odoX = 0, odoY = 0;   // v3.7: robot coordinates (mm) - used to know where the obstacle is while avoiding
float spinAcc = 0; uint32_t tSpin = 0;   // ANTI-SPIN: turned > 720 deg (2 turns) within 3 s while running -> STOP THE ROBOT
// ROBOT HEADING (deg, counter-clockwise = positive): integrated gyro; on gyro read error / saturation -> use encoders
// wait for that measurement (no angle jump) -> no more spinning from a wrong angle.
float encHeading() { return (mmR() - mmL()) / cfg.track * 57.2958f; }
float heading() { return hdg; }
void update() {
  static uint32_t t = micros();
  uint32_t now = micros();
  if (now - t >= 3000) {
    float dt = (now - t) * 1e-6f; t = now;
    float eh = encHeading(), dEnc = eh - encHPrev; encHPrev = eh;
    float ddS = 0;
    { static float dPrev = 0; float dn = dist(), dd = dn - dPrev; dPrev = dn; ddS = dd;   // v3.7: robot position (x, y) from the encoders + heading
      if (fabsf(dd) < 50) { odoX += dd * cosf(hdg * 0.0174533f); odoY += dd * sinf(hdg * 0.0174533f); } }
    float g = 0; bool ok = mpuOk && readGz(g) && fabsf(g) < 1990;
    float hPrev = hdg;
    if (ok) { gz = cfg.gsgn * (g - bgz); hdg += gz * dt; gyroFail = 0; }
    else {
      gz = dEnc / dt; hdg += dEnc;
      if (mpuOk && ++gyroFail > 30) { mpuOk = false; Serial.println("!! MPU lost repeatedly -> switching to encoder heading"); }
    }
    { static float pL = 0, pR = 0; static uint32_t tw = 0; uint32_t nw = micros();   // wheel speed every >= 8 ms
      if (nw - tw >= 8000) { float dw = (nw - tw) * 1e-6f, a = mmL(), b = mmR();
        if (dw < 0.1f) { vL = 0.5f * vL + 0.5f * (a - pL) / dw; vR = 0.5f * vR + 0.5f * (b - pR) / dw; }
        pL = a; pR = b; tw = nw; } }
    if (tracing) {
      if (millis() - tSpin > 3000) { tSpin = millis(); spinAcc = 0; }
      // C3.9: only count rotation when TURNING NEARLY IN PLACE (> 1 deg / mm, radius < 6 cm). The old version also counted rolling around small circles
      //  (R 15 cm, 0.6 m/s = 690 deg / 3 s) -> wrongly stopped inside the circle cluster while rolling around and searching for the exit.
      if (fabsf(hdg - hPrev) > 1.0f * fabsf(ddS)) spinAcc += fabsf(hdg - hPrev);
      if (spinAcc > 720 && !spinStop) { spinStop = true; aborted = true; }
    }
  }
  traceTick();
  vlPoll();
  if (pressed() >= 0) aborted = true;
}
void waitMs(uint32_t ms) { uint32_t t0 = millis(); while (millis() - t0 < ms && !aborted) update(); }
