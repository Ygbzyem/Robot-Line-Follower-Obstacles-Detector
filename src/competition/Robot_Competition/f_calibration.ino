// ---------- screen hooks (defined in the UI section) ----------
void uiBusy(const char* title, const char* l1, const char* l2);
void wifiStop();
void logToSerial();
void uiGo();
void uiRun(float tS, float dMm, float spd, const char* st);
void uiRunStep();
float readVbat();
int calGood = -1;
struct Res { bool has; char why[24]; float t, d, v; int obs, lost, junc; } res = {false, "", 0, 0, 0, 0, 0, 0};
void uiAfterRun();
void uiAfterCal();
// ---------- calibration (with self-learned encoder + gyro signs) ----------
void calibrate() {
  wifiStop();
  Serial.println("\n=== CALIBRATION: robot sweeps over the line for 5 s (sensor bar must be ON THE LINE) ===");
  uiBusy("CALIBRATE", "Robot turning", "over the line ~5 s");
  beep(1, 150); delay(800);
  uint16_t mn[8], mx[8], pv[8]; double sum[8] = {0}; uint32_t n = 0;
  for (int i = 0; i < 8; i++) { mn[i] = 4095; mx[i] = 0; pv[i] = 0xFFFF; }
  int32_t l0 = rawL, r0 = rawR; double gsum = 0; int gn = 0; bool first = true;
  const float seq[5][2] = {{1, 350}, {-1, 700}, {1, 700}, {-1, 700}, {1, 350}};   // +1 = turn RIGHT
  for (auto &st : seq) {
    uint32_t t0 = millis();
    while (millis() - t0 < (uint32_t)st[1]) {
      drive(st[0] * 28, -st[0] * 28);
      for (int i = 0; i < 8; i++) { uint8_t pn = LPIN[cfg.flip ? 7 - i : i]; uint32_t a = 0; for (int k = 0; k < 4; k++) a += analogRead(pn);
        uint16_t r = a / 4; sum[i] += r;   // mean of 4 samples, same as while running
        // v3.2: min/max must hold for >= 2 CONSECUTIVE reads -> one noise spike (e.g. at motor start) does not corrupt the level / invert black-white
        if (pv[i] != 0xFFFF) { mn[i] = min(mn[i], max(r, pv[i])); mx[i] = max(mx[i], min(r, pv[i])); }
        pv[i] = r; }
      if (first && mpuOk) { float g; if (readGz(g)) { gsum += g - bgz; gn++; } }
      n++; delay(2);
    }
    if (first) {   // step 1: turn RIGHT -> left wheel forward, right wheel backward, gyro (CCW positive) must be NEGATIVE
      int32_t dl = rawL - l0, dr = rawR - r0;
      if (labs(dl) > 30) cfg.sgnL = dl > 0 ? 1 : -1; else Serial.println("  !! LEFT encoder not counting");
      if (labs(dr) > 30) cfg.sgnR = dr < 0 ? 1 : -1; else Serial.println("  !! RIGHT encoder not counting");
      if (gn > 20) cfg.gsgn = (gsum / gn) < 0 ? 1 : -1;
      Serial.printf("  encoder sign L %+d R %+d | gyro sign %+d\n", cfg.sgnL, cfg.sgnR, cfg.gsgn);
      first = false;
    }
  }
  brake(); delay(150); coast();
  int good = 0, highVotes = 0; uint8_t badMask = 0;
  for (int i = 0; i < 8; i++) {
    float mean = sum[i] / max<uint32_t>(n, 1);
    if (mx[i] - mn[i] > 300) good++;
    if (mean < (mn[i] + mx[i]) / 2.0f) highVotes++;
    bool bad = mx[i] - mn[i] < 150 || mn[i] >= 4090 || mx[i] <= 5;   // v2.9.5: channel value NOT changing (loose wire / stuck at 4095) -> do NOT save wrong numbers
    bool oldOk = cfg.calOk && cfg.lmax[i] - cfg.lmin[i] >= 150;
    if (!bad) { cfg.lmin[i] = mn[i]; cfg.lmax[i] = mx[i]; }
    Serial.printf("  D%d: min %4u max %4u diff %4u %s\n", i + 1, mn[i], mx[i], mx[i] - mn[i],
                  bad ? (oldOk ? "<-- ERROR: value NOT changing (check wire) - KEEP old value" : "<-- ERROR: value NOT changing (check wire / channel)") : mx[i] - mn[i] > 300 ? "" : "<-- WEAK");
    if (bad) badMask |= 1 << i;
  }
  cfg.blackHigh = highVotes >= 4;
  cfg.calOk = good >= 7;
  if (badMask) { Serial.print("!! FAULTY CHANNELS DURING CALIBRATION:"); for (int i = 0; i < 8; i++) if (badMask >> i & 1) Serial.printf(" D%d", i + 1);
    Serial.println("  -> fix the wiring then recalibrate, or disable the channel with the mask command"); beep(3, 120); }
  Serial.printf("=> %d/8 channels good, black = %s -> %s\n", good, cfg.blackHigh ? "HIGH" : "LOW", cfg.calOk ? "PASS, saved" : "FAIL");
  cfgSave(); calGood = good;
  uiAfterCal();
  if (cfg.calOk) beep(2); else beep(1, 600);
}
