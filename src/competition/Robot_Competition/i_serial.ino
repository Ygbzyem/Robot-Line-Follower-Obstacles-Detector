// ---------- serial ----------
// WHEEL SPEED MEASUREMENT (command wcal): the robot drives STRAIGHT on the floor at direct PWM -> vfull = speed at 100%, dband = dead band.
// The weaker wheel shows clearly (%).
void wheelCal() {
  // C3.16: TWO-POINT measurement. Above the start-up dead band the speed is a straight line of PWM (floor test 25/11:
  // 40/60/80/100 % -> 330/695/1150/1583 mm/s, nothing below ~28 %), so 50 % x 2 read ~35 % low. Now: 50 % for 1.0 s, then 80 % for 1.3 s,
  // (C3.17: 40 % instead of 50 %) average the last 0.4 s of each, fit the line -> vfull (speed at 100 %) and dband (% where the line hits 0). Needs ~2.5 m clear ahead.
  wifiStop(); uiBusy("WHEEL CAL", "PUT ROBOT ON FLOOR", "2.5 m clear ahead");
  Serial.println("\nWCAL: robot on the FLOOR, >= 2.5 m clear ahead. Starting in 2 s...");
  beep(2); delay(2000);
  // C3.17: 50 -> 40 % (the speed curve bends below ~60 %: 50/80 gave dband 33 -> too much PWM at low speed)
  const float P[2] = {40.0f, 80.0f}; const uint32_t RUN_MS[2] = {1100, 1400}, AVG_MS = 400;
  float spd[2][2]; aborted = false;
  Serial.println("  pct  t(ms)  left  right (mm/s)");
  for (int k = 0; k < 2; k++) {
    float sL = 0, sR = 0, s1 = 0, s2 = 0, pL = 0, pR = 0; int n = 0, n1 = 0, n2 = 0, pn = 0;
    uint32_t t0 = millis(), tP = 0;
    while (millis() - t0 < RUN_MS[k] && !aborted) {
      update(); drive(P[k], P[k]);
      uint32_t t = millis() - t0;
      pL += vL; pR += vR; pn++;
      if (t - tP >= 100) { Serial.printf("  %3.0f  %5lu %5.0f %6.0f\n", P[k], (unsigned long)t, pL / pn, pR / pn); pL = pR = 0; pn = 0; tP = t; }
      if (t > RUN_MS[k] - AVG_MS) {
        sL += vL; sR += vR; n++;
        if (t < RUN_MS[k] - AVG_MS / 2) { s1 += vL + vR; n1++; } else { s2 += vL + vR; n2++; }
      }
      delay(2);
    }
    if (n < 10) { brake(); delay(150); coast(); Serial.println("!! Stopped midway -> NOT saved"); return; }
    spd[k][0] = sL / n; spd[k][1] = sR / n;
    Serial.printf("At %.0f%%: LEFT %.0f mm/s, RIGHT %.0f mm/s (diff %.0f%%)\n", P[k], spd[k][0], spd[k][1],
                  100.0f * (spd[k][0] - spd[k][1]) / max(1.0f, (spd[k][0] + spd[k][1]) / 2));
    if (n1 > 5 && n2 > 5 && s2 / n2 > 1.03f * (s1 / n1)) Serial.printf("!! Speed still rising at %.0f%% -> result a bit low (more space? wheel slip?)\n", P[k]);
  }
  brake(); delay(200); coast();
  char l1[24], l2[24];
  float a = 0.5f * (spd[0][0] + spd[0][1]), b = 0.5f * (spd[1][0] + spd[1][1]);
  snprintf(l1, sizeof l1, "%.0f / %.0f mm/s", a, b);
  float slope = (b - a) / (P[1] - P[0]), db = slope > 1 ? P[0] - a / slope : -1, vf = slope * (100.0f - db);
  if (min(spd[0][0], spd[0][1]) < 50 || db < 0 || db > 50 || vf < 300) {
    Serial.printf("!! Odd result (slope %.1f mm/s per %%, dband %.1f) -> wheels not turning / encoder direction ('cprcnt', sgnL/sgnR) -> NOT saved\n", slope, db);
    uiBusy("WHEEL CAL ERROR", l1, "check encoder"); beep(1, 600); delay(1500); return;
  }
  cfg.vfull = vf; cfgSave(); dBand = db; prefs.putFloat("db", dBand);
  snprintf(l2, sizeof l2, "vfull %.0f db %.0f", cfg.vfull, dBand); uiBusy("WHEEL CAL OK", l1, l2);
  Serial.printf("=> SAVED vfull %.0f mm/s (100%%), dband %.1f %%. Wheel speed PID: %s\n", cfg.vfull, dBand, cfg.wpid ? "ON" : "OFF (type wpid 1)");
  Serial.println("   vfull changed a lot? the speed / kp / kd percentages now mean different real speeds -> scale them by old vfull / new vfull");
  beep(3); delay(1500);
}
void info() {
  Serial.printf("kp %.2f kd %.3f sp %d vmax %d | obs %.0f lat %.0f pass %.0f sens %.0f fin %.0f nobs %d side %s pref %s\n",
    cfg.kp, cfg.kd, cfg.base, cfg.vmax, cfg.obs, cfg.lat, cfg.pass, cfg.sensAx, cfg.finMin, cfg.nobs,
    cfg.side ? "RIGHT" : "LEFT", cfg.pref ? "RIGHT" : "LEFT");
  Serial.printf("aout %.0f aback %.0f | avoid %s: out %.0f par %.0f | wifi %d\n", cfg.aout, cfg.aback, cfg.avMode == 2 ? "FLOW" : cfg.avMode ? "MANUAL" : "AUTO", cfg.outMm, cfg.parMm, cfg.wifi);
  Serial.printf("cpr %.0f wheel %.1f track %.0f | calib %s black %s flip %d | enc %+d %+d gyro %+d | MPU %s VL53 %s\n",
    cfg.cpr, cfg.wheel, cfg.track, cfg.calOk ? "OK" : "NO", cfg.blackHigh ? "high" : "low", cfg.flip,
    cfg.sgnL, cfg.sgnR, cfg.gsgn, mpuOk ? "OK" : "NO", vlOk ? "OK" : "NO");
  Serial.printf("mask %d (manual off:", cfg.maskBits);
  bool any = false; for (int i = 0; i < 8; i++) if (cfg.maskBits >> i & 1) { Serial.printf(" D%d", i + 1); any = true; }
  Serial.printf("%s) | auto %d (auto-disable stuck channels while running) | jmode %d | cspd %.0f | fgo %.0f (stop mid finish box)\n", any ? "" : " no", cfg.noAuto ? 0 : 1, cfg.jMode, cfg.cornerSpd, cfg.finGo);
  Serial.printf("v3.2+: lag %.0f ms | wpid %d (%s) vfull %.0f dband %.1f wkp %.2f wki %.1f | alat %.0f | curve %d (%s)\n", cfg.sdly, cfg.wpid,
    wpidOk() ? "RUNNING" : cfg.wpid ? "NO wcal -> not active" : "off", cfg.vfull, dBand, cfg.wkp, cfg.wki, cfg.alat, cfg.curveOld ? 0 : 1, cfg.curveOld ? "curves like 90-degree corners" : "curve: straight + turn now");
  Serial.printf("v3.6 cornering: brake %.2f | kpb %.2f | piv %.1f %s | uturn %d | avscan %d | jnmode %d | cluster %d | vclust %d | pclust %d\n", cfg.brakeK, cfg.kpBoost, cfg.pivE, cfg.pivE > 0 ? "(pivot when near the edge)" : "(off)", cfg.cornerMode, cfg.avScan, cfg.jnMode, cfg.clusterMode, cfg.vCluster, cfg.pCluster);
}
void i2cScan() {
  Serial.print("I2C scan:"); int n = 0;
  for (uint8_t a = 1; a < 127; a++) { Wire.beginTransmission(a); if (Wire.endTransmission() == 0) { Serial.printf(" 0x%02X", a); n++; } }
  Serial.println(n ? "" : " NOTHING FOUND");
}
bool quietCmd = false;   // loading several commands at once (split by ';') -> do not save / print each command
void doCmd(String s);
// v3.3 EXPORT PARAMETERS: print 1 line containing ALL current parameters. Copy that line:
//   - paste it back into the Serial Monitor (1 line, Enter) -> everything is reloaded
//   - paste it into USER_CFG (Robot_Competition.ino) -> these values become the defaults of the next build
// C3.17: the parameter line is built once, printed on Serial ('export') and shown on the web page (no USB cable on the track)
String cfgLine() {
  char b[1100]; int n = 0;
  n += snprintf(b + n, sizeof b - n, "kp %g;kd %g;sp %d;vmax %d;cspd %g;vfast %g;mpre %g;tlead %g;jmode %d;pref %d;mask %d;auto %d;",
    cfg.kp, cfg.kd, cfg.base, cfg.vmax, cfg.cornerSpd, cfg.mFast, cfg.mPre, cfg.turnLead, cfg.jMode, cfg.pref, cfg.maskBits, cfg.noAuto ? 0 : 1);
  n += snprintf(b + n, sizeof b - n, "cpr %g;wheel %g;track %g;sens %g;fin %g;fgo %g;vk %g;",
    cfg.cpr, cfg.wheel, cfg.track, cfg.sensAx, cfg.finMin, cfg.finGo, cfg.vcal);
  n += snprintf(b + n, sizeof b - n, "obs %g;lat %g;pass %g;nobs %d;side %d;avmode %d;aout %g;aback %g;out %g;par %g;vout %g;vpar %g;vret %g;vturn %g;retm %d;",
    cfg.obs, cfg.lat, cfg.pass, cfg.nobs, cfg.side, cfg.avMode, cfg.aout, cfg.aback, cfg.outMm, cfg.parMm, cfg.spdOut, cfg.spdPar, cfg.spdRet, cfg.spdTurn, cfg.retMode);
  snprintf(b + n, sizeof b - n, "brev %g;bms %g;dec %g;roled %d;wifi %d;lag %g;wpid %d;wkp %g;wki %g;alat %g;vfull %g;curve %d;brake %g;kpb %g;piv %g;uturn %d;avscan %d;jnmode %d;cluster %d;vclust %d;pclust %d;dband %g",
    cfg.brkRev, cfg.brkMs, cfg.decMm, cfg.runOled, cfg.wifi, cfg.sdly, cfg.wpid, cfg.wkp, cfg.wki, cfg.alat, cfg.vfull, cfg.curveOld ? 0 : 1, cfg.brakeK, cfg.kpBoost, cfg.pivE, cfg.cornerMode, cfg.avScan, cfg.jnMode, cfg.clusterMode, cfg.vCluster, cfg.pCluster, dBand);
  return String(b);
}
void exportCfg() {
  Serial.println("\n== CURRENT PARAMETERS (copy the WHOLE line below, paste it back here to load; or paste into USER_CFG at the top of the code) ==");
  Serial.println(cfgLine());
  Serial.println("(Sensor calibration is NOT in this line -> after changing the sensor bar always run 'cal')");
}
// 1 line, several commands "kp 14;kd 0.35;sp 80" -> run in order, save once
void runCmdLine(String s, bool verbose) {
  s.trim(); if (s.startsWith("load ")) s = s.substring(5); else if (s.startsWith("nap ")) s = s.substring(4);   // "nap" = old name
  if (s.indexOf(';') < 0) { quietCmd = !verbose; doCmd(s); quietCmd = false; return; }
  quietCmd = true; int a = 0;
  while (a <= (int)s.length()) {
    int b = s.indexOf(';', a); if (b < 0) b = s.length();
    String part = s.substring(a, b); part.trim(); if (part.length()) doCmd(part);
    a = b + 1;
  }
  quietCmd = false;
  if (verbose) { cfgSave(); Serial.println("=> LOADED + SAVED"); info(); }
}
void handleSerial() {
  if (!Serial.available()) return;
  String s = Serial.readStringUntil('\n'); s.trim();
  runCmdLine(s, true);
}
// Accept the original command names so parameter lines exported by older firmware still load.
String legacyKey(const String &k) {
  static const char *const MAP[][2] = {{"xuat", "export"}, {"ham", "brake"}, {"tre", "lag"}, {"dem", "cprcnt"}, {"cong", "curve"}, {"cum", "cluster"}, {"vcum", "vclust"}, {"pcum", "pclust"}, {"qd", "uturn"}, {"nedo", "avscan"}, {"ngare", "jnmode"}, {"nhieu", "noise"}, {"mapxoa", "mapclr"}};
  for (auto &m : MAP) if (k == m[0]) return m[1];
  return k;
}
void doCmd(String s) {
  char c[8] = {0}; float v = 0; int n = sscanf(s.c_str(), "%7s %f", c, &v);
  if (n < 1) return;
  String k = legacyKey(String(c)); bool set = n == 2;
  if      (k == "kp" && set) cfg.kp = v;
  else if (k == "kd" && set) cfg.kd = v;
  else if (k == "sp" && set) cfg.base = constrain((int)v, 10, 100);
  else if (k == "vmax" && set) cfg.vmax = constrain((int)v, 10, 100);
  else if (k == "obs" && set) cfg.obs = v;
  else if (k == "lat" && set) cfg.lat = v;
  else if (k == "pass" && set) cfg.pass = v;
  else if (k == "sens" && set) cfg.sensAx = v;
  else if (k == "fin" && set) cfg.finMin = v;
  else if (k == "nobs" && set) cfg.nobs = constrain((int)v, 0, 20);
  else if (k == "side" && set) cfg.side = v != 0;
  else if (k == "pref" && set) cfg.pref = v != 0;
  else if (k == "jmode" && set) cfg.jMode = v != 0;
  else if (k == "mask" && set) { cfg.maskBits = constrain((int)v, 0, 255); for (int i = 0; i < 8; i++) sStuck[i] = false; }
  else if (k == "mode" && set) { runMode = constrain((int)v, 0, 2); Serial.printf("MODE: %s\n", MODEN[runMode]); return; }
  else if (k == "vfast" && set) cfg.mFast = constrain(v, 20.0f, 100.0f);
  else if (k == "mpre" && set) cfg.mPre = constrain(v, 50.0f, 800.0f);
  else if (k == "map") { mapPrint(); return; }
  else if (k == "mapclr") { mapClear(); Serial.println("Map CLEARED"); return; }
  else if (k == "lag" && set) cfg.sdly = constrain(v, 0.0f, 80.0f);
  else if (k == "wpid" && set) cfg.wpid = v != 0;
  else if (k == "wkp" && set) cfg.wkp = constrain(v, 0.0f, 5.0f);
  else if (k == "wki" && set) cfg.wki = constrain(v, 0.0f, 30.0f);
  else if (k == "alat" && set) cfg.alat = constrain(v, 0.0f, 20000.0f);
  else if (k == "vfull" && set) cfg.vfull = constrain(v, 0.0f, 5000.0f);
  else if (k == "dband" && set) { dBand = constrain(v, 0.0f, 50.0f); prefs.putFloat("db", dBand); }
  else if (k == "wcal") { wheelCal(); return; }
  else if (k == "curve" && set) cfg.curveOld = v == 0;
  else if (k == "brake" && set) cfg.brakeK = constrain(v, 0.0f, 0.95f);
  else if (k == "kpb" && set) cfg.kpBoost = constrain(v, 1.0f, 2.0f);
  else if (k == "piv" && set) cfg.pivE = constrain(v, 0.0f, 3.5f);
  else if (k == "uturn" && set) cfg.cornerMode = v != 0;
  else if (k == "cluster" && set) cfg.clusterMode = v != 0;
  else if (k == "vclust" && set) cfg.vCluster = constrain((int)v, 20, 100);
  else if (k == "pclust" && set) cfg.pCluster = constrain((int)v, 0, 2);
  else if (k == "xv") Serial.println("C3: 'xv' REMOVED (pivot at corner apex). Anti U-turn: uturn 1 / uturn 0");
  else if (k == "avscan" && set) cfg.avScan = v != 0;
  else if (k == "jnmode" && set) cfg.jnMode = v != 0;
  else if (k == "fgo" && set) cfg.finGo = constrain(v, 0.0f, 600.0f);
  else if (k == "auto" && set) { cfg.noAuto = v == 0; for (int i = 0; i < 8; i++) sStuck[i] = false; }
  else if (k == "cpr" && set) cfg.cpr = v;
  else if (k == "wheel" && set) cfg.wheel = v;
  else if (k == "track" && set) cfg.track = v;
  else if (k == "aout" && set) cfg.aout = constrain(v, 30.0f, 90.0f);
  else if (k == "aback" && set) cfg.aback = constrain(v, 20.0f, 90.0f);
  else if (k == "avmode" && set) cfg.avMode = constrain((int)v, 0, 3);   // 0 auto | 1 manual | 2 manual FLOWING (v3.5) | 3 ARC, no stops (C3.19)
  else if (k == "out" && set) cfg.outMm = constrain(v, 30.0f, 800.0f);
  else if (k == "par" && set) cfg.parMm = constrain(v, 0.0f, 1000.0f);
  else if (k == "vout" && set) cfg.spdOut = constrain(v, 20.0f, 100.0f);
  else if (k == "vpar" && set) cfg.spdPar = constrain(v, 20.0f, 100.0f);
  else if (k == "vret" && set) cfg.spdRet = constrain(v, 20.0f, 100.0f);
  else if (k == "vturn" && set) cfg.spdTurn = constrain(v, 25.0f, 100.0f);
  else if (k == "brev" && set) cfg.brkRev = constrain(v, 0.0f, 100.0f);
  else if (k == "bms" && set) cfg.brkMs = constrain(v, 0.0f, 300.0f);
  else if (k == "dec" && set) cfg.decMm = constrain(v, 0.0f, 300.0f);
  else if (k == "retm" && set) cfg.retMode = v != 0;
  else if (k == "roled" && set) cfg.runOled = v != 0;
  else if (k == "cspd" && set) cfg.cornerSpd = constrain(v, 20.0f, 100.0f);
  else if (k == "tlead" && set) cfg.turnLead = constrain(v, 0.0f, 150.0f);
  else if (k == "wifi" && set) { cfg.wifi = v != 0; if (!cfg.wifi) wifiStop(); }
  else if (k == "log") { logToSerial(); return; }
  else if (k == "vk" && set) cfg.vcal = constrain(v, 0.5f, 2.0f);
  else if (k == "export") { exportCfg(); return; }
  else if (k == "vcal" && set) { float r = readVbat() / cfg.vcal; if (r > 1) cfg.vcal = v / r; }
  else if (k == "cprcnt") {          // measure CPR: type cprcnt -> turn one wheel by hand exactly 10 turns -> type cprcnt again
    static bool counting = false; static int32_t l0 = 0, r0 = 0;
    if (!counting) { counting = true; l0 = rawL; r0 = rawR;
      Serial.println("PULSE COUNT: mark the wheel, turn it by hand EXACTLY 10 TURNS (1 or both wheels), then type cprcnt"); }
    else { counting = false;
      long dl = labs((long)(rawL - l0)), dr = labs((long)(rawR - r0));
      Serial.printf("Left %ld pulses -> %.1f /turn | Right %ld pulses -> %.1f /turn\n", dl, dl / 10.0f, dr, dr / 10.0f);
      float c = (dl > 500 && dr > 500) ? (dl + dr) / 20.0f : max(dl, dr) / 10.0f;
      if (c > 50) { cfg.cpr = c; cfgSave(); Serial.printf("=> SAVED cpr %.0f\n", c); }
      else Serial.println("!! Too few pulses: encoder not counting (check wires 21/47, 48/1)");
    }
    return;
  }
  else if (k == "cal") { calibrate(); return; }
  else if (k == "go") { runCourse(); return; }
  else if (k == "scan") { i2cScan(); return; }
  else if (k == "info") { info(); return; }
  else if (k == "reset") { cfgDefault(); cfgSave(); Serial.println("Reset to defaults -> RECALIBRATE"); info(); return; }
  else if (k == "flip") { cfg.flip ^= 1; cfg.calOk = 0; cfgSave(); Serial.println("Channel order reversed -> RECALIBRATE"); return; }
  else if (k == "btn") {
    Serial.println("Button states 10 s (1 = released, 0 = pressed):"); uint32_t t0 = millis(); int last = -1;
    while (millis() - t0 < 10000) { int st = 0; for (int i = 0; i < 3; i++) st |= digitalRead(BTN[i]) << i;
      if (st != last) { last = st; Serial.printf("  START=%d SET=%d MODE=%d\n", st & 1, (st >> 1) & 1, (st >> 2) & 1); } delay(10); }
    return;
  }
  else if (k == "raw") {
    wifiStop();
    Serial.println("8 channels for 5 s:"); uint32_t t0 = millis();
    while (millis() - t0 < 5000) { readLine(); vlPoll();
      for (int i = 0; i < 8; i++) Serial.printf("%c", val[i] > 0.5f ? '#' : '.');
      Serial.printf("  pos %+5.2f black %d branches %d %s | vl %u mm | yaw %.1f\n", pos, nBlack, nBlob, junc ? "JUNC" : "", vlMM, heading());
      for (uint32_t t1 = millis(); millis() - t1 < 150;) update(); }
    return;
  }
  else if (k == "noise") {
    // SENSOR NOISE TEST: robot on WHITE floor (no line), WHEELS LIFTED. 4 s motors off, then 4 s motors at 50%.
    // A channel reporting "black" on white floor -> wrong height / sees an object / loose wire. Wrong only with motors running -> electrical noise.
    wifiStop();
    Serial.println("\n== NOISE TEST: robot on WHITE floor, LIFT BOTH WHEELS off the ground ==");
    for (int ph = 0; ph < 2; ph++) {
      uint16_t mn[8], mx[8]; uint32_t nb[8] = {0}, n = 0; double sm[8] = {0};
      for (int i = 0; i < 8; i++) { mn[i] = 4095; mx[i] = 0; }
      if (ph) { Serial.println("-- motor RUN 50% (4 s) --"); drive(50, 50); } else Serial.println("-- motor OFF (4 s) --");
      uint32_t t0 = millis();
      while (millis() - t0 < 4000) {
        for (int i = 0; i < 8; i++) {
          uint16_t r = analogRead(LPIN[cfg.flip ? 7 - i : i]);
          mn[i] = min(mn[i], r); mx[i] = max(mx[i], r); sm[i] += r;
          float span = max(1, (int)cfg.lmax[i] - (int)cfg.lmin[i]);
          float v = constrain(((int)r - (int)cfg.lmin[i]) / span, 0.0f, 1.0f); if (!cfg.blackHigh) v = 1 - v;
          if (v > 0.5f) nb[i]++;
        }
        n++; update();
      }
      coast();
      Serial.println("  ch | mean | min - max (swing) | % BLACK | white/black cal");
      for (int i = 0; i < 8; i++) {
        float pb = 100.0f * nb[i] / max(1UL, (unsigned long)n);
        Serial.printf("  D%d  |   %4.0f     | %4u - %4u (%4u)    | %5.1f %%  | %u / %u %s\n", i + 1, sm[i] / max(1UL, (unsigned long)n), mn[i], mx[i], mx[i] - mn[i], pb,
                      cfg.lmin[i], cfg.lmax[i], pb > 2 ? (ph ? " <- WRONG with motors running: ELECTRICAL NOISE" : " <- WRONG even with motors off: HEIGHT / LIGHT / FLOOR") : "");
      }
      delay(300);
    }
    Serial.println("Conclusion: wrong only with motors running -> electrical noise (twist wires, 100nF caps, separate motor wires). Wrong even when off -> clean channels, adjust height, shield light.");
    return;
  }
  else { Serial.println("Commands: kp kd sp vmax obs lat pass sens fin nobs side pref cpr wheel track vcal aout aback avmode out par vout vpar vret vturn brev bms dec retm tlead roled cspd jmode mask auto fgo mode vfast mpre wifi | lag wpid wkp wki vfull dband alat wcal curve brake kpb piv uturn avscan jnmode cluster vclust pclust | export (print all parameters) | map mapclr | log cprcnt cal go raw noise info btn scan flip reset"); return; }
  if (!quietCmd) { cfgSave(); info(); }
}
