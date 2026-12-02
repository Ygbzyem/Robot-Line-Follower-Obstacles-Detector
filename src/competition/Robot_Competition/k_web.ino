// =====================================================================
//         WIFI: read the log + edit parameters from a phone (no USB cable needed)
// =====================================================================
WebServer web(80);
void wifiStart() {
  if (wifiOn || !cfg.wifi) return;
  WiFi.mode(WIFI_AP); WiFi.softAP("LINE-ROBOT", "12345678");
  WiFi.setTxPower(WIFI_POWER_8_5dBm);           // low TX power (enough for a phone next to the robot) -> less noise on the 3V3 supply
  web.begin(); wifiOn = true; dirty = true;
  Serial.println("WiFi ON: network LINE-ROBOT, pass 12345678, open 192.168.4.1");
}
void wifiStop() {
  if (!wifiOn) return;
  web.stop(); WiFi.softAPdisconnect(true); WiFi.mode(WIFI_OFF); wifiOn = false;
  delay(150);                                    // let WiFi release ADC2 (4 line channels D1..D4 use ADC2)
  for (int k = 0; k < 4; k++) for (int i = 0; i < 4; i++) analogRead(LPIN[i]);   // discard a few reads so ADC2 settles
}
// print the whole log (parameters + results + events + 50 ms table) through out()
template <class F> void writeLog(F out) {
  char b[160];
  snprintf(b, sizeof b, "LINE ROBOT C3.33 v1.0.0 | battery %.2f V | MPU %s VL53 %s\n", vbat, mpuOk ? "OK" : "NO", vlOk ? "OK" : "NO"); out(b);
  snprintf(b, sizeof b, "kp %.2f kd %.3f sp %d vmax %d | cpr %.0f wheel %.1f track %.0f sens %.0f fin %.0f\n",
           cfg.kp, cfg.kd, cfg.base, cfg.vmax, cfg.cpr, cfg.wheel, cfg.track, cfg.sensAx, cfg.finMin); out(b);
  snprintf(b, sizeof b, "obs %.0f lat %.0f pass %.0f aout %.0f aback %.0f nobs %d side %s | enc %+d %+d gyro %+d\n",
           cfg.obs, cfg.lat, cfg.pass, cfg.aout, cfg.aback, cfg.nobs, cfg.side ? "RIGHT" : "LEFT", cfg.sgnL, cfg.sgnR, cfg.gsgn); out(b);
  snprintf(b, sizeof b, "lag %.0f ms | wpid %d vfull %.0f (%s) | curve %d | alat %.0f\n", cfg.sdly, cfg.wpid, cfg.vfull, wpidOk() ? "PID active" : "PID off", cfg.curveOld ? 0 : 1, cfg.alat); out(b);
  snprintf(b, sizeof b, "90-degree cspd %.0f | junction jmode %d pref %s | mask %d | fgo %.0f | stuck channels last run:", cfg.cornerSpd, cfg.jMode, cfg.pref ? "RIGHT" : "LEFT", cfg.maskBits, cfg.finGo); out(b);
  if (!stuckEv) out(" no\n"); else { for (int i = 0; i < 8; i++) if (stuckEv >> i & 1) { snprintf(b, sizeof b, " D%d", i + 1); out(b); } out("  <- clean/resolder/adjust height\n"); }
  snprintf(b, sizeof b, "last run mode: %s | map: %s %d points %.1f m (demo %.2f s) | vfast %.0f mpre %.0f\n", MODEN[runMode], mapOk ? "YES" : "NO", nNode, mapLen / 1000, mapT, cfg.mFast, cfg.mPre); out(b);
  snprintf(b, sizeof b, "ADC2 read errors (=0) in the last run: %lu times %s\n", (unsigned long)adc2Zero, adc2Zero > 20 ? "<- WiFi/ADC2 problem" : "(OK)"); out(b);
  snprintf(b, sizeof b, "calibration (white-black diff per channel, < 300 = WEAK channel): %u %u %u %u %u %u %u %u\n",
           cfg.lmax[0] - cfg.lmin[0], cfg.lmax[1] - cfg.lmin[1], cfg.lmax[2] - cfg.lmin[2], cfg.lmax[3] - cfg.lmin[3],
           cfg.lmax[4] - cfg.lmin[4], cfg.lmax[5] - cfg.lmin[5], cfg.lmax[6] - cfg.lmin[6], cfg.lmax[7] - cfg.lmin[7]); out(b);
  if (!res.has) { out("No run yet.\n"); return; }
  snprintf(b, sizeof b, "VL53 last run: %lu reads, NEAREST object %u mm (obs %.0f -> %s)\n", (unsigned long)vlN, vlMinRun, cfg.obs,
           !vlOk ? "VL53 NOT STARTED" : vlN == 0 ? "NOTHING READ - check wiring / I2C" : vlMinRun >= 8190 ? "NOTHING SEEN - VL53 covered / pointing up / down at floor?" : vlMinRun < cfg.obs ? "object already within avoid range" : "object not yet inside obs range"); out(b);
  snprintf(b, sizeof b, "LAST AVOID (%s): VL53 saw object at %.0f mm | out angle %.0f | diagonal %.0f (lateral %.0f) | parallel %.0f",
           cfg.avMode == 2 ? "FLOW" : cfg.avMode ? "MANUAL" : "AUTO", avGap, avAng, avOut, avLat, avPass); out(b);
  snprintf(b, sizeof b, " | SLIP after straight: diagonal out %.0f, parallel %.0f mm", avOverOut, avOverPar); out(b);
  snprintf(b, sizeof b, " | WRONG TURN ANGLE: out %+.0f, parallel %+.0f, back %+.0f deg | back to line: %s", avE1, avE3, avE5, cfg.retMode ? "STOP-ALIGN-TURN" : "FOLLOW DIRECTLY"); out(b);
  if (!cfg.avMode) { snprintf(b, sizeof b, " | brick measured width ~%.0f (%s)", 2 * avHalfW, avLen < 150 ? "ACROSS" : "READ"); out(b); }
  out("\n");
  snprintf(b, sizeof b, "RESULT: %s | %.2f s | %.0f mm | %.2f m/s | %d obstacles | %d line losses\n", res.why, res.t, res.d, res.v, res.obs, res.lost); out(b);
  if (nCx == 0) out("CIRCLE CLUSTER: arc mode never started (no 'E')\n");
  for (int i = max(0, nCx - 4); i < nCx; i++) { out(cxLog[i % 4]); out("\n"); }
  out("EVENTS (E circle cluster: follow the arcs, e circle exit line found, K 90-degree corner seen, L line lost, O obstacle met, P start: drive straight out of the black box, H hexagon cluster: main heading locked, 1/4/5/7 avoid step started (7 = arc to find line), T line seen while avoiding, M follow line while moving, G line seen mid-way -> follow now, C line caught (old way: stop-center-turn), X avoid saw no line, Z failed to catch line, R back up to find line (overshot), V spinning stopped, o avoid done, F finish, u ignore U-TURN line in cluster, q line lost on curve -> straight + turn now, W avoid: crossed the line -> drive onto it then turn, D avoid: following backward -> turn 180, B avoid: too close to brick -> back up, m turn by MAP, x map mismatch -> off, g line lost in the middle -> go straight to re-catch (dashed line), > < chose turn RIGHT/LEFT, reason: b branch seen on 1 side, n T-junction by preference, f unclear):\n");
  snprintf(b, sizeof b, "  (%d junctions J, %d line losses L; important events below, J omitted)\n", cntJ, cntL); out(b);
  for (int i = 0; i < evCount(); i++) { const Ev &e = evAt(i); if (e.c == 'J') continue; snprintf(b, sizeof b, "  %c %6.0f mm %6.2f s  heading %+7.1f  black %u\n", e.c, e.d, e.t, e.h, e.nb); out(b); }
  out("TABLE 50ms: t(s) d(mm) pos(-3.5..3.5, -- = lost) spd(%) step(P start,L line,J junction,K back to corner,S search,1-7 avoid,M follow line,G grab now,C catch line) black vl(mm) heading(deg) 8ch(D1..D8, # = black)\n");
  int first = nTr > NTR ? nTr - NTR : 0;
  if (first) { snprintf(b, sizeof b, "  (only the last %d rows kept = last 35 s of the run)\n", NTR); out(b); }
  for (int i = first; i < nTr; i++) {
    const Tr &r = tr[i % NTR]; char ps[8];
    if (r.p == 127) snprintf(ps, sizeof ps, "  -- "); else snprintf(ps, sizeof ps, "%+5.1f", r.p / 10.0f);
    char mk[9]; for (int k = 0; k < 8; k++) mk[k] = (r.m >> k) & 1 ? '#' : '.'; mk[8] = 0;
    snprintf(b, sizeof b, "%6.2f %6ld %s %3u %c %u %4u %+7.1f %s\n", r.t / 100.0f, (long)r.d, ps, r.v, r.ph, r.nb, r.vl > 2000 ? 0 : r.vl, r.h / 10.0f, mk); out(b);
  }
  if (nCap > 0) {
    snprintf(b, sizeof b, "CAPTURE 2mm (%s): d(mm) heading(deg) D1..D8 analog 0-F (F = black)\n", capTrig >= 0 ? "100 samples before the first wide trace, 400 after" : "no wide trace seen, last 500 samples"); out(b);
    int c0 = nCap > NCAP ? nCap - NCAP : 0;
    for (int i = c0; i < nCap; i++) {
      const Cap &c = cap[i % NCAP]; char hx[9];
      for (int k = 0; k < 8; k++) hx[k] = "0123456789ABCDEF"[(c.v >> (4 * k)) & 15];
      hx[8] = 0;
      snprintf(b, sizeof b, "%s%5d %+7.1f %s\n", i == capTrig ? ">" : " ", c.d, c.h / 10.0f, hx); out(b);
    }
  }
}
struct WebPar { const char* k; float* f; int* i; };
void webSet() {
  WebPar ps[] = {{"kp", &cfg.kp, 0}, {"kd", &cfg.kd, 0}, {"sp", 0, &cfg.base}, {"vmax", 0, &cfg.vmax}, {"obs", &cfg.obs, 0},
                 {"lat", &cfg.lat, 0}, {"pass", &cfg.pass, 0}, {"aout", &cfg.aout, 0}, {"aback", &cfg.aback, 0},
                 {"sens", &cfg.sensAx, 0}, {"fin", &cfg.finMin, 0}, {"cpr", &cfg.cpr, 0}, {"wheel", &cfg.wheel, 0}, {"track", &cfg.track, 0}};
  if (web.hasArg("nobs") && web.arg("nobs").length()) cfg.nobs = constrain((int)web.arg("nobs").toFloat(), 0, 20);
  if (web.hasArg("side") && web.arg("side").length()) cfg.side = web.arg("side").toFloat() != 0;
  if (web.hasArg("avmode") && web.arg("avmode").length()) cfg.avMode = constrain((int)web.arg("avmode").toFloat(), 0, 3);   // C3.4: fixed the web bug that turned avmode 2 into 1
  if (web.hasArg("out") && web.arg("out").length()) cfg.outMm = constrain(web.arg("out").toFloat(), 30.0f, 800.0f);
  if (web.hasArg("par") && web.arg("par").length()) cfg.parMm = constrain(web.arg("par").toFloat(), 0.0f, 1000.0f);
  struct { const char* k; float* p; float lo, hi; } fp[] = {{"vout", &cfg.spdOut, 20, 100}, {"vpar", &cfg.spdPar, 20, 100}, {"vret", &cfg.spdRet, 20, 100},
    {"vturn", &cfg.spdTurn, 25, 100}, {"brev", &cfg.brkRev, 0, 100}, {"bms", &cfg.brkMs, 0, 300}, {"dec", &cfg.decMm, 0, 300}};
  for (auto &f : fp) if (web.hasArg(f.k) && web.arg(f.k).length()) *f.p = constrain(web.arg(f.k).toFloat(), f.lo, f.hi);
  if (web.hasArg("retm") && web.arg("retm").length()) cfg.retMode = web.arg("retm").toFloat() != 0;
  if (web.hasArg("roled") && web.arg("roled").length()) cfg.runOled = web.arg("roled").toFloat() != 0;
  if (web.hasArg("jmode") && web.arg("jmode").length()) cfg.jMode = web.arg("jmode").toFloat() != 0;
  if (web.hasArg("pref") && web.arg("pref").length()) cfg.pref = web.arg("pref").toFloat() != 0;
  if (web.hasArg("mask") && web.arg("mask").length()) { cfg.maskBits = constrain((int)web.arg("mask").toFloat(), 0, 255); for (int i = 0; i < 8; i++) sStuck[i] = false; }
  if (web.hasArg("mode") && web.arg("mode").length()) runMode = constrain((int)web.arg("mode").toFloat(), 0, 2);
  if (web.hasArg("vfast") && web.arg("vfast").length()) cfg.mFast = constrain(web.arg("vfast").toFloat(), 20.0f, 100.0f);
  if (web.hasArg("mpre") && web.arg("mpre").length()) cfg.mPre = constrain(web.arg("mpre").toFloat(), 50.0f, 800.0f);
  if (web.hasArg("fgo") && web.arg("fgo").length()) cfg.finGo = constrain(web.arg("fgo").toFloat(), 0.0f, 600.0f);
  if (web.hasArg("auto") && web.arg("auto").length()) cfg.noAuto = web.arg("auto").toFloat() == 0;
  if (web.hasArg("cspd") && web.arg("cspd").length()) cfg.cornerSpd = constrain(web.arg("cspd").toFloat(), 20.0f, 100.0f);
  if (web.hasArg("tlead") && web.arg("tlead").length()) cfg.turnLead = constrain(web.arg("tlead").toFloat(), 0.0f, 150.0f);
  for (auto &p : ps) if (web.hasArg(p.k) && web.arg(p.k).length()) {
    float v = web.arg(p.k).toFloat();
    if (p.f) *p.f = v; else *p.i = constrain((int)v, 10, 100);
  }
  {
    cfg.aout = constrain(cfg.aout, 30.0f, 90.0f); cfg.aback = constrain(cfg.aback, 20.0f, 90.0f);
  }
  cfgSave(); dirty = true;
  web.sendHeader("Location", "/"); web.send(303, "text/plain", "");
}
String webMsg;   // C3.17: result of the last web command, shown on the page
void webRoot() {
  String h; h.reserve(9000);
  h += F("<!doctype html><meta charset=utf-8><meta name=viewport content='width=device-width,initial-scale=1'><title>LINE ROBOT</title>"
         "<style>body{font-family:sans-serif;margin:12px;background:#111;color:#eee}h2{color:#7cf;margin:14px 0 6px}"
         "a.b,button{display:inline-block;background:#2a6;color:#fff;padding:10px 14px;border-radius:8px;text-decoration:none;border:0;margin:4px 4px 4px 0;font-size:15px}"
         "table{border-collapse:collapse;width:100%}td{padding:6px;border-bottom:1px solid #333;vertical-align:top}.g{color:#9ab;font-size:13px}.n{font-weight:bold}tr.h td{color:#7cf;font-weight:bold;padding-top:14px;border:0}input{width:70px;padding:5px;background:#222;color:#fff;border:1px solid #555;border-radius:4px}"
         ".k{color:#aaa}</style><h1>LINE ROBOT</h1>");
  char b[260];
  snprintf(b, sizeof b, "<p>Battery <b>%.2f V</b> &middot; MPU %s &middot; VL53 %s &middot; calibration %s</p>", vbat, mpuOk ? "OK" : "ERROR", vlOk ? "OK" : "ERROR", cfg.calOk ? "OK" : "NO"); h += b;
  h += F("<h2>Last run</h2>");
  if (res.has) {
    snprintf(b, sizeof b, "<p><b>%s</b> &middot; %.2f s &middot; %.2f m &middot; %.2f m/s &middot; %d obstacles &middot; %d line losses</p>",
             res.why, res.t, res.d / 1000, res.v, res.obs, res.lost); h += b;
  } else h += F("<p>No run yet.</p>");
  h += F("<a class=b href=/log.txt>Full log</a><a class=b href=/log.txt?dl=1>Download log.txt</a><a class=b href=/>Refresh</a>");
  h += F("<h2>Command</h2><p class=k>Any parameter, same text as Serial, several at once with ';' (e.g. <b>vmax 80;alat 4500</b>). Saved at once.</p>"
         "<form action=/cmd><input name=c style='width:100%;font-size:16px;padding:8px' autocapitalize=off autocomplete=off><button>Apply</button></form>");
  if (webMsg.length()) { h += F("<p><b>"); h += webMsg; h += F("</b></p>"); }
  h += F("<p class=k>All parameters now (long-press to copy, send it with the log):</p><pre style='white-space:pre-wrap;word-break:break-all;background:#222;padding:8px'>");
  h += cfgLine(); h += F("</pre>");
  h += F("<h2>Parameters</h2><p class=k>Each row: name + explanation + when to raise/lower it. Change one value at a time and test.</p><form action=/set><table>");
  struct Row { const char* k; const char* n; const char* g; float v; };
  // group = row k wide
  const Row rows[] = {
    {"", "RUN MODE & TRACK MAP", "", 0},
    {"mode", "Mode (0 = NORMAL, 1 = DEMO record map, 2 = FAST follow map)", "1 DEMO: drive safely once, at the finish SAVE the map (track shape + correct turn side at each corner). 2 FAST: straights at speed 'vfast', slow down BEFORE corners, on line loss turn immediately to the right side. Also selectable on the READY page (SET button). Power off returns to 0, the map is kept.", (float)runMode},
    {"vfast", "FAST: straight speed (%)", "Only used in FAST mode, when the map says the next 25 cm is straight. Robot wobbles / slides on straights → LOWER.", cfg.mFast},
    {"mpre", "FAST: look-ahead to slow down (mm)", "How far before a corner / curve / obstacle to start slowing down. Robot overshoots corners → RAISE (300–400). Slows down too early → LOWER.", cfg.mPre},
    {"", "SPEED", "", 0},
    {"sp", "Corner entry speed (%)", "Speed while cornering / passing junctions. If the robot wobbles or leaves the line on curves, LOWER. Suggested 40–60.", (float)cfg.base},
    {"vmax", "Straight speed (%)", "Max speed when the line has been straight and steady for > 0.25 s. Must be ≥ corner speed. Suggested 60–90.", (float)cfg.vmax},
    {"cspd", "90-degree corner entry speed (%)", "When the line touches the sensor bar edge (90° corner / sharp curve ahead) the robot drops to this speed immediately. Overshoots corners → LOWER (35–40). Too slow into corners → RAISE.", cfg.cornerSpd},
    {"", "JUNCTIONS & SENSOR CHANNELS", "", 0},
    {"jmode", "Junctions inside CLUSTERS (1 = KEEP HEADING, 0 = always preferred side)", "1 = inside square / hexagon clusters the robot takes the branch that brings it back to the previous straight heading (alternating left-right, passing THROUGH the cluster). 0 = always follow the preferred side at every junction (may circle around one hexagon).", (float)cfg.jMode},
    {"pref", "Preferred side at junctions (0 = LEFT, 1 = RIGHT)", "When the robot is on the right heading and meets a T-junction it follows this side's branch.", (float)cfg.pref},
    {"mask", "Disable faulty channels (bit mask)", "0 = use all 8 channels. Disable D1 = 1, D2 = 2, D3 = 4, D4 = 8, D5 = 16, D6 = 32, D7 = 64, D8 = 128 (add them to disable several). Example: D8 reads wrong → 128. The robot also AUTO-ignores stuck channels while running (log shows 'STUCK CH').", (float)cfg.maskBits},
    {"auto", "Auto-disable stuck channels while running (1 = ON, 0 = OFF)", "1 = while running, any channel giving false black > 25% (of the time) is ignored (for that run only). 0 = no auto-disable, only the 'Disable faulty channels' field is used. The Sensor page always shows the real values.", (float)
(cfg.noAuto ? 0 : 1)},
    {"", "LINE FOLLOWING (PD)", "", 0},
    {"kp", "kp – steering gain", "Steering correction proportional to the line error. Robot slides out on curves → RAISE. Robot keeps wobbling → LOWER.", cfg.kp},
    {"kd", "kd – wobble damping", "Damps steering wobble. Robot wobbles/zigzags → RAISE slightly (0.05 at a time). Robot jerks, vibrates → LOWER.", cfg.kd},
    {"", "OBSTACLE AVOIDANCE", "", 0},
    {"obs", "Distance to start avoiding (mm)", "If the VL53 sees an object closer than this, brake and avoid. Robot nose hits the brick while turning out → RAISE. Avoids too early/wrongly → LOWER. Suggested 100–150.", cfg.obs},
    {"side", "Avoid side (0 = LEFT, 1 = RIGHT)", "Contest track: avoid LEFT (inside of the bend, there is free space).", (float)cfg.side},
    {"avmode", "Avoid mode (3 = ARC, 2 = FLOW, 1 = MANUAL, 0 = AUTO)", "3 = ARC: no stops, one smooth curve around the brick (uses aout, lat, pass, aback). 2 = FLOW: pivot out, then steer through. 1 = drives EXACTLY the distances below. 0 = measures the brick with the VL53.", (float)cfg.avMode},
    {"aout", "① Turn-out angle (deg)", "Robot turn angle when starting to avoid (30–90). 45 = diagonal avoid. 90 = square avoid (sideways first, then forward).", cfg.aout},
    {"out", "② Diagonal-out distance (mm)", "MANUAL: distance driven after turning out. Lateral offset = distance × sin(out angle) (45° → ×0.7). Goes out TOO FAR → LOWER. Scrapes the brick side → RAISE. Brick ACROSS the line (205 wide): ~260. Brick ALONG (95 wide): ~190.", cfg.outMm},
    {"par", "③ Parallel distance (mm)", "MANUAL: straight distance parallel to the line to pass the brick. Goes TOO FAR → LOWER. Robot tail scrapes the brick when turning back → RAISE. Brick ACROSS: ~280. Brick ALONG (205 long along the line): ~380.", cfg.parMm},
    {"aback", "④ Return angle to line (deg)", "Diagonal return angle to the line (20–90). Return CROSSES the line too far → LOWER (30–35) to meet the line at a shallow angle, smoother. Return is slow → RAISE.", cfg.aback},
    {"retm", "Return to line (1 = STOP-ALIGN-TURN, 0 = FOLLOW DIRECTLY)", "1 = on touching the line brake, center the line, move the wheel axle onto the line then turn to the line heading (reliable, as v2.3). 0 = no stop, follow an arc onto the line (faster but needs an accurate sens).", (float)cfg.retMode},
    {"tlead", "Turn inertia compensation (ms)", "The robot stops turning slightly EARLY based on turn rate so it does not OVERSHOOT. See log 'WRONG TURN ANGLE': error > 5° needs tuning. Overshoots → RAISE (40–60). Undershoots → LOWER.", cfg.turnLead},
    {"", "OBSTACLE AVOIDANCE – SPEED & BRAKING", "", 0},
    {"vout", "Diagonal-out speed (%)", "Segment ② . Too fast and it slides past the set distance.", cfg.spdOut},
    {"vpar", "Parallel speed (%)", "Segment ③ . On a curve the line passes the sensor bar very quickly → use 40–50 so the line is detected in time.", cfg.spdPar},
    {"vret", "Diagonal-back speed (%)", "Return segment. Near the line the robot slows down to ≤ 38%. Crosses the line widely → LOWER.", cfg.spdRet},
    {"vturn", "Turn speed while avoiding (%)", "Turns ① ④ . Overshoots the angle → LOWER.", cfg.spdTurn},
    {"brev", "Brake force (%)", "When stopping at the end of each segment, reverse the motors with this force to cancel inertia. 0 = short-circuit brake only. Robot still slides far → RAISE (40–60). Robot jerks backward → LOWER.", cfg.brkRev},
    {"bms", "Brake time (ms)", "Max reverse time (stops early once the robot halts). Suggested 40–80.", cfg.brkMs},
    {"dec", "Slow down before stop point (mm)", "In this last stretch the robot ramps down to 22% before braking → stops at the right distance. Still slides → RAISE (60–80). Avoid too slow → LOWER.", cfg.decMm},
    {"lat", "AUTO: minimum lateral offset (mm)", "Only used when mode = 0. The robot swings wider if it measures a large brick.", cfg.lat},
    {"pass", "AUTO: clearance after the brick (mm)", "Only used when mode = 0. Drive this far past the back of the brick before turning back. Default 80.", cfg.pass},
    {"", "ROBOT DIMENSIONS (measure with a ruler)", "", 0},
    {"sens", "Sensor bar → wheel axle (mm)", "Distance from the line sensor row to the wheel axle. Used at 90° corners and when re-acquiring the line.", cfg.sensAx},
    {"track", "Wheel track (mm)", "From the center of the left wheel to the center of the right wheel. Used to compute turns without the gyro.", cfg.track},
    {"wheel", "Wheel diameter (mm)", "Include the tire. Used with pulses/turn to compute distance.", cfg.wheel},
    {"cpr", "Encoder pulses / 1 wheel turn", "Check: push the robot 60 cm, the Sensor page must show D ≈ 600. If not: new = old × D ÷ 600.", cfg.cpr},
    {"", "FINISHED", "", 0},
    {"nobs", "Max number of obstacles (0 = unlimited)", "After this many avoids the VL53 is turned off so the track border is not mistaken for an obstacle. Contest: 2 (2 obstacles per lane). Multi-lap test loop: set 0.", (float)cfg.nobs},
    {"roled", "Screen while running (1 = on, 0 = off)", "Off keeps the line loop more regular (no OLED data over I2C while running). Use 0 in the contest.", (float)cfg.runOled},
    {"fgo", "Stop mid FINISH box: extra distance after the box edge (mm)", "Sensor bar touches the finish box edge → robot drives STRAIGHT (holding heading) this much further then brakes. Formula: half the box length + sens − (wheel axle → robot center). Stops before the middle → RAISE; overshoots → LOWER.", cfg.finGo},
    {"fin", "Minimum distance before accepting the finish (mm)", "The black FINISH box is accepted only after this distance (to skip the START box). Robot stops wrongly mid-track → RAISE.", cfg.finMin}};
  for (auto &r : rows) {
    if (!r.k[0]) { h += "<tr class=h><td colspan=2>"; h += r.n; h += "</td></tr>"; continue; }
    h += "<tr><td><div class=n>"; h += r.n; h += "</div><div class=g>"; h += r.g; h += "</div></td><td>";
    snprintf(b, sizeof b, "<input name=%s value='%g' inputmode=decimal>", r.k, r.v); h += b; h += "</td></tr>";
  }
  h += F("</table><button>Save parameters</button></form><p class=k>Takes effect on the next run, no need to re-upload the code. "
         "WiFi turns off while running / calibrating / on the Sensor page (WiFi shares ADC2 with 4 line channels) – reconnect after the run.</p>");
  web.send(200, "text/html", h);
}
void webLog() {
  if (web.hasArg("dl")) web.sendHeader("Content-Disposition", "attachment; filename=robot_log.txt");
  web.setContentLength(CONTENT_LENGTH_UNKNOWN);
  web.send(200, "text/plain; charset=utf-8", "");
  String chunk; chunk.reserve(1500);
  writeLog([&](const char* l) { chunk += l; if (chunk.length() > 1200) { web.sendContent(chunk); chunk = ""; } });
  if (chunk.length()) web.sendContent(chunk);
  web.sendContent("");
}
void logToSerial() { writeLog([](const char* l) { Serial.print(l); }); }
// C3.17 WEB COMMAND BOX: set ANY parameter from the phone, same text as on Serial: "vmax 80;alat 4500;dband 28".
// Only "name value" pairs are accepted; driving commands (cal, wcal, go...) stay on the buttons (cal = CAL page + SET, wcal = INFO page + SET).
void webCmd() {
  String c = web.arg("c"); c.replace("\n", ";"); c.replace("\r", ""); c.trim();
  bool ok = c.length() > 0; int a = 0;
  String known = ";" + cfgLine() + ";";   // only names that appear in the parameter line (so 'wcal 1' / 'go 1' cannot start a run)
  while (ok && a <= (int)c.length()) {
    int e = c.indexOf(';', a); if (e < 0) e = c.length();
    String part = c.substring(a, e); part.trim(); a = e + 1;
    if (!part.length()) continue;
    char k[16] = {0}; float v;
    ok = sscanf(part.c_str(), "%15s %f", k, &v) == 2;
    ok = ok && known.indexOf(";" + String(k) + " ") >= 0;
  }
  if (ok) { runCmdLine(c, false); cfgSave(); webMsg = "OK, saved: " + c; Serial.printf("WEB: %s\n", c.c_str()); }
  else webMsg = "Refused: only parameter name + value, names as in the line below, e.g. vmax 80;alat 4500 (cal / wcal: use the buttons)";
  dirty = true;
  web.sendHeader("Location", "/"); web.send(303, "text/plain", "");
}
void webInit() { web.on("/", webRoot); web.on("/log.txt", webLog); web.on("/set", webSet); web.on("/cmd", webCmd); }
