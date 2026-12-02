// ---------- event log ----------
// RING BUFFER: always keeps the 150 NEWEST events (not filled at the start of the run like the old version)
const int NEV = 150; Ev evs[NEV]; int nEv = 0; uint32_t tRun0 = 0; float d0 = 0; int cntL = 0, cntJ = 0;
void logEv(char c) {
  if (c == 'L') cntL++;
  if (c == 'J') cntJ++;
  Ev &e = evs[nEv % NEV]; e.d = dist() - d0; e.t = (millis() - tRun0) / 1000.0f; e.c = c; e.h = heading(); e.nb = nBlack; nEv++;
}
const Ev& evAt(int k) { int first = nEv > NEV ? nEv - NEV : 0; return evs[(first + k) % NEV]; }
int evCount() { return nEv > NEV ? NEV : nEv; }
// detailed trace every 50 ms (max 35 s) -> view over WiFi / Serial
char phase = '-';
bool jCommitOK() { return runActive && !inAvoid && cfg.jMode && (phase == '-'); }     // '-' line following | 'S' line search | '1'..'6' avoid steps | 'C' line re-caught
const int NTR = 700; Tr tr[NTR]; int nTr = 0; float curSpd = 0; uint32_t tTr = 0;
// Line filter while avoiding. Ref is the line through the sensor bar position when
// avoid start; the target line at Z must lie close to this line. The opposite line at Y
// will have a larger lateral offset and is ignored, even if it appears early.
bool avExitFilter = false;
// C2 (avscan 0) ENTRY GATE: when RETURNING only accept a line once the sensor bar is >= 40% back inside the parallel offset
// (narrow track: the border line lies right under the robot while driving parallel -> not caught by mistake)
bool avGate = false; float avGRX = 0, avGRY = 0, avGRH = 0, avGLim = 0; int avGS = 1;
float avCross() {   // how far (mm) the sensor bar is offset toward the avoid side from the original line
  float h = heading() * DEG_TO_RAD, sx = odoX + cosf(h) * cfg.sensAx, sy = odoY + sinf(h) * cfg.sensAx, rh = avGRH * DEG_TO_RAD;
  return avGS * (-(sx - avGRX) * sinf(rh) + (sy - avGRY) * cosf(rh));
}
bool goingBack(float deg);
bool avGateOK() { return !avGate || avCross() <= avGLim; }
float avRefX = 0, avRefY = 0, avRefH = 0;
bool obstacleExitLineTarget();
// C3.30 CLUSTER CAPTURE (diagnostic): every 2 mm the 8 analog channels (0-F, F = black) + heading. Starts at the first wide trace
//  (>= 3 channels) or 2 traces after 150 mm of the run, keeps 100 samples before and 400 after (~1 m) -> "CAPTURE 2mm" in the log.
char cxLog[4][150]; int nCx = 0;   // C3.31: circle cluster summaries for the web log (last 4)
struct Cap { int16_t d, h; uint32_t v; };
const int NCAP = 500; Cap cap[NCAP]; int nCap = 0, capTrig = -1; float capLastD = -1e9;
void traceTick() {
  if (tracing && (capTrig < 0 || nCap - capTrig < 400) && dist() - capLastD >= 2.0f) {
    capLastD = dist(); Cap &c = cap[nCap % NCAP]; nCap++;
    c.d = (int16_t)(dist() - d0); c.h = (int16_t)(heading() * 10); c.v = 0;
    for (int k = 0; k < 8; k++) c.v |= (uint32_t)min(15, (int)(val[k] * 15.99f)) << (4 * k);
    if (capTrig < 0 && dist() - d0 > 150.0f && (nBlob >= 2 || (seen && bLe - b0s >= 2))) capTrig = nCap - 1;
  }
  if (!tracing || millis() - tTr < 50) return;
  tTr = millis();
  Tr &r = tr[nTr % NTR]; nTr++;              // ring buffer: keeps the LAST 35 s (where the robot runs into trouble)
  r.t = (millis() - tRun0) / 10; r.d = (int32_t)(dist() - d0);   // C3.15: int32 (int16 stuck at 32000 mm after 32 m)
  r.p = seen ? (int8_t)(posC * 10) : 127; r.v = (uint8_t)constrain(curSpd, 0.0f, 100.0f);
  r.ph = phase == '-' ? (junc ? 'J' : 'L') : phase; r.nb = nBlack; r.vl = vlMM; r.h = (int16_t)(heading() * 10); r.m = lineMask;
}
// ---------- gyro-assisted motion ----------
// pivot to the absolute angle 'target'. Stops when reached / overshot / timed out by angle.
bool turnHitLine = false;
float lastTurnErr = 0;   // angle error after the last turn (deg) - logged   // turnTo(..., true): the line crossed the sensor bar during the turn
float turnTo(float target, float maxPct, bool watchLine = false) {
  float e0 = target - heading();
  uint32_t t0 = millis(), tmax = 350 + (uint32_t)(fabsf(e0) * 9);   // 90 deg -> max ~1.2 s
  int hits = 0; turnHitLine = false;
  while (!aborted && millis() - t0 < tmax) {
    update();
    if (watchLine) {                                 // turning and the line (e.g. a bend) is already under the sensor bar -> stop turning, follow the line now
      readLine();
      if (peakV >= 0.6f && maxRun >= 2 && avGateOK() && !(inAvoid && goingBack(100.0f))) { if (++hits >= 3) { turnHitLine = true; logEv('T'); break; } } else hits = 0;   // >= 2 ADJACENT channels make a line
    }
    float e = target - heading();
    // stop EARLY based on the current turn rate (inertia): remaining < expected coast angle = |gz| * turnLead
    if (fabsf(e) < TURN_TOL + fabsf(gz) * cfg.turnLead * 0.001f || e * e0 < 0) break;
    float u = constrain(KP_T * e - KD_T * gz, -maxPct, maxPct);
    if (fabsf(u) < TURN_MIN) u = u >= 0 ? TURN_MIN : -TURN_MIN;
    drive(-u, u);
  }
  brake(); waitMs((uint32_t)max(30.0f, cfg.brkMs)); coast();
  lastTurnErr = heading() - target;
  return lastTurnErr;
}
// Check whether the line just seen is the target line to rejoin after the obstacle.
// Uses the coordinates of the sensor point (not the axle center), because the sensor is
// 115 mm, so using the axle center would drift noticeably while the robot follows an arc.
bool obstacleExitLineTarget() {
  if (!avExitFilter) return true;
  if (!(seen && nBlack >= 1)) return false;
  float h = heading() * DEG_TO_RAD;
  float sx = odoX + cosf(h) * cfg.sensAx;
  float sy = odoY + sinf(h) * cfg.sensAx;
  float rh = avRefH * DEG_TO_RAD;
  // Perpendicular distance from the sensor to the original line.
  float cross = -(sx - avRefX) * sinf(rh) + (sy - avRefY) * cosf(rh);
  return fabsf(cross) <= AV_EXIT_TOL_MM;
}
// drive straight holding heading h. stopLine: stop when the line is seen (after at least minMm). returns true if the line was seen
bool nb2 = false;
float enterPos = 0;   // on which side the line first touches the sensor bar (-: left, +: right) -> decides which way to turn
float lastOver = 0;   // distance the robot SLIDES after the brake command (mm) - logged to tune braking
// HARD BRAKE while driving forward: reverse pulse brkRev% for brkMs, then short-circuit. Measures the slide distance.
void hardStop(float dirSign = 1) {
  float d0s = dist(); uint32_t t0 = millis();
  if (cfg.brkRev > 0) {
    float lastD = dist(); uint32_t tChk = millis();
    while (millis() - t0 < (uint32_t)cfg.brkMs) {
      update(); drive(-dirSign * cfg.brkRev, -dirSign * cfg.brkRev);
      if (millis() - tChk >= 10) {                      // every 10 ms: robot nearly stopped (< 0.5 mm/10 ms) -> stop reversing, avoids backing up
        float dd = dist(); if (millis() - t0 > 15 && (dd - lastD) * dirSign < 0.5f) break; lastD = dd; tChk = millis();
      }
    }
  }
  brake(); t0 = millis();
  while (millis() - t0 < (uint32_t)max(20.0f, cfg.brkMs * 0.6f)) update();
  coast();
  lastOver = fabsf(dist() - d0s);
}
// drive straight holding heading h, SLOW DOWN in the last decMm + HARD BRAKE -> stops at the right distance. stopLine: stop when the line is seen (after minMm).
// needClear: only start reading the line AFTER the sensor bar has left the old line by >= 40 mm (used for the diagonal-out segment)
// flow (v3.5 FLOWING avoid): no slowdown at the end of a segment, NO braking at the end -> blends into the next segment (the robot steers around toward the new heading)
// C3.7 OBSTACLE ON A BEND: avSideGrab = +1 (avoid LEFT on a left bend) / -1 (avoid RIGHT on a right bend) / 0 (none). While driving PARALLEL
//      or DIAGONAL RETURN ('4', '6') when the line already covers HALF the sensor bar on the avoid side (left channels when avoiding left) -> catch the line NOW (no stop - center
//      - turning back to the old heading: on a bend the old heading is already wrong -> robot circles searching for the line).
int8_t avSideGrab = 0; bool avSideHit = false;
bool sideLineNow() { return avSideGrab != 0 && (phase == '4' || phase == '6') && seen && peakV >= 0.6f && maxRun >= 2 && (avSideGrab > 0 ? posC <= 0.5f : posC >= -0.5f); }
bool straightMM(float mm, float h, float pct, bool stopLine, float minMm = 0, bool stopOnLine = true, bool needClear = false, bool flow = false) {
  float s0 = dist(); uint32_t t0 = millis(), tmax = 500 + (uint32_t)(mm * 10);
  int hits = 0; bool cleared = !needClear; float clr0 = s0;
  while (!aborted) {
    update();
    float done = dist() - s0;
    if (done >= mm || millis() - t0 > tmax) break;
    if (avSideGrab != 0 && (phase == '4' || phase == '6')) {   // C3.7: bend -> a line appearing on the avoid side is caught immediately (skips the avscan entry gate)
      if (!stopLine) readLine();
      static int sh = 0; sh = sideLineNow() ? sh + 1 : 0;
      if (sh >= 2) { sh = 0; avSideHit = true; logEv('Y'); return true; }
    }
    // REAL line seen: NEW read + 3 in a row, at least once >= 2 black channels -> BRAKE NOW (do not slide past the line)
    if (stopLine && done >= minMm) {
      readLine();
      if (!cleared) { if (maxRun >= 1 || peakV >= 0.5f) clr0 = dist(); else if (dist() - clr0 >= 40) cleared = true; }
      if (cleared && peakV >= 0.6f && nBlack >= 1 && avGateOK()) {
        if (++hits == 1) { enterPos = posC; nb2 = false; }
        if (maxRun >= 2) nb2 = true;
        if (hits >= 3 && nb2) { logEv('T'); if (stopOnLine) hardStop(); return true; }
      } else hits = 0;
    }
    float base = min(pct, (flow ? 40 : 25) + (millis() - t0) * (wpidOk() ? 0.3f : 0.15f));   // v3.5: with the wheel PID -> accelerates twice as fast
    float remain = mm - done;
    if (!flow && cfg.decMm > 1 && remain < cfg.decMm) base = min(base, 22 + (pct - 22) * remain / cfg.decMm);   // slow down before the stop point
    float corr = constrain(2.0f * (h - heading()) - 0.05f * gz, -base * 0.6f, base * 0.6f);
    driveV(base - corr, base + corr);
  }
  if (!flow) hardStop();
  return false;
}
// line search turn, ANGLE LIMITED: toward dir (+1 = RIGHT) up to a1 deg, then back the other way up to a2 deg (from the start)
// fastDeg > 0: turn FAST (fastPct) for the first fastDeg degrees (the line surely is not there yet, e.g. a 90-degree corner), then slow down to catch the line
// minTurn: in the FIRST turn direction, before turning minTurn deg only accept a line RIGHT IN THE MIDDLE of the sensor bar (|pos| < 0.8).
// (real log: right after starting to turn it already 'saw' the trace ......## at the edge -> stopped turning at the wrong place -> lost the line)
// v3.1 ANTI U-TURN IN CLUSTERS: inside square / hexagon clusters (many junctions close together), when turning to search for the line
// DO NOT accept a line that makes the robot reverse > 150 deg from the cluster entry heading (hRef) -> avoids looping back / running out backward.
// Turned all the way and only that line exists -> only then accept it (never lose the line because of this rule).
float sweepAvoidH = 1e9, backH = 1e9; int nBack = 0;
// C3 ANTI U-TURN (independent of the track shape): the robot remembers the PATH just driven (sensor bar position + heading, every 20 mm, last 1 m).
// When searching for the line: if the sensor bar lies ON the old path and the robot faces OPPOSITE to the driven direction (> 120 deg) = it is turning back and running in reverse
// -> NOT accepted, keep turning to find another branch. Narrow square pulse (2 parallel edges in opposite directions), hairpin, intersecting circles
// still used because the new line is NOT on the old path. Only when it has turned all the way and only the old line remains -> accept it (this rule never stops the robot).
const int NCR = 150; float crX[NCR], crY[NCR], crH[NCR], crD[NCR]; int crN = 0; float crLastD = -1e9;
void crumbReset() { crN = 0; crLastD = -1e9; }
int nRev = 0;   // number of consecutive points running BACKWARD on the old path (while following the line)
bool goingBack(float deg);
void crumbAdd() {
  float d = dist(); if (fabsf(d - crLastD) < 20) return; crLastD = d;
  nRev = goingBack(150.0f) ? nRev + 1 : 0;
  float h = heading(), r = h * DEG_TO_RAD; int i = crN++ % NCR;
  crX[i] = odoX + cosf(r) * cfg.sensAx; crY[i] = odoY + sinf(r) * cfg.sensAx; crH[i] = h; crD[i] = d;
}
bool onOldPath(float lat, float r, float back) {   // is the point on the sensor bar (lateral offset lat channels, + = right) on the path just driven?
  float h = heading() * DEG_TO_RAD, bx = odoX + cosf(h) * cfg.sensAx + sinf(h) * lat * 10.0f, by = odoY + sinf(h) * cfg.sensAx - cosf(h) * lat * 10.0f, d = dist();
  int n = crN < NCR ? crN : NCR;
  for (int k = 0; k < n; k++) { if (d - crD[k] > back || d - crD[k] < 60) continue; float dx = bx - crX[k], dy = by - crY[k]; if (dx * dx + dy * dy < r * r) return true; }
  return false;
}
bool goingBack(float deg = 100.0f) {   // the sensor bar is on the driven path (< 45 mm) and the robot faces OPPOSITE to the direction it passed (> deg degrees)
  if (!cfg.cornerMode) return false;
  float h = heading(), r = h * DEG_TO_RAD, bx = odoX + cosf(r) * cfg.sensAx, by = odoY + sinf(r) * cfg.sensAx, d = dist();
  int n = crN < NCR ? crN : NCR;
  for (int k = 0; k < n; k++) {
    if (fabsf(d - crD[k]) > 3000) continue;
    float dx = bx - crX[k], dy = by - crY[k];
    if (dx * dx + dy * dy < 45.0f * 45.0f && fabsf(wrap180(h - crH[k])) > deg) return true;
  }
  return false;
}   // backH: heading when the U-TURN line was seen (to turn back if no other line exists)
bool sweepFind(int dir, float a1, float a2, int minNb = 1, float maxPos = 2.0f, float pivPct = PIVOT_PCT, float fastDeg = 0, float fastPct = 60, float minTurn = 0) {
  float h0 = heading();
  for (int k = 0; k < 2; k++) {
    int d = k ? -dir : dir; float lim = k ? a2 : a1; uint32_t t0 = millis();
    while (!aborted && millis() - t0 < 2500) {
      update(); readLine();
      // C3.6: inside a square cluster, turning at a corner and the sensor bar sweeps over a line with the nose CLOSE to the main heading (< 50 deg) = exit branch -> accept now
      bool early = k == 0 && (h0 - heading()) * d < minTurn && !(gridG && fabsf(wrap180(heading() - hRefG)) < 50.0f);   // early: only accept a line RIGHT IN THE MIDDLE (no off-center trace at the edge)
      if (seen && fabsf(posC) < (early ? 0.8f : maxPos) && maxRun >= minNb) {
        if ((sweepAvoidH < 1e8 && fabsf(wrap180(heading() - sweepAvoidH)) > 150) || goingBack()) { if (backH > 1e8) { backH = heading(); nBack++; logEv('u'); } }
        else { brake(); waitMs(20); return true; }
      }
      if ((h0 - heading()) * d > lim) break;    // turning RIGHT makes the heading decrease
      float turned = (h0 - heading()) * d;
      float pp = (k == 0 && turned < fastDeg) ? fastPct : pivPct;
      drive(d * pp, -d * pp);
    }
    brake(); waitMs(40);
  }
  coast();
  return false;
}
// driving diagonally, JUST touched the line: slow down, wait for the line to reach the middle of the sensor bar, drive sensAx further (wheel axle onto the line),
// then turn toward side s (+1 = left) until the line is centered. Every step is bounded.
bool catchLine(int s, float hRef, bool useRef = true) {
  phase = 'C'; logEv('C');
  // 1. Drive slowly along the current heading, ONLY count it as caught when a NEW line reaches the middle of the sensor bar
  //    (or the line just passed through the middle). Not really seen -> return false, no blind turn.
  const float hTravel = heading();
  // 0. Inertia may have SLID the robot PAST the line after braking -> if the line is no longer seen, BACK UP SLOWLY to find it (max 120 mm)
  readLine();
  if (!(seen && nBlack >= 1)) {
    float b0 = dist(); uint32_t tb = millis();
    while (!aborted && b0 - dist() < 120 && millis() - tb < 1200) {
      update(); readLine();
      if (seen && nBlack >= 1) break;
      float corr = constrain(2.0f * (hTravel - heading()), -10.0f, 10.0f);
      drive(-25 - corr, -25 + corr);
    }
    brake(); waitMs(30);
    if (seen) logEv('R');
  }
  float s0 = dist(); uint32_t t0 = millis();
  float lastP = 0; bool hadSeen = false, centered = false;
  while (!aborted && dist() - s0 < 100 && millis() - t0 < 900) {
    update(); readLine();
    if (seen && nBlack >= 1) {
      if (fabsf(posC) < 0.6f || (hadSeen && posC * lastP < 0)) { centered = true; break; }
      lastP = posC; hadSeen = true;
    }
    float corr = constrain(2.0f * (hTravel - heading()), -12.0f, 12.0f);
    drive(CATCH_PCT - corr, CATCH_PCT + corr);
  }
  if (!centered) { brake(); waitMs(30); logEv('Z'); return false; }
  // 2. Drive sensAx further: the wheel axle is on the line (the sensor bar is ahead of the axle)
  s0 = dist(); t0 = millis();
  while (!aborted && dist() - s0 < max(0.0f, cfg.sensAx - 10) && millis() - t0 < 1100) {
    update(); float corr = constrain(2.0f * (hTravel - heading()), -12.0f, 12.0f); drive(CATCH_PCT - corr, CATCH_PCT + corr);
  }
  brake(); waitMs(40);
  // 3. Turn BACK TO THE OLD LINE HEADING (hRef) - the turn direction is always known, no guessing. Straight line: at hRef the line is centered.
  //    Meets a line in the middle earlier (curved line) -> stop right away.
  // useRef = false (line caught while arcing - curved line): line heading unknown -> turn AWAY from the side the line touched first,
  // max 100 deg, stop when the line is centered.
  if (!useRef) hRef = heading() + (enterPos > 0.8f ? 100 : enterPos < -0.8f ? -100 : 100 * s);
  float e0 = hRef - heading(); int dir = e0 >= 0 ? 1 : -1;     // +1 = turn LEFT
  // v3.8: the line may have CHANGED DIRECTION (obstacle between 2 bends): reached hRef without seeing the line -> KEEP TURNING the same way up to 110 deg more
  //       (old: stop at hRef then sweep the opposite side -> lost 3-4 s)
  const float over = useRef ? 110.0f : 0.0f;
  t0 = millis();
  while (!aborted && millis() - t0 < 2600) {
    update(); readLine();
    float e = hRef - heading();
    if (seen && maxRun >= 2 && fabsf(posC) < 1.6f && (useRef ? (fabsf(e) < 0.6f * fabsf(e0) + 5 || e * dir < 0) : fabsf(e0 - e) > 4)) { brake(); waitMs(30); return true; }
    if (e * dir <= -over) break;                // past the old heading + over
    float u = (e * dir > 0) ? constrain(KP_T * fabsf(e), TURN_MIN, AV_TURN) : (float)PIVOT_PCT + 4;
    drive(-dir * u, dir * u);
  }
  brake(); waitMs(40); readLine();
  if (seen && nBlack >= 1 && fabsf(posC) < 2.5f) return true;      // curved line: the sensor bar is slightly off but PD can still follow
  // 4. Not seen yet (e.g. curved line): small sweep both ways, angle limited, needs >= 2 black channels
  logEv('Z');
  return sweepFind(s > 0 ? -1 : 1, 60, 120, 2, 2.5f);   // v3.8: sweep first toward where the line continues (old version swept back toward the obstacle)
}
// arc toward the line (line curving away, e.g. obstacle on a bend avoided on the outer side): move forward while turning gradually
bool arcFind(int t, float maxDeg, float maxMm) {   // t = +1 turn RIGHT, -1 turn LEFT
  float h0 = heading(), s0 = dist(); uint32_t t0 = millis(); int hits = 0;
  float base = AV_PCT * 0.7f;
  while (!aborted && dist() - s0 < maxMm && millis() - t0 < 4000) {
    update(); readLine();
    if (peakV >= 0.6f && nBlack >= 1) { if (++hits == 1) { enterPos = posC; nb2 = false; } if (maxRun >= 2) nb2 = true; if (hits >= 3 && nb2) { logEv('T'); return true; } } else hits = 0;
    if ((h0 - heading()) * t > maxDeg) break;
    if (t > 0) drive(base, base * 0.35f); else drive(base * 0.35f, base);
  }
  brake(); waitMs(40); coast();
  return false;
}
// FOLLOW THE LINE WHILE MOVING (no stop): the robot returns diagonally to the line at angle psi, as soon as it touches the line
//  1. keep driving (no stop) until the line reaches the MIDDLE of the sensor bar,
//  2. enter an ARC of radius R = sens * cot(psi/2): the arc brings the wheel axle onto the line just as the robot is parallel to it,
//  3. arc done -> return true, the PD line loop continues right away. No stop - center - turn like the old way.
bool mergeLine(float hRef) {
  phase = 'M'; logEv('M');
  const float v = wpidOk() ? oldPct(CATCH_PCT + 5) : constrain(min(cfg.spdRet, CATCH_PCT + 5), 25.0f, 45.0f);   // C3.24: real ~500 mm/s via the PID
  const float hTravel = heading();
  // 1. keep driving until the line reaches the middle of the sensor bar
  float s0 = dist(); uint32_t t0 = millis(); float lastP = 0; bool had = false, centered = false;
  while (!aborted && dist() - s0 < 110 && millis() - t0 < 900) {
    update(); readLine();
    if (seen && nBlack >= 1) {
      if (fabsf(posC) < 0.6f || (had && posC * lastP < 0)) { centered = true; break; }
      lastP = posC; had = true;
    }
    float corr = constrain(2.0f * (hTravel - heading()), -10.0f, 10.0f);
    driveV(v - corr, v + corr);
  }
  if (!centered) return false;                     // let catchLine (with backing up) handle it
  // 2. arc toward the line heading
  float psi = hRef - heading();                    // + = needs to turn left
  if (fabsf(psi) < 8) return true;
  const int dir = psi > 0 ? 1 : -1;
  float R = cfg.sensAx / tanf(fabsf(psi) * 0.5f * DEG_TO_RAD);
  R = constrain(R, cfg.track * 0.5f, 900.0f);
  const float inner = v * (R - cfg.track * 0.5f) / R, outer = v * (R + cfg.track * 0.5f) / R;
  t0 = millis();
  while (!aborted && millis() - t0 < 2000) {
    update(); readLine();
    float e = hRef - heading();
    if (e * dir <= 3) break;                       // (nearly) parallel to the line
    if (dir > 0) driveV(inner, outer); else driveV(outer, inner);   // C3.24: PID keeps the wheel-speed RATIO (raw PWM near the dead band turned far too tight)
  }
  return true;                                     // PD keeps following (small line error is corrected by PD)
}
// drive straight (mm > 0 forward, < 0 BACKWARD) holding heading h, hard brake at the end. Used to bring the wheel axle to the 90-degree corner point.
void moveMM(float mm, float h, float pct, bool fix = true) {
  if (fabsf(mm) < 5) return;
  const int dir = mm > 0 ? 1 : -1; float s0 = dist(); uint32_t t0 = millis();
  float lastD = s0, v = 0; uint32_t tv = millis();
  while (!aborted && millis() - t0 < 1500) {
    update();
    float done = (dist() - s0) * dir;
    if (millis() - tv >= 15) { float dd = dist(); v = 0.6f * v + 0.4f * fabsf(dd - lastD) * 1000.0f / (millis() - tv); lastD = dd; tv = millis(); }
    // stop EARLY based on speed (braking distance ~ v * 0.04 s) so it does not slide past the target point
    if (done >= fabsf(mm) - 3 - v * 0.04f) break;
    float corr = constrain(2.0f * (h - heading()), -10.0f, 10.0f);
    driveV(dir * pct - corr, dir * pct + corr);
  }
  hardStop(dir);
  // still off by > 15 mm (slid past / not reached) -> correct once at low speed
  float err = mm - (dist() - s0);
  if (fix && fabsf(err) > 15) moveMM(err, h, 25, false);
}
// FOLLOW THE LINE NOW (line seen while avoiding, e.g. obstacle between 2 bends): do not finish the whole avoid sequence,
// switch to low-speed PD line following, keep the line steady ~0.2 s then return to the main line loop.
// v3.7: position of the obstacle just avoided (coordinates) - so the line is not followed BACK toward it
float avObX = 0, avObY = 0; bool avObOn = false; float avObOffD = 0;
float obsRelG() { return wrap180(atan2f(avObY - odoY, avObX - odoX) * 57.2958f - heading()); }
bool facingObs() { return avObOn && hypotf(avObX - odoX, avObY - odoY) < 450 && fabsf(obsRelG()) < 45; }
float vSafeMM(float mm) { return sqrtf(2.0f * ARC_DECEL * max(0.0f, mm - ARC_CLEAR)); }
// C3.25 hint: which side the line will leave the sensor bar (+ = right) when the robot is crossing it at an angle -> pivots the right way at once
bool grabLine(float hint = 0) {
  phase = 'G'; logEv('G');
  const float base = oldPct(32);                   // C3.24: was raw 32 % = just above the dead band of the new gearbox -> crawled
  float lastE = (hint != 0 && fabsf(posC) < 1.5f) ? hint : posC; uint32_t t0 = millis(), tPrev = micros(), tLost = 0, tOk = 0;
  while (!aborted && millis() - t0 < 1200) {
    update(); readLine();
    if (facingObs()) { brake(); waitMs(20); return false; }   // v3.7: following BACKWARD toward the obstacle -> stop, let the caller turn 180
    uint32_t now = micros(); float dt = max(1e-4f, (now - tPrev) * 1e-6f); tPrev = now;
    if (!(seen && nBlack >= 1)) {                   // the line just passed -> turn toward the side it was seen
      if (!tLost) tLost = millis();
      if (millis() - tLost > 500) { brake(); waitMs(30); return false; }
      int sg = lastE > 0 ? 1 : -1;                   // +1 = line on the RIGHT
      drive(sg * (PIVOT_PCT + 10), -sg * (PIVOT_PCT + 10));   // C3.24: +10 % (34 % barely turns the new gearbox)
      continue;
    }
    tLost = 0;
    float e = posC, de = (e - lastE) / dt; lastE = e;
    float u = cfg.kp * e + cfg.kd * de;
    driveV(base + u, base - u);
    if (fabsf(e) < 0.8f) { if (!tOk) tOk = millis(); if (millis() - tOk > 80) return true; } else tOk = 0;   // C3.24: 80 ms (was 150)
  }
  return seen;
}
