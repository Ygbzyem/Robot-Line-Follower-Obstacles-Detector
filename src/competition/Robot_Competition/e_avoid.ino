// ---------- obstacle avoidance ----------
int nObs = 0;
// Result of the latest avoid (written to the log)
float avAng = 0, avHalfW = 0, avLat = 0, avPass = 0, avGap = 0, avLen = 0, avOut = 0, avOverOut = 0, avOverPar = 0, avE1 = 0, avE3 = 0, avE5 = 0;
bool avoidObstacle() {
  nObs++; logEv('O');
  // v3.8 HARD BRAKE + BACK UP TO A SAFE DISTANCE: the VL53 sees the brick late (e.g. 22 cm) while the robot runs fast -> the robot slides
  // reached the brick then turned out and swept into it. Now: reverse-brake, read the VL53 again, closer than 'obs x 0.75' then BACK UP (max 15 cm).
  Serial.printf("[OBSTACLE #%d] seen at %u mm\n", nObs, vlMM);
  // C3.19 ARC avoid: keep rolling (no stop, no pivot) unless the brick is already too close to curve around it
  // C3.24: roll straight into the curve only when the speed can still be shed in the distance seen; too fast (long straight) -> hard brake
  //        first (+ back up if too close) like v3.8, then the same curve from standstill. Log 28/11: 1300 mm/s at 294 mm -> slid into the brick.
  const bool arcMode = cfg.avMode == 3;
  const float v0 = 0.5f * (vL + vR), vSafe = vSafeMM(vlMM);
  const bool arcRoll = arcMode && v0 <= vSafe;
  if (arcRoll) Serial.printf("  ARC avoid: no stop (%.0f mm/s <= safe %.0f)\n", v0, vSafe);
  else {
  if (arcMode) Serial.printf("  ARC avoid: too fast (%.0f mm/s > safe %.0f) -> hard brake first\n", v0, vSafe);
  hardStop(); waitMs(60);
  {
    const float want = cfg.obs * 0.75f; float b0 = dist(), hb = heading(); uint32_t tb = millis();
    if (vlMM < want) logEv('B');
    while (!aborted && vlMM < want && b0 - dist() < 150 && millis() - tb < 1500) {
      update(); float corr = constrain(2.0f * (hb - heading()), -8.0f, 8.0f);
      driveV(-28 - corr, -28 + corr);
    }
    if (b0 - dist() > 3) { hardStop(-1); waitMs(40); }
  }
  }
  const float gap = min((float)vlMM, cfg.obs);    // distance from VL53 to the obstacle face AFTER stopping / backing up
  // v3.7: remember the obstacle POSITION (coordinates) -> after re-catching the line, check whether the robot is running BACK toward it
  avObX = odoX + cosf(heading() * 0.0174533f) * (gap + cfg.sensAx * 0.5f + 50); avObY = odoY + sinf(heading() * 0.0174533f) * (gap + cfg.sensAx * 0.5f + 50); avObOn = true;
  auto obsRel = [&]() -> float { return obsRelG(); };   // obstacle angle relative to the robot heading (+ = left)
  auto obsDist = [&]() -> float { return hypotf(avObX - odoX, avObY - odoY); };
  // line caught but FACING the obstacle (+-75 deg, < 70 cm) = following the track backward -> turn 180 deg and catch again
  auto fixDir = [&]() {
    if (obsDist() > 700 || fabsf(obsRel()) > 75) return;
    logEv('D'); phase = 'D';
    float h2 = heading() + (obsRel() > 0 ? -180.0f : 180.0f);   // turn away from the obstacle
    turnTo(h2, cfg.spdTurn, false);
    readLine(); if (!(seen && maxRun >= 2)) sweepFind(1, 50, 100, 2, 2.0f);
  };
  // C3.7: CURVING (heading change > 15 deg in the last 20 cm, or turning > 40 deg/s) -> avoid TOWARD THE BEND (left bend avoid left), otherwise by 'side'
  float dhC = 0; { float d = dist(), best = 1e9; int n = crN < NCR ? crN : NCR;
    for (int k = 0; k < n; k++) { float e = fabsf(d - 200.0f - crD[k]); if (e < best && e < 60.0f) { best = e; dhC = wrap180(heading() - crH[k]); } } }
  const int curveS = (AVOID_ON_CURVE && (dhC > 15.0f || gzSlow > 40.0f)) ? 1 : (AVOID_ON_CURVE && (dhC < -15.0f || gzSlow < -40.0f)) ? -1 : 0;
  const int s = curveS != 0 ? curveS : (cfg.side ? -1 : 1);   // +1 = avoid on the LEFT, -1 = avoid on the RIGHT
  avSideGrab = curveS; avSideHit = false;
  if (curveS) Serial.printf("  ON A CURVE %s (heading change %+.0f deg / 20 cm) -> avoid %s, grab the line as soon as it appears on that side\n", curveS > 0 ? "LEFT" : "RIGHT", dhC, curveS > 0 ? "LEFT" : "RIGHT");
  const float h = heading();
  // C3.8: heading of the line AHEAD (to sweep for the line in the RIGHT DIRECTION on the first try): line heading h, on a bend offset further toward the bend.
  //  sweepFind: +1 = turn RIGHT -> turn toward the side that brings the heading toward hExp. Old version swept by s (avoid left -> sweep RIGHT first)
  //  -> on a left bend the robot swept ~180 deg to the right, caught the line in reverse and then had to turn back (lost 2-3 s).
  const float hExp = h + curveS * 45.0f;
  auto dirExp = [&]() -> int { return wrap180(hExp - heading()) > 0 ? -1 : 1; };
  const float nose = cfg.sensAx + 10;              // robot nose distance from the wheel axle (VL53 at the nose)
  const float faceX = nose + gap;                  // obstacle face distance from the wheel axle
  const float ab = constrain(cfg.aback, 20.0f, 90.0f), sinB = sinf(ab * DEG_TO_RAD);
  float ang, lat, outDist, passMm, halfW = 0, lenAlong = 0;
  phase = '1'; logEv('1');
  const bool flowAvoid = cfg.avMode >= 2;   // v3.5 FLOWING AVOID: after the first turn-out, NO more stop-and-turn: the robot STEERS continuously into the parallel and return segments (~1 s faster)
  if (arcMode) {
    // C3.19 ARC: brick orientation unknown -> lateral offset 'lat' (215 clears a brick lying ACROSS the line), pass the LONG side + 'pass'
    ang = constrain(cfg.aout, 30.0f, 85.0f); lat = max(cfg.lat, 120.0f); outDist = 0; passMm = OB_LONG + cfg.pass;
  } else if (cfg.avMode >= 1) {
    // ===== MANUAL: drive EXACTLY the set distances (adjust on the web: 'Diagonal out', 'Parallel') =====
    ang = constrain(cfg.aout, 30.0f, 90.0f);
    turnTo(h + ang * s, cfg.spdTurn);                  // the turn OUT is still a pivot in place (needs the lateral offset right away so it does not sweep into the brick)
    outDist = max(30.0f, cfg.outMm);
    lat = outDist * sinf(ang * DEG_TO_RAD);          // actual lateral offset from the line
    passMm = max(0.0f, cfg.parMm);
  } else {
    // 1. TURN OUT + MEASURE OBSTACLE WIDTH WITH VL53: when the VL53 beam leaves the obstacle edge (distance jumps) -> compute half the obstacle width.
    //    Minimum out angle = aout (45). Wide / close obstacle -> turn further (max 90) until this angle drives diagonally
    //    so the NOSE CORNER does not touch the obstacle face before getting far enough sideways.
    halfW = 75; ang = 0; bool edge = false;
    float aMin = constrain(cfg.aout, 30.0f, 90.0f);
    uint32_t t0 = millis();
    while (!aborted && millis() - t0 < 1800) {
      update();
      ang = (heading() - h) * s;                      // how many degrees turned outward
      if (!edge && (vlMM > gap + 150 || vlMM > 2000) && ang > 3) {
        edge = true;
        float th = max(0.0f, ang - 5) * DEG_TO_RAD;   // subtract ~5 deg because the VL53 beam is a cone
        halfW = constrain(nose * sinf(th) + (faceX - nose * cosf(th)) * tanf(th), 40.0f, 300.0f);
      }
      if (ang >= 88) break;
      if (ang >= aMin && edge) {
        // check: driving diagonally at this angle, at what lateral offset of the wheel axle does the nose corner on the obstacle side touch the obstacle face?
        float a = ang * DEG_TO_RAD;
        float fwdAtFace = faceX - nose * cosf(a) - ROBOT_HALF_W * sinf(a);          // how far the wheel axle moves before the nose corner reaches the obstacle face
        float latAtFace = max(0.0f, fwdAtFace) * tanf(a) + nose * sinf(a) - ROBOT_HALF_W * cosf(a);
        if (latAtFace >= halfW + 20) break;           // this angle is safe
      }
      float target = 90;                              // keep turning (max 90)
      float e = target - ang;
      float u = constrain(KP_T * e, TURN_MIN + 5, cfg.spdTurn);
      drive(-s * u, s * u);
    }
    brake(); waitMs(40); coast();
    ang = constrain((heading() - h) * s, 20.0f, 95.0f);
    if (!edge) halfW = 150;                           // no edge seen (very wide obstacle) -> avoid wide
    lat = max(cfg.lat, halfW + ROBOT_HALF_W + 30);
    const float a = ang * DEG_TO_RAD;
    const float fwdOut = lat / tanf(max(a, 0.35f));   // wheel axle advance while driving diagonally
    // BRICK 205x95: measured width > 150 mm -> brick lies ACROSS the line (only 95 mm along the line), otherwise ALONG it (205 mm).
    // The wheel axle must pass the BACK FACE of the brick by another 'pass' mm (clearing the robot tail) before turning back.
    lenAlong = (!edge || 2 * halfW > 0.5f * (OB_LONG + OB_SHORT)) ? OB_SHORT : OB_LONG;
    passMm = max(60.0f, faceX + lenAlong + cfg.pass - fwdOut);
    outDist = lat / sinf(a);

  }
  avAng = ang; avHalfW = halfW; avLat = lat; avPass = passMm; avGap = gap; avLen = lenAlong; avOut = outDist;
  Serial.printf("  %s | out angle %.0f | diagonal %.0f (lateral %.0f) | parallel %.0f\n", arcMode ? "ARC" : cfg.avMode >= 2 ? "FLOW" : cfg.avMode ? "MANUAL" : "AUTO", ang, outDist, lat, passMm);
  avE1 = cfg.avMode >= 1 ? lastTurnErr : 0;
  // FROM HERE ON READ THE LINE CONTINUOUSLY: line seen (e.g. a line curving back close) -> FOLLOW NOW, do not finish the avoid sequence
  auto grabDone = [&]() -> bool {
    avGate = false;
    bool ok;
    // v3.7 CROSSING THE LINE (e.g. obstacle between 2 bends: the parallel segment crosses the line behind at a right angle): wide black trace >= 4 channels
    // -> move the WHEEL AXLE onto the line then TURN away from the obstacle (the way the track continues). Old: PD follow -> line slips past -> stop.
    if (nBlack >= 4 && (phase == '2' || phase == '4')) {
      logEv('W'); float rel = obsRel();
      moveMM(cfg.sensAx - 10, heading(), 30);
      int dir = rel < 0 ? -1 : 1;                    // obstacle on the RIGHT -> turn LEFT (sweepFind: +1 = RIGHT)
      ok = sweepFind(dir, 130, 130, 2, 1.8f, PIVOT_PCT + 4, 0, 60, 30);
    } else {
      ok = grabLine();
      if (!ok && facingObs()) { fixDir(); ok = grabLine(); }   // following back toward the obstacle -> turn 180 then follow again
      if (!ok) ok = sweepFind(dirExp(), 40, 80, 2, 2.5f);   // C3.8: sweep first toward where the line continues
    }
    if (ok) fixDir();
    phase = '-'; if (ok) { logEv('o'); return true; } return false; };
  // C2 (avscan 0): narrow track -> do NOT read the line while GOING OUT / PARALLEL (avoid catching the border line), only when RETURNING
  const bool scanOut = cfg.avScan != 0;
  avGRH = h; avGRX = odoX + cosf(h * DEG_TO_RAD) * cfg.sensAx; avGRY = odoY + sinf(h * DEG_TO_RAD) * cfg.sensAx; avGS = s; avGate = false;
  bool found = false; int sA = s;   // C3.23: side actually used (ARC may switch side once when its lane is blocked)
  if (arcMode) {
    // ===== C3.19 ARC AVOID (avmode 3): the avmode 2 plan (out -> parallel -> back to the line) as ONE smooth curve, no stops =====
    // Odometry + gyro in the frame of the old line: x = forward along it, y = sideways toward the avoid side (wheel axle).
    // OUT: steer at 'aout' until half of 'lat', then curve onto the offset 'lat' so it is reached before the nose gets to the brick face.
    // PARALLEL: hold 'lat' until the axle is past the back face (long side 205) + 'pass'. BACK: steer at 'aback' toward the line, merge without stopping.
    const float x0 = odoX, y0 = odoY, c0 = cosf(h * DEG_TO_RAD), s0 = sinf(h * DEG_TO_RAD);
    auto ax = [&]() { return c0 * (odoX - x0) + s0 * (odoY - y0); };
    auto ay = [&]() { return sA * (-s0 * (odoX - x0) + c0 * (odoY - y0)); };
    const float L = lat, xNeed = faceX - nose - ARC_FACE, xRet = faceX + passMm;
    auto steer = [&](float psi, float v) {          // heading h + s*psi (deg); rolling turn, the inner wheel may run slightly backward
      float e = wrap180(h + sA * psi - heading());
      float corr = constrain(ARC_KH * e - ARC_KD * gz, -1.35f * v, 1.35f * v);
      driveV(v - corr, v + corr);
    };
    // C3.21: seen at straight speed (log: 1250 mm/s) -> the out curve ran wide (63 deg, 300 mm forward) -> short reverse brake down to the out speed first
    { const float vOut = cfg.spdOut * cfg.vfull / 100.0f; uint32_t tb = millis();
      while (!aborted && 0.5f * (vL + vR) > vOut + 100 && millis() - tb < 120) { update(); drive(-cfg.brkRev, -cfg.brkRev); }
      if (millis() - tb > 5) Serial.printf("  ARC: braked %lu ms to %.0f mm/s\n", (unsigned long)(millis() - tb), 0.5f * (vL + vR)); }
    uint32_t tA = millis(); bool laneFail = false;
    // C3.23 LANE BLOCKED (track edge / wall / object beside the line): while driving out or parallel, an object < ARC_LANE mm ahead whose hit point
    // lies beside the brick (outside its half-width) but inside the lane the robot sweeps -> stop, back up, avoid on the other side.
    auto laneBlocked = [&](bool par) -> bool {
      (void)par;
      if (!vlOk || vlMM <= 20 || vlMM >= ARC_LANE) return false;
      float rel = wrap180(heading() - h) * sA;      // + = pointing further out
      float hitY = ay() + (nose + vlMM) * sinf(rel * DEG_TO_RAD);   // sideways position of the object the VL53 sees
      return hitY > OB_LONG * 0.5f + 20 && hitY < L + ROBOT_HALF_W + 20;   // beside the brick AND inside the lane the robot will sweep
    };
    const float catchV = cfg.vfull > 100 ? CATCH_PCT * 1158.0f / cfg.vfull : CATCH_PCT;   // C3.20: same REAL catch speed as on the old gearbox (~440 mm/s)
    for (int tryN = 0; tryN < 2; tryN++) {
      bool blocked = false, stall = false; int nRec = 0; float dProg = dist(); uint32_t tProg = millis();
      phase = '2';
      while (!aborted && millis() - tA < 1500) {      // OUT
        update();
        float x = ax(), y = ay();
        if (y >= L - 15 || x >= xRet) break;
        if (laneBlocked(false)) { blocked = true; break; }
        // C3.24: nose < 70 mm from something, or pushing without moving (log: stuck 1.5 s against the brick at -52 deg) -> back up, turn further out
        if (millis() - tProg > 250) { stall = dist() - dProg < 8; dProg = dist(); tProg = millis(); }
        if ((vlOk && vlMM > 20 && vlMM < 70) || stall) {
          if (++nRec > 3) { blocked = true; break; }
          logEv('B'); hardStop(); stall = false;
          moveMM(-60, heading(), 30);
          turnTo(heading() + sA * 20, cfg.spdTurn);
          dProg = dist(); tProg = millis(); continue;
        }
        float psi = atan2f(L - y, max(ARC_LOOK, xNeed - x)) * 57.2958f;
        if (y < 0.5f * L) psi = max(psi, ang);
        steer(constrain(psi, 0.0f, 85.0f), cfg.spdOut);
      }
      if (!blocked) { phase = '4'; logEv('4'); }
      while (!blocked && !aborted && millis() - tA < 4000) {      // PARALLEL
        update();
        if (avSideGrab != 0) { readLine(); static int sh = 0; sh = sideLineNow() ? sh + 1 : 0; if (sh >= 2) { sh = 0; avSideHit = true; logEv('Y'); return grabDone(); } }
        if (ax() >= xRet) break;
        if (laneBlocked(true)) { blocked = true; break; }
        if (millis() - tProg > 300) { if (dist() - dProg < 8) { blocked = true; break; } dProg = dist(); tProg = millis(); }   // C3.24: stuck while parallel
        steer(constrain(atan2f(L - ay(), ARC_LOOK) * 57.2958f, -35.0f, 35.0f), cfg.spdPar);
      }
      if (!blocked) break;
      // C3.23: lane blocked -> stop, face the old heading, back up behind the start point, then the same curve on the OTHER side
      logEv('B'); hardStop();
      Serial.printf("  ARC: lane blocked (VL53 %u mm) -> %s\n", vlMM, tryN ? "both sides blocked" : "other side");
      if (tryN) { laneFail = true; break; }
      turnTo(h, cfg.spdTurn);
      moveMM(-(ax() + 40), h, 30);
      sA = -sA; avGS = sA; avSideGrab = 0; tA = millis();
    }
    if (!scanOut) { avGLim = avCross() * 0.6f; avGate = true; }   // only accept a line once the sensor bar is back inside the offset
    phase = '6'; logEv('5'); int hits = 0;
    while (!laneFail && !aborted && millis() - tA < 6000) {      // BACK to the line
      update(); readLine();
      if (vlOk && vlMM > 20 && vlMM < 90) { logEv('B'); hardStop(); break; }   // C3.23: something right ahead -> do not push into it
      if (avSideGrab != 0) { static int sh2 = 0; sh2 = sideLineNow() ? sh2 + 1 : 0; if (sh2 >= 2) { sh2 = 0; avSideHit = true; logEv('Y'); found = true; break; } }
      if (peakV >= 0.6f && nBlack >= 1 && avGateOK()) {
        if (++hits == 1) { enterPos = posC; nb2 = false; }
        if (maxRun >= 2) nb2 = true;
        if (hits >= 2 && nb2) { logEv('T'); found = true; break; }   // C3.25: 2 reads (was 3) -> caught while the line is still near the bar edge
      } else hits = 0;
      float bar = avCross();                        // C3.20: SENSOR BAR offset from the line (was the axle: the bar is ~100 mm closer at 65 deg)
      if (bar < -0.5f * L) break;                   // C3.21: well past the line (odometry can be ~50-100 mm off after a fast curve: was -45)
      // C3.21: near the line flatten the approach to ARC_CATCH_DEG -> the bar stays over the 2 cm line ~2x longer (photoresistors are slow)
      if (bar < ARC_SLOW) steer(-min(ab, ARC_CATCH_DEG), catchV); else steer(-ab, cfg.spdRet);
    }
  } else {
    phase = '2'; bool hit = straightMM(outDist, h + ang * s, cfg.spdOut, scanOut, 0, false, true, flowAvoid); avOverOut = flowAvoid ? 0 : lastOver;
    if (hit) return grabDone();
    if (!flowAvoid) { phase = '3'; turnTo(h, cfg.spdTurn, scanOut); avE3 = lastTurnErr;
      if (turnHitLine) return grabDone(); }
    // 4. parallel. Only reads the line in the SECOND HALF (wheel axle past the obstacle front) - to catch the line when the obstacle is on a bend
    //    a curved line crossing the path. Needs >= 2 black channels, 3 reads in a row -> no false catch on the obstacle edge / dirt.
    // only read the line once the sensor bar is level with the obstacle front (before that it only sees the obstacle edge)
    phase = '4'; logEv('4'); found = straightMM(passMm, h, cfg.spdPar, scanOut, 0, false, true, flowAvoid); avOverPar = flowAvoid ? 0 : lastOver;
    if (found) return grabDone();
    if (!scanOut) { avGLim = avCross() * 0.6f; avGate = true; }   // from here on only accept a line once the sensor bar is >= 40% back inside the offset
    if (!flowAvoid) { phase = '5'; logEv('5'); turnTo(h - ab * s, cfg.spdTurn, true);   // turning and the line is seen -> follow now
      found = turnHitLine; avE5 = lastTurnErr;
      if (found) return grabDone(); }
    const float need = lat / sinB;
    const float retMin = 0;                          // read the line NOW (a curved line may already be ahead of the sensor bar after the turn)
    // 6. diagonal back: drive fast until the sensor bar is near the line, then SLOW DOWN (CATCH_PCT) so the line is not crossed too far
    const float fastLen = max(0.0f, need - cfg.sensAx - 50.0f / sinB);   // slow down when the sensor bar is ~5 cm from the line
    // touches the line -> NO stop, follow the line now (mergeLine). Only if that fails use the old way (catchLine).
    const bool stopL = cfg.retMode == 1;              // STOP-ALIGN-TURN: brake as soon as the line is touched
    if (!found) { phase = '6'; found = straightMM(fastLen, h - ab * s, cfg.spdRet, true, retMin, stopL); }
    if (!found) found = straightMM(1.8f * need - fastLen, h - ab * s, min(cfg.spdRet, CATCH_PCT), true, 0, stopL);
  }
  if (found && avSideHit) { avSideGrab = 0; return grabDone(); }
  if (found && arcMode) {
    // C3.25 CATCH AND GO: the line is under the bar -> follow it NOW with PD (no merge arc: on the 28/11 log the planned arc ran ~2x wider and
    // lost the line). The robot crosses at ~40-60 deg, so the line leaves the bar on the side it must turn to -> pivot that way at once.
    bool okG = grabLine(-sA * 1.5f);
    if (!okG && facingObs()) { fixDir(); okG = grabLine(); }
    if (!okG) okG = sweepFind(sA > 0 ? -1 : 1, 110, 170, 2, 2.5f, PIVOT_PCT + 12);
    if (okG) { fixDir(); phase = '-'; logEv('o'); return true; }
  }   // C3.7: on a bend - follow the line immediately on the bend side
  bool arc = false, ok = false; avGate = false;
  if (!found && arcMode) {                         // C3.20: ARC passed the line without seeing it -> turn back toward the old heading (the line is behind the bar)
    logEv('X'); ok = sweepFind(sA > 0 ? -1 : 1, 110, 170, 2, 2.5f, PIVOT_PCT + 12);   // C3.21: stronger pivot (34 % stalled on the new gearbox)
    if (ok) { fixDir(); phase = '-'; logEv('o'); return true; }
  }
  if (!found) { phase = '7'; logEv('7'); found = arcFind(sA, 150, 900); arc = true; }
  if (found && !arc && cfg.retMode == 0) ok = mergeLine(h);   // C3.22: ARC follows 'retm' too (1 = stop-align-turn, catches the line even after overshooting)
  if (found && !ok) ok = catchLine(sA, h, !arc);
  if (!ok) { logEv('X'); ok = sweepFind(dirExp(), 130, 170, 2, 2.5f); }   // C3.8: sweep first toward where the line continues (heading h / bend side)   // v3.7: wider sweep (the line may have changed direction - obstacle between 2 bends); if following backward, fixDir turns back
  if (ok) fixDir();
  phase = '-';
  if (ok) { logEv('o'); return true; }
  Serial.println("!! line not recovered after avoidance");
  return false;
}
