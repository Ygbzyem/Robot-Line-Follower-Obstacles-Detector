// ---------- CONTEST RUN ----------
void runCourse() {
  wifiStop();
  if (!cfg.calOk) { Serial.println("!! NOT CALIBRATED - press SET first"); uiBusy("ERROR", "NOT CALIBRATED", "Page 5 -> SET"); beep(1, 600); delay(1200); return; }
  Serial.printf("\n=== RUN  sp %d vmax %d kp %.1f kd %.2f | MPU %s VL53 %s ===\n",
                cfg.base, cfg.vmax, cfg.kp, cfg.kd, mpuOk ? "OK" : "NO", vlOk ? "OK" : "NO");
  uiBusy("GET READY", "KEEP ROBOT STILL", "gyro calibrating...");
  beep(1, 120);
  if (mpuOk) calibrateGyro(); else delay(1000);
  uiGo();
  syncButtons(); aborted = false;
  mapOff = 0; kNode = 0; mapBad = 0; lastProfH = 0; recOn = runMode == 1; mapUse = runMode == 2 && mapOk;
  if (recOn) { nProf = nNode = 0; mapOk = false; }
  if (cfg.wpid && !wpidOk()) Serial.println("!! Wheel speed PID NOT active: type 'wcal' (measure wheel speed) once");
  Serial.printf("MODE: %s%s\n", MODEN[runMode], runMode == 2 && !mapOk ? " - NO MAP -> NORMAL run" : "");
  runActive = true; avObOn = false; avExitFilter = false; avGate = false; adc2Zero = 0; stuckEv = 0; nBack = 0; for (int i = 0; i < 8; i++) sStuck[i] = false; nEv = 0; cntL = 0; cntJ = 0; nObs = 0; vlOn = true; spinStop = false; spinAcc = 0; tSpin = millis(); tRun0 = millis(); d0 = dist(); nTr = 0; tracing = true; nCap = 0; capTrig = -1; capLastD = -1e9; nCx = 0; phase = '-'; vlMinRun = 8190; vlN = 0;
  float lastErr = 0, lastPos = 0, spd = cfg.base, finStart = -1, hFin = 0;
  // FIX-001: the filter belongs to the current line-following session, do not keep samples from before the turn/search.
  float smoothPos = 0, filtDe = 0;
  uint8_t lineCtl = 0;   // 0: needs init, 1: nearJ, 2: filtered line following
  uint32_t tPrev = micros(), tStraight = millis(), tP = 0, loops = 0;
  int hint = 0; bool wasJunc = false; const char* why = "STOP BUTTON";
  float hRef = heading(); jPref = cfg.pref; lastProfH = heading(); crumbReset(); gClus = false;
  uint8_t wrongWayFixes = 0;    // number of times a reversed line catch was corrected in this run
  float jD[4] = {-1e9, -1e9, -1e9, -1e9}; int jI = 0;   // v3.1: positions of the last 4 junctions
  auto inCluster = [&]() { int n = 0; for (float x : jD) if (dist() - x < 450) n++; return n >= 2; };
  // C3.1 REAL JUNCTION (T / 4-way: 2 separate black traces, or black covering the WHOLE bar) - L corners / square pulses (flare on one side only) DO NOT count.
  // >= 2 real junctions within 50 cm = inside a SQUARE CLUSTER -> only then use the old handling (cluster 1).
  float jT[4] = {-1e9, -1e9, -1e9, -1e9}; int jTI = 0; bool jTwo = false; float jS0 = 0;
  // C3.3 'GRID' MODE IN SQUARE CLUSTERS (cluster 1): entering a cluster (perpendicular T - black covering the WHOLE bar) -> slow down, at EVERY junction:
  // knows whether the junction has a LEFT / RIGHT branch (black trace flaring to the edge) and whether the STRAIGHT line continues (20 mm after the junction) -> pick the branch with the heading CLOSEST
  // main heading (hRef) (equal -> pref). Side branch -> bring the WHEEL AXLE to the junction CENTER then turn into the branch (log 'Q').
  // (before: the PID only passed the side branch for ~0.1 s -> missed the branch -> robot circled / ran backward depending on the cluster offset up or down)
  bool gridOn = false; float gridJ = -1e9, gridCand = -1e9; uint8_t clusterPref = 0;
  float cxArmR = -1e9, cxArmL = -1e9, cxSlide = 0, cxPendD = 0, cxHoldD = 0; int cxPend = 0;   // C3.31 circle entry: where a separate trace appeared at D8 / D1, its slide to the line (mm)
  float cxCandD = -1e9;   // C3.27 circle cluster candidate (distance where the split was seen)
  int qMB = 0; float hexW = -1e9, hRefHex = 0, dCv = -1e9, cvH0 = 0, dCircle = -1e9;   // C3.11 hexagon cluster: hexW = position of the last Y-junction, hRefHex = locked main heading
  float hexD = -1e9, sqCandD = -1e9; bool qPend = false; float qL = 0, qR = 0, qLc = 0, qD0 = 0, qD1 = 0, qH0 = 0; bool qFull = false; bool qFast = false;
  auto inSqCluster = [&]() { int n = 0; for (float x : jT) if (dist() - x < 500) n++; return n >= 2; };   // >= 2 junctions within 45 cm = inside a CLUSTER
  float lastRD = -1e9, lastLD = -1e9, lastBD = -1e9, lastShapeD = -1e9, lastRecD = -1e9;   // lastBD: both edges AT ONCE (real T-junction)   // v2.9.1: position (encoder) when a branch last touched the RIGHT / LEFT edge of the sensor bar
  int cornerSide = 0; uint32_t tCorner = 0, tCentered = millis(); float dCornerBar = 0, lastSeenD = dist();   // 90-degree corner: side, when seen, sensor bar position at the corner
  float centeredD = -1e9;
  uint8_t nR = 0, nL = 0; bool heldEdgeLogged = false;
  // C3.10 START INSIDE THE BLACK BOX: the sensor bar sees almost all black (>= 6 channels) -> do NOT follow the line (the wide black trace makes PD wobble left and right),
  // drive STRAIGHT holding the gyro heading, ramp up, until the sensor bar leaves the box (<= 4 black channels, stable), then drive START_GO mm more before following the line.
  // Line right after the box off-center (|pos| > 1, robot placed slightly skewed / sharp bend) or no line seen -> stop early and let PD / line search handle it.
  readLine();
  if (nBlack >= 6) {
    phase = 'P'; logEv('P');
    const float h0 = heading(); const float s0 = dist(); float dOut = -1e9; uint32_t t0 = millis();
    while (!aborted && millis() - t0 < 2500 && dist() - s0 < START_MAX) {
      update(); readLine();
      if (nBlack >= 6) dOut = -1e9;                                  // still inside the black box
      else if (dOut < -1e8) { if (nBlack <= 4) dOut = dist(); }      // just left the box edge
      else if (dist() - dOut >= START_GO || (seen && nBlack >= 1 && fabsf(posC) > 1.0f) || (!seen && dist() - dOut >= 30)) break;
      float b = min((float)cfg.base, 35.0f + (millis() - t0) * 0.08f);
      float corr = constrain(2.0f * (h0 - heading()) - 0.05f * gz, -b * 0.5f, b * 0.5f);
      driveV(b - corr, b + corr);
    }
    phase = '-'; tPrev = micros(); tStraight = millis(); lastErr = 0; hRef = heading();
  }
  while (!aborted) {
    update(); readLine(); loops++; mapRecTick();
    uint32_t now = micros(); float dt = max(1e-4f, (now - tPrev) * 1e-6f); tPrev = now;
    float d = dist() - d0;
    // FINISH (v2.9.6): wide black box. From when the sensor bar touches the box edge: HOLD HEADING straight (no PD -> not pulled left),
    // black continuously for FIN_LEN mm = definitely the finish box -> drive on until 'fgo' mm from the box edge then brake -> robot sits in the middle of the box.
    // If the black ends before FIN_LEN (just a crossbar / T-junction) -> normal line following.
    if (d > cfg.finMin && (nBlack >= 7 || (finStart >= 0 && nBlack >= 5))) {
      if (finStart < 0) { finStart = d; hFin = heading(); }
      if (d - finStart >= FIN_LEN) {
        why = "TO FINISH"; logEv('F'); phase = 'F'; mapNode('F', 0);
        float rest = cfg.finGo - (d - finStart);
        if (rest > 5) moveMM(rest, hFin, min(max(spd, 30.0f), 45.0f), false); else hardStop();
        break;
      }
      float b = min(spd, 45.0f);
      float corr = constrain(2.0f * (hFin - heading()) - 0.05f * gz, -b * 0.6f, b * 0.6f);
      driveV(b - corr, b + corr);
      continue;
    } else finStart = -1;
    // OBSTACLE
    if (vlOn && vlOk && seen && !junc && vlMM > 20 && vlMM < cfg.obs) {
      inAvoid = true; jPref = cfg.pref; gClus = false;            // while avoiding: follow the line on a fixed preferred side, as in v2.8
      if (mapUse) mapSync(mapFind(mapPos(), "O", 350));
      mapNode('O', 0);
      bool okA = avoidObstacle(); avSideGrab = 0;
      mapNode('o', 0); if (mapUse) mapSync(mapFind(mapPos(), "o", 400));
      inAvoid = false; hRef = heading(); tStraight = millis(); cornerSide = 0; lastRD = lastLD = lastBD = -1e9; avObOffD = dist() + 400;
      if (!okA) { why = "OBSTACLE AVOID FAILED"; break; }
      if (cfg.nobs && nObs >= cfg.nobs) vlOn = false;   // nobs 0 = unlimited
      lineCtl = 0; centeredD = -1e9; nR = nL = 0;
      lastErr = 0; tPrev = micros(); spd = min(cfg.base * 0.7f, 45.0f); continue;
    }
    // v3.7: 40 cm after the avoid: if running TOWARD the obstacle (following backward) -> turn 180 and catch the line again
    if (avObOn) {
      if (dist() > avObOffD) avObOn = false;
      else if (seen && facingObs()) {
        logEv('D'); phase = 'D'; float h2 = heading() + (obsRelG() > 0 ? -180.0f : 180.0f);
        turnTo(h2, cfg.spdTurn, false); readLine(); if (!(seen && maxRun >= 2)) sweepFind(1, 50, 100, 2, 2.0f);
        lineCtl = 0; centeredD = -1e9; nR = nL = 0;
        phase = '-'; lastErr = 0; tPrev = micros(); spd = min(spd, cfg.cornerSpd); avObOn = false; continue;
      }
    }
    // remember the branch/corner side for use when the line is lost
    if (junc) {
      static uint32_t tJ = 0;
      if (!wasJunc && millis() - tJ > 300) { logEv('J'); jD[jI++ & 3] = dist(); }
      tJ = millis();
    }
    if (junc && !wasJunc) { jTwo = false; jS0 = dist(); }
    if (junc && (nBlob >= 2 || (b0s <= 1 && b0e >= 6))) jTwo = true;   // 2 separate traces, or black COVERING THE WHOLE BAR (T from the base, 4-way)
    if (!junc && wasJunc && jTwo && dist() - jS0 >= 8.0f) jT[jTI++ & 3] = dist();
    if (junc && !wasJunc) { qL = qR = 0; qFull = false; qFast = false; qMB = 0; qLc = lineC; qD0 = dist(); qH0 = heading(); }
    if (junc) {
      if (b0s <= 1 && bLe >= 6) qFull = true;
      // C3.15: a real hexagon Y splits SYMMETRICALLY around the line the robot was centered on. In the square cluster the
      //  bar sometimes sees two lines at both edges (corner crossed at an angle, right after a search) -> was taken for a Y
      //  ('H' inside the square cluster) -> square grid mode blocked -> random loops. Now: line centered before the junction,
      //  one branch on each side of it, at similar distances.
      if (nBlob >= 2 && bLs - b0e >= HEX_GAP && dist() - qD0 < HEX_SPLIT && fabsf(qLc) < 1.5f) {
        float c0 = 0.5f * (b0s + b0e) - 3.5f, cL = 0.5f * (bLs + bLe) - 3.5f;
        if (c0 < qLc - 1.2f && cL > qLc + 1.2f && fabsf((qLc - c0) - (cL - qLc)) < 2.0f) qFast = true;
      }   // C3.11: 2 branches SPLITTING FAST (60-degree angle) = hexagon Y-junction; 2 touching circles split very slowly
      qMB = max(qMB, nBlob);
      // C3.5: at a PERPENDICULAR T (black covers the whole bar, 1 trace) on the main heading = may be the ENTRY of a square cluster -> side chosen by pclust
      if (qFull && qMB == 1 && fabsf(wrap180(heading() - hRef)) < 30.0f && dist() - hexD > 600.0f) sqCandD = dist();
      if (qMB >= 2) sqCandD = -1e9;                    // splitting into 2 diagonal branches = Y-junction (hexagon) -> not one
      qL = max(qL, lineC - (b0s - 3.5f)); qR = max(qR, (bLe - 3.5f) - lineC);
    }
    // C3.29 CIRCLE CLUSTER = FOLLOW THE ARCS along the S-path through the touching points (user rule 28/11: the robot must stay on the
    //  line, no driving straight across). Path: top of the 1st bottom circle -> bottom of the 1st top circle -> top of the 2nd bottom circle
    //  -> ... -> exit line. Line heading swings about +-30 deg around the approach heading hRef; at each touching point two arcs split:
    //  one keeps curving away, the other curves BACK toward hRef. Rule: rebuild the followed line in world coordinates (odometry + bar
    //  position), take its heading at the bar; line heading right of hRef -> follow the LEFT edge, left of hRef -> follow the RIGHT edge
    //  (hysteresis CX_HYS). Robot heading is not used: the bar is 115 mm ahead, so the robot heading lags the line by ~1/4 wave.
    //  Exit: the line under the bar is straight and on hRef for CX_STR mm. Line lost / CX_MAX mm -> normal line following / search.
    // C3.31 ENTRY DETECTOR, built from the real 2 mm capture (C3.30 log 28/11): a SEPARATE trace appears at the outer channel (D8 or D1)
    //  with a white gap to the line, slides inward and MERGES with the line within CX_ARM mm, while driving straight = an arc of the circle
    //  cluster joining the line. A 90-degree corner / T branch starts AT the line (no gap); a hexagon Y splits (merged -> separate).
    //  Works on raw channel values: the readLine() noise filter drops a 1-channel trace, so it never becomes a 'junction' on a 16-20 mm line.
    int cxFire = 0;
    {
      const int li = constrain((int)lroundf(lineC + 3.5f), 0, 7);
      const bool straightNow = fabsf(wrap180(heading() - hRef)) < 20.0f && fabsf(gzSlow) < 40.0f;
      bool gapR = false, gapL = false, contR = true, contL = true;
      for (int j = li + 1; j < 7; j++) if (val[j] < 0.35f) gapR = true;
      for (int j = 1; j < li; j++) if (val[j] < 0.35f) gapL = true;
      int oR = -1, oL = 8; for (int j = 7; j > li; j--) if (val[j] > 0.5f) { oR = j; break; }
      for (int j = 0; j < li; j++) if (val[j] > 0.5f) { oL = j; break; }
      for (int j = li; j <= oR; j++) if (val[j] < 0.35f) contR = false;
      for (int j = oL; j <= li; j++) if (j >= 0 && val[j] < 0.35f) contL = false;
      if (oR < 0) contR = false;
      if (oL > 7) contL = false;
      if (!seen || !straightNow || inAvoid) cxArmR = cxArmL = -1e9;
      else {
        if (cxArmR < -1e8 && val[7] > 0.5f && gapR && li <= 5) cxArmR = dist();
        if (cxArmL < -1e8 && val[0] > 0.5f && gapL && li >= 2) cxArmL = dist();
        if (cxArmR > -1e8 && (dist() - cxArmR > CX_ARM || val[0] > 0.5f)) cxArmR = -1e9;
        if (cxArmL > -1e8 && (dist() - cxArmL > CX_ARM || val[7] > 0.5f)) cxArmL = -1e9;
        if (cxPend == 0 && cxArmR > -1e8 && contR && oR < 7 && dist() - cxArmR >= 8.0f) { cxPend = 1; cxSlide = dist() - cxArmR; cxPendD = cxHoldD = dist(); cxArmR = -1e9; }
        else if (cxPend == 0 && cxArmL > -1e8 && contL && oL > 0 && dist() - cxArmL >= 8.0f) { cxPend = -1; cxSlide = dist() - cxArmL; cxPendD = cxHoldD = dist(); cxArmL = -1e9; }
      }
      // C3.31: after the merge an arc TOUCHING the line stays merged with it (wider than the line on that side) for several cm; a T branch
      //  crossed at an angle is only a line width wide and is gone after ~2 cm. Confirm only when it stays merged for CX_HOLD mm.
      if (cxPend != 0) {
        bool wider = false;   // black still beyond the line on the trace side (merged or separate again)
        if (cxPend > 0) { for (int j = li + 1; j <= 7; j++) if (val[j] > 0.5f) wider = true; }
        else            { for (int j = 0; j < li; j++) if (val[j] > 0.5f) wider = true; }
        if (wider) cxHoldD = dist();
        if (!seen || !straightNow || dist() - cxHoldD > 4.0f) cxPend = 0;
        else if (dist() - cxPendD >= CX_HOLD) { cxFire = cxPend; cxPend = 0; }
      }
    }
    if (cxFire != 0 && cfg.clusterMode && !gridOn && dist() - hexW > HEX_MM) {
      cxArmR = cxArmL = -1e9;
      {
        logEv('E'); phase = 'E';
        const float hC = hRef, d0c = dist();
        int side = cxFire > 0 ? 0 : 1;          // arc joins from the right -> keep the LEFT edge (stay on the approach line until it merges)
        const float slide = cxSlide;
        float wHalf = 1.0f;                     // half line width (channels), learned on plain line
        const int NP = 32; float px[NP], py[NP], pd[NP]; int np = 0;   // followed line points, every ~3 mm
        float psiL = 0, strLen = 0, lostLen = 0, lastD = dist(), ePrev = lineC, eF = lineC, eT = lineC, maxDev = 0; int exitWhy = 0, nSw = 0; float swD = -1e9;
        uint32_t tc = millis(), tp = micros();
        const float v = CX_V;
        while (!aborted && millis() - tc < 4000) {
          update(); readLine();
          uint32_t now = micros(); float dt = max(1e-4f, (now - tp) * 1e-6f); tp = now;
          float trav = dist() - d0c, dd = dist() - lastD; lastD = dist();
          if (trav > CX_MAX) { exitWhy = 2; break; }
          if (!seen) { lostLen += dd; if (lostLen > 50.0f) { exitWhy = 3; break; } driveV(v + cfg.kp * eF, v - cfg.kp * eF); continue; }
          lostLen = 0;
          // line candidates: each trace gives the line at its left and right edge (one line if the trace is one line wide).
          // Keep the candidate nearest to the line followed so far; only when the followed line FORKS (two candidates both close)
          // pick the one on the chosen side. A far arc touching the bar end is never taken (it is not close).
          auto edgeL = [&](int i) { float o = i > 0 ? val[i - 1] : 0.0f; return (i - 1) + constrain((0.5f - o) / max(0.05f, val[i] - o), 0.0f, 1.0f); };
          auto edgeR = [&](int i) { float o = i < 7 ? val[i + 1] : 0.0f; return (i + 1) - constrain((0.5f - o) / max(0.05f, val[i] - o), 0.0f, 1.0f); };
          if (nBlob == 1 && nBlack <= 3 && edgeR(b0e) - edgeL(b0s) < 2.8f) wHalf += 0.03f * (constrain(0.5f * (edgeR(b0e) - edgeL(b0s)), 0.6f, 1.4f) - wHalf);
          float cand[6]; int nc = 0;
          auto addTrace = [&](int i0, int i1) {
            float l = edgeL(i0) + wHalf - 3.5f, r = edgeR(i1) - wHalf - 3.5f;
            if (r - l < 1.2f) cand[nc++] = 0.5f * (l + r); else { cand[nc++] = l; cand[nc++] = r; }   // < 1.2: one line (crossed at an angle it looks wider)
          };
          // own scan of the raw channels: at 12 mm spacing a 16-20 mm line often blackens ONE channel, which readLine() drops as noise
          for (int i = 0; i < 8 && nc < 3; ) {
            if (val[i] <= 0.5f) { i++; continue; }
            int j = i; while (j < 7 && val[j + 1] > 0.5f) j++;
            addTrace(i, j); i = j + 1;
          }
          if (nc == 0) addTrace(b0s, b0e);
          int bi = 0; for (int i = 1; i < nc; i++) if (fabsf(cand[i] - eT) < fabsf(cand[bi] - eT)) bi = i;
          for (int i = 0; i < nc; i++) if (i != bi && fabsf(cand[i] - eT) < CX_FORK && (side ? cand[i] > cand[bi] : cand[i] < cand[bi])) bi = i;
          float e = cand[bi]; if (fabsf(e - eT) > 0.5f) np = 0;   // jumped to another line -> rebuild its heading from scratch
          eT = e;
          // rebuild the followed line (world) and its heading at the bar
          float hr = heading() * DEG_TO_RAD, lx = odoX + cosf(hr) * cfg.sensAx + sinf(hr) * e * CX_PITCH, ly = odoY + sinf(hr) * cfg.sensAx - cosf(hr) * e * CX_PITCH;
          if (np == 0 || dist() - pd[(np - 1) % NP] >= 3.0f) { px[np % NP] = lx; py[np % NP] = ly; pd[np % NP] = dist(); np++; }
          int k = np - 1, j = k; while (j > 0 && j > np - NP && dist() - pd[(j - 1) % NP] <= CX_BASE) j--;
          float psiOld = psiL;
          if (k - j >= 4) psiL = atan2f(py[k % NP] - py[j % NP], px[k % NP] - px[j % NP]) * RAD_TO_DEG;
          float err = wrap180(psiL - hC);
          if (dist() - swD > 30.0f) {             // no flip-flop: a real side change is >= 50 mm from the next touching point
            if (err < -CX_HYS && side != 0) { side = 0; nSw++; swD = dist(); } else if (err > CX_HYS && side != 1) { side = 1; nSw++; swD = dist(); }
          }
          maxDev = max(maxDev, fabsf(err));
          // exit: straight line on hRef (not just the top of an arc) for CX_STR mm, after the arcs
          bool str = k - j >= 4 && fabsf(err) < 8.0f && fabsf(wrap180(psiL - psiOld)) < 2.0f && nBlack <= 3 && fabsf(gz) < 60.0f;
          strLen = str ? strLen + dd : 0;
          if (strLen >= CX_STR && trav > 250.0f && nSw >= 2) { exitWhy = 1; break; }
          eF = e; float de = (e - ePrev) / dt; ePrev = e;
          float u = cfg.kp * cfg.kpBoost * e + cfg.kd * de;
          driveV(v + u, v - u);
        }
        snprintf(cxLog[nCx % 4], sizeof cxLog[0], "CIRCLES at %.0f mm: arcs %.0f mm (entry slide %.0f mm), %d edge switches, line heading max %.0f deg -> %s",
                 d0c - d0, dist() - d0c, slide, nSw, maxDev, exitWhy == 1 ? "exit line found" : exitWhy == 3 ? "line lost, search" : "too long, normal following");
        Serial.println(cxLog[nCx % 4]); nCx++;
        logEv(exitWhy == 1 ? 'e' : 'X'); cxCandD = -1e9;
        hRef = hC; gridOn = false; gridCand = -1e9; hexW = -1e9; dCv = -1e9; crLastD = dist();
        lineCtl = 0; centeredD = -1e9; nR = nL = 0; phase = '-'; lastErr = 0; tPrev = micros(); spd = min(spd, (float)cfg.cornerSpd);
        cornerSide = 0; lastRD = lastLD = lastBD = -1e9; tStraight = millis(); wasJunc = false;
        lastPos = eF; smoothPos = eF;            // line search (if lost) turns toward where the line was
        continue;
      }
    }
    if (cxCandD > -1e8 && dist() - cxCandD > 220.0f) cxCandD = -1e9;
    // C3.11 HEXAGON CLUSTER: Y-junction (black trace SPLITTING into 2 slanted branches) -> enable hexagon mode for HEX_MM (each new Y-junction extends it)
    if (!junc && wasJunc && cfg.clusterMode && cfg.jMode && !inAvoid && qFast && fabsf(gzSlow) < HEX_GZ && dist() - qD0 < 90.0f) {   // large gzSlow = touching circles, not a hexagon
      if (dist() - hexW > HEX_MM) { logEv('H'); if (dist() - hexW > 3.0f * HEX_MM) hRefHex = qH0; }   // just ENTERED the cluster: lock the main heading = ROBOT heading at the first Y-junction (left the cluster briefly and re-entered -> keep the old heading)
      // C3.11b: the previous version used hRef - hRef stands still while curving (|gz| > 40) -> entering the hexagons RIGHT AFTER A BEND made the main heading = heading BEFORE the bend (wrong) -> wrong compensation -> circling
      hexW = hexD = dist(); gridOn = false;
    }
    if (junc && dist() - hexW < HEX_MM) hexW = dist();   // inside the cluster: every junction extends hexagon mode (C3.15: hexW only - hexD blocks square grid mode, set only by a real Y)
    if (!junc && wasJunc && cfg.clusterMode && cfg.jMode && !inAvoid && fabsf(gzSlow) < 70.0f && dist() - qD0 < 90.0f) {
      // C3.4: PERPENDICULAR T (black covers the whole bar, 1 trace - not splitting into 2 branches) on the main heading = ENTERING A SQUARE CLUSTER.
      //       Y-junction (black covering the bar then SPLITTING into 2 diagonal branches) = HEXAGON / honeycomb -> NOT latched in the grid for 60 cm (beyond the hexagon frame)
      if (qFull && qMB >= 2) { hexD = dist(); gridOn = false; }
      // C3.26: a square-cluster ENTRY is a pure T (no straight line after it). At the touching points of the CIRCLE cluster the black also covers
      //  the bar, but the arc continues straight on -> latching grid mode there made the robot stop-and-pivot (Q) inside the circles and loop.
      //  Now only a CANDIDATE here; confirmed 20 mm after the junction only if no line continues straight ahead.
      if (qFull && qMB == 1 && fabsf(wrap180(heading() - hRef)) < 30.0f && dist() - hexD > 600.0f) { if (gridOn) gridJ = dist(); else gridCand = dist(); }
      if (gridOn) { qPend = (qL >= 2.0f || qR >= 2.0f || qFull); qD1 = dist(); gridJ = dist(); }
    }
    if (gridCand > -1e8 && !junc && dist() - gridCand >= 20.0f) {                 // C3.26: confirm the square cluster only on a pure T
      bool straightOn = seen && fabsf(posC - qLc) < 1.3f;
      if (!straightOn) { gridOn = true; gridJ = dist(); }
      gridCand = -1e9;
    }
    if (gridOn && dist() - gridJ > 450.0f) gridOn = false;                       // 45 cm without a junction = out of the cluster
    wasJunc = junc;
    if (qPend && !junc && (!seen || dist() - qD1 >= 20.0f)) {
      qPend = false;
      bool hasS = seen && fabsf(posC - qLc) < 1.3f, hasL = qFull || qL >= 2.0f, hasR = qFull || qR >= 2.0f;
      float h0 = qH0, best = 1e9; int pick = 0;                                     // 0 straight, -1 left, +1 right
      auto cost = [&](float d) { return fabsf(wrap180(d - hRef)); };
      if (hasS) { best = cost(h0); pick = 0; }
      // left = heading increases (+90), right = heading decreases (-90); equal (+-15 deg) -> by pref
      if (hasL) { float c = cost(h0 + 90); if (c < best - 15 || (fabsf(c - best) <= 15 && clusterPref == 0 && pick != 0)) { best = c; pick = -1; } }
      if (hasR) { float c = cost(h0 - 90); if (c < best - 15 || (fabsf(c - best) <= 15 && clusterPref == 1 && pick != 0) || (pick == 0 && !hasS)) { best = c; pick = 1; } }
      if (!hasS && pick == 0) pick = 0;                                            // no clear branch -> let line-loss handling deal with it
      if (pick != 0 && seen) {                                                    // straight line still present but a side branch is chosen -> turn at the junction center
        logEv('Q'); phase = 'Q';
        float mv = 0.5f * (qD0 + qD1) + cfg.sensAx - 5 - dist();
        if (mv > 10) moveMM(mv, heading(), max(30.0f, min(spd, (float)cfg.vCluster)));
        else { hardStop(); if (mv < -10) moveMM(mv, heading(), 30); }
        phase = 'S'; sweepAvoidH = hRef; backH = 1e9;
        bool okQ = sweepFind(pick, 120, 120, 2, 1.8f, PIVOT_PCT + 4, 50, cfg.spdTurn, 40);
        if (!okQ && backH < 1e8) { turnTo(backH, PIVOT_PCT + 4, true); readLine(); okQ = turnHitLine || (seen && maxRun >= 2); }
        sweepAvoidH = 1e9; phase = '-';
        if (!okQ) { why = "LINE LOST"; break; }
        lineCtl = 0; centeredD = -1e9; nR = nL = 0;
        lastRecD = dist(); jRecD = dist(); jCom = 0; jPend = 0; lastErr = pos; tPrev = micros(); gridJ = dist();
        spd = max((float)cfg.cornerSpd * 0.8f, 30.0f); tStraight = millis(); cornerSide = 0; lastRD = lastLD = lastBD = -1e9;
        continue;
      }
      if (pick != 0 && !seen) { cornerSide = pick; lastRD = lastLD = lastBD = -1e9; if (pick > 0) lastRD = dist(); else lastLD = dist(); tCorner = millis(); dCornerBar = 0.5f * (qD0 + qD1); }
    }
    // 90-DEGREE CORNER / SHARP BEND: the black trace touches the sensor bar EDGE (D1-D2 or D7-D8) and is >= 3 channels wide -> the bar is right at the corner.
    // Record the POSITION (encoder) now + the turn side, and slow down so the robot does not overshoot the corner.
    if (seen && nBlack >= 1) {
      lastSeenD = dist();
      if (fabsf(posC) < 1.5f && !junc) tCentered = millis();
      // FIX-001: followed the CENTER of the narrow line continuously for 20 mm -> the old corner is passed.
      // Allow the next zigzag apex on the other side while gz is still large; do not unlock
      // just because the L corner apex sweeps briefly across the middle of the sensor bar while cornering.
      if (!junc && maxRun >= 1 && fabsf(posC) < 0.8f) {   // C3.33: maxRun >= 1 (at 12 mm spacing the line often blackens ONE channel -> the lock never cleared)
        if (centeredD < -1e8) centeredD = dist();
        if (cornerSide != 0 && dist() - centeredD >= 20.0f) {
          cornerSide = 0; lastRD = lastLD = lastBD = -1e9;
          heldEdgeLogged = false; logEv('a');
        }
      } else centeredD = -1e9;
      // v2.9.1: REAL TURN BRANCH = black trace touching the OUTERMOST channel (still working) and >= 3 wide, or 1 channel in and >= 4 wide.
      // (old: only needed D2 touched + width 3 -> a 2 cm line slightly left (D2-D4) was taken as a LEFT CORNER -> at a right corner the robot turned LEFT)
      int lo = 0, hi = 7;
      while (lo < 7 && (sStuck[lo] || (cfg.maskBits >> lo & 1))) lo++;
      while (hi > 0 && (sStuck[hi] || (cfg.maskBits >> hi & 1))) hi--;
      bool edgeR = (bLe >= hi && bLe - bLs >= 2) || (bLe >= hi - 1 && bLe - bLs >= 3);
      bool edgeL = (b0s <= lo && b0e - b0s >= 2) || (b0s <= lo + 1 && b0e - b0s >= 3);
      // v2.9.6: the right edge must be seen CONTINUOUSLY for >= 3 reads to count (a single noisy read on D1/D8 is no longer taken as a corner)
      nR = edgeR ? min(nR + 1, 50) : 0; nL = edgeL ? min(nL + 1, 50) : 0;
      edgeR = nR >= 3; edgeL = nL >= 3;
      // LOCK AGAINST FALSE CATCH OF THE LOWER EDGE WHILE ARCING THROUGH A 90-DEGREE L CORNER:
      // When the robot starts rolling the arc into a corner (e.g. turning LEFT), the corner apex sweeps across to the opposite edge (RIGHT edge)
      // before the sensor bar passes the line. If lastRD/cornerSide is updated while the robot is pivoting (|gz| > 95) or
      // within the first 80 mm after the corner is committed -> the robot would reverse its turn direction (turning RIGHT at a LEFT corner -> 180-degree U-turn)!
      if (edgeR && edgeL) {
        lastBD = lastRD = lastLD = dist();
        cornerSide = jPref ? 1 : -1;
        if (millis() - tCorner > 300) logEv('K');
        tCorner = millis(); dCornerBar = dist();
      } else if (edgeR || edgeL) {
        int newSide = edgeR ? 1 : -1;
        bool sameOrFresh = (cornerSide == 0) || (cornerSide == newSide) || (dist() - dCornerBar > 85.0f && fabsf(gz) < 95.0f) || dist() - dCornerBar > 200.0f;   // C3.33: 200 mm after the corner the lock is stale even while swinging
        if (sameOrFresh) {
          heldEdgeLogged = false;
          if (edgeR) lastRD = dist();
          if (edgeL) lastLD = dist();
          cornerSide = newSide;
          if (millis() - tCorner > 300) logEv('K');
          tCorner = millis(); dCornerBar = dist();
        } else if (!heldEdgeLogged) { logEv('h'); heldEdgeLogged = true; }
      }
      // v3.4 SHAPE: 90-degree corner = black trace FLARING from the middle to the edge (middle still black). Curve = trace SLIDING to the edge (middle already white).
      if ((edgeR && bLs <= 4) || (edgeL && b0e >= 3)) lastShapeD = dist();
    } else { centeredD = -1e9; nR = nL = 0; }
    // JUNCTIONS INSIDE CLUSTERS (jMode 1 = KEEP HEADING): keep the original v3.8 logic to pass THROUGH the 3-square cluster and the hexagon cluster!
    // Note: wrap180 keeps hRef correct when the accumulated turn angle exceeds 180 deg in later runs.
    // C3: hRef follows the robot heading only when driving NEARLY STRAIGHT (|gz| < 40 deg/s): on circles hRef is not dragged around
    //     -> at the joint of 2 circles the robot takes the branch that KEEPS THE HEADING, instead of looping one circle forever.
    // C3.11 HEXAGON: like the square cluster (gridH) - inside the cluster LOCK the main heading = heading when entering, do NOT let hRef drift along the hexagon edges
    //  (edges 12-17 cm long, robot drives straight > 400 ms -> the old hRef drifted along the slanted edge -> lost the left/right compensation -> circled one cell).
    // curving CONTINUOUSLY > HEX_CV mm = circle (hexagon edges are straight, the 60-degree corners are short) -> temporarily disable hexagon mode (the circle-exit rule runs again)
    if (fabsf(gzSlow) < CIRC_GZ) dCv = -1e9; else if (dCv < -1e8) { dCv = dist(); cvH0 = heading(); }
    else if (fabsf(heading() - cvH0) >= 200.0f) dCircle = dist();   // C3.15: curved continuously >= 200 deg = went round a circle
    if (gridOn && dCv > -1e8 && fabsf(heading() - cvH0) >= 70.0f) { gridOn = false; gridCand = -1e9; }   // C3.26: rolling round an arc >= 70 deg = circles, not squares (square edges are straight)
    hexG = cfg.clusterMode && cfg.jMode && dist() - hexW < HEX_MM && !(dCv > -1e8 && dist() - dCv > HEX_CV);
    if (hexG) hRef = hRefHex;
    else if (seen && !junc && millis() - tStraight > 400 && !inCluster() && fabsf(gz) < 40.0f) hRef += wrap180(heading() - hRef) * min(1.0f, dt * 5.0f);
    gzSlow += (gz - gzSlow) * min(1.0f, dt * 4.0f);
    // SQUARE cluster (straights + corners), not TOUCHING CIRCLES (robot curving continuously, large gzSlow) -> circles keep the C3 handling
    gClus = cfg.clusterMode && gridOn && fabsf(gzSlow) < 70.0f; gridG = gridOn;   // C3.4: old v3.8 style ONLY inside square clusters (no more false triggers in hexagons)
    // C3.5: inside a square cluster (or just met a perpendicular T at the cluster entry) -> 'even' junctions use pclust instead of pref
    clusterPref = (cfg.pCluster <= 1 && cfg.clusterMode && (gridOn || dist() - sqCandD < 150.0f)) ? cfg.pCluster : cfg.pref;
    if (cfg.jMode) { float dh = wrap180(heading() - hRef);
      // C3.9 CIRCLE EXIT: CURVING continuously (|gzSlow| > CIRC_GZ, outside square clusters) -> the EXIT branch is on the OUTER side of the arc
      //  (right curve -> left branch, left curve -> right branch). Old version compared with the cluster entry heading (hRef): the entry line is perpendicular to the exit line,
      //  or it had turned > 180 deg (wrap180 flips sign) -> wrongly picked the INNER side -> circled forever. The outer branch is the old path -> onOldPath/goingBack block it.
      if (CIRC_GZ > 0 && !gridOn && !hexG && fabsf(gzSlow) > CIRC_GZ) dh = gzSlow > 0 ? 90.0f : -90.0f;   // C3.11: disabled inside hexagon clusters (60-degree corners make gzSlow large -> wrong branch)
      jDh = dh; hRefG = hRef; jPref = dh > 20 ? 1 : dh < -20 ? 0 : clusterPref; } else { jPref = cfg.pref; jDh = 0; }
    if (seen && !junc && fabsf(posC) < 1.5f) {   // C3: record the driven path + detect RUNNING BACKWARD on the old path (>= 60 mm)
      crumbAdd();
      static uint8_t revFix = 0; if (d < 50) revFix = 0;
      // C3.15: right after going round a circle the old path crosses itself -> 'running backward' fired by mistake and turned
      //  the robot away from the finish (log: 2 'D' in a row, ~4.5 s lost). For CIRC_NO_REV mm after a circle it now needs
      //  120 mm (6 crumbs) on the old path instead of 60 mm. (Skipping the check entirely broke real U-turns after a circle.)
      if (nRev >= (dist() - dCircle > CIRC_NO_REV ? 3 : 6) && revFix < 4) {
        revFix++; nRev = 0; logEv('D'); phase = 'D';
        Serial.println("!! RUNNING BACKWARD on the path just driven -> turning 180");
        int sd = lastPos > 0 ? 1 : -1;
        turnTo(heading() + (sd > 0 ? -180.0f : 180.0f), max((float)cfg.spdTurn, 45.0f), false); readLine();
        if (!(seen && maxRun >= 2)) sweepFind(sd, 60, 120, 2, 2.2f, PIVOT_PCT + 4, 0, cfg.spdTurn, 0);
        lineCtl = 0; centeredD = -1e9; nR = nL = 0;
        phase = '-'; lastErr = 0; tPrev = micros(); spd = min(spd, (float)cfg.cornerSpd); cornerSide = 0; lastRD = lastLD = lastBD = -1e9; crLastD = dist();
        continue;
      }
    }
    if (seen) {
      // C2 (jnmode 1): near a JUNCTION / inside a CLUSTER (60 cm from the last junction) -> v3.8 controller: follow the branch EDGE firmly, turn decisively
      // correct branch (touching circles, squares, hexagons). Everything else (straights, bends, S-curves) -> the smooth gemini controller as before.
      float lastJh = max(max(jD[0], jD[1]), max(jD[2], jD[3]));
      bool nearJ = cfg.jnMode && (junc || inCluster() || dist() - lastJh < 600);
      if (nearJ) {
        float e = pos, de = lineCtl == 1 ? (e - lastErr) / dt : 0;
        lineCtl = 1; lastErr = e; lastPos = posC;
        // speed: straight and steady > 250 ms -> up to vmax; entering a bend / junction -> back to base
        if (fabsf(e) > 0.8f || junc) tStraight = millis();
        float target = (millis() - tStraight > 250) ? cfg.vmax : cfg.base;
        if (mapUse) {                                   // FAST: speed by the track shape ahead
          float md = mapPos(), ta = mapTurnAhead(md, cfg.mPre);
          target = ta < 12 ? cfg.mFast : ta < 45 ? (float)cfg.base : cfg.cornerSpd;
          if (mapNear(md, 'L', cfg.mPre) || mapNear(md, 'O', cfg.mPre + 150)) target = min(target, cfg.cornerSpd);   // approaching a known corner / obstacle
          if (fabsf(e) > 1.5f) target = min(target, (float)cfg.base);
        }
        if (junc) target = min(target, cfg.base * 0.8f);
        if (gridOn) target = min(target, (float)min((int)cfg.cornerSpd, (int)cfg.vCluster));   // C3.5 inside square clusters: slow (vclust), drive each edge exactly
        if (vlOn && vlOk && vlMM < cfg.obs + 150) target = min(target, max(oldPct(35), vSafeMM(vlMM) * 100.0f / max(1.0f, cfg.vfull)));   // C3.24: slow to a speed that can still stop / curve out
        if (millis() - tCorner < 300) target = min(target, cfg.cornerSpd);    // approaching / at a 90-degree corner
        // v3.2 CURVES: lateral acceleration = v x turn rate <= alat -> the sharper the bend (large gz) the lower the speed, smooth cornering
        if (cfg.alat > 0 && cfg.vfull > 100) { float w = fabsf(gz) * 0.0174533f; if (w > 0.5f) target = min(target, max((float)cfg.cornerSpd, cfg.alat / w / cfg.vfull * 100.0f)); }
        spd += (target - spd) * min(1.0f, dt * (target > spd ? 3.0f : 25.0f));   // rise slowly (~0.3 s), fall fast
        curSpd = spd;
        // v3.6: large error -> stronger kp (kpb) + stronger braking (brake); near the edge (|e| >= piv) and not a junction -> PIVOT
        //       (outer wheel forward, inner wheel backward) -> S-bends / zigzags do not run wide and lose the line.
        //       Junctions / 90-degree corners (wide black trace) are still handled by the 90-DEGREE CORNER logic as before.
        float kpE = fabsf(e) >= 1.8f ? cfg.kp * cfg.kpBoost : cfg.kp;
        float u = kpE * e + cfg.kd * de;
        bool newCtl = cfg.brakeK > 0.5f || cfg.pivE > 0;
        float base = newCtl ? spd * (1.0f - cfg.brakeK * min(1.0f, fabsf(e) / 2.5f)) : spd * (1.0f - 0.45f * min(1.0f, fabsf(e) / 3.0f));
        if (cfg.pivE > 0 && fabsf(e) >= cfg.pivE && !junc) {
          float tp = constrain(spd * 1.15f + 12.0f, 44.0f, 68.0f);
          if (e > 0) drive(tp, -tp * 0.9f); else drive(-tp * 0.9f, tp);
        } else driveV(base + u, base - u);
      } else {
        if (lineCtl != 2) { smoothPos = pos; lastErr = pos; filtDe = 0; }
        lineCtl = 2;
        smoothPos = 0.78f * pos + 0.22f * smoothPos;

        float e = smoothPos;
        float rawDe = (e - lastErr) / dt; lastErr = e; lastPos = posC;
        filtDe = 0.50f * filtDe + 0.50f * constrain(rawDe, -160.0f, 160.0f);
        float de = filtDe;

        // 1. SMART SPEED MANAGEMENT FOR HIGH SPEED (76/100):
        if (fabsf(e) > 0.42f || fabsf(de) > 7.5f || junc || fabsf(gz) > 35.0f) tStraight = millis();
        bool inWave = (millis() - tCorner < 420) || inCluster();
        float target = (millis() - tStraight > 300 && !inWave) ? cfg.vmax : (inWave ? cfg.cornerSpd : cfg.base);

        if (mapUse) {
          float md = mapPos(), ta = mapTurnAhead(md, cfg.mPre);
          target = ta < 12 ? cfg.mFast : ta < 45 ? (float)cfg.base : cfg.cornerSpd;
          if (mapNear(md, 'L', cfg.mPre) || mapNear(md, 'O', cfg.mPre + 150)) target = min(target, cfg.cornerSpd);
          if (fabsf(e) > 1.2f) target = min(target, (float)cfg.base);
        }
        if (junc || millis() - tCorner < 220) target = min(target, cfg.cornerSpd);
        if (gridOn) target = min(target, (float)min((int)cfg.cornerSpd, (int)cfg.vCluster));   // C3.5 inside square clusters: slow (vclust), drive each edge exactly
        if (vlOn && vlOk && vlMM < cfg.obs + 150) target = min(target, max(oldPct(35), vSafeMM(vlMM) * 100.0f / max(1.0f, cfg.vfull)));   // C3.24: slow to a speed that can still stop / curve out
        if (cfg.alat > 0 && cfg.vfull > 100) {
          float w = fabsf(gz) * 0.0174533f;
          if (w > 0.5f) target = min(target, max((float)cfg.cornerSpd, cfg.alat / w / cfg.vfull * 100.0f));
        }

        // Very fast early braking (52.0f) when diving from vmax 100 into a bend, and fast acceleration (6.5f) when leaving the bend
        spd += (target - spd) * min(1.0f, dt * (target > spd ? 6.5f : 52.0f));
        curSpd = spd;

        // 2. HIGH-SPEED DYNAMIC ARC:
        float absE = fabsf(e);
        float leadDe = (e * de > 0) ? (0.028f * fabsf(de)) : (-0.018f * fabsf(de));
        float lookAheadE = constrain(absE + leadDe, 0.0f, 3.5f);

        // Robot center speed: small error keeps high speed; near the edge (lookAheadE > 2.2) drop vCenter to 36% to tighten the radius R
        // helps the robot hug 90-degree corners tightly at high speed without swinging out!
        float fwdFactor = 1.0f - (cfg.brakeK * 0.68f) * min(1.0f, (lookAheadE * lookAheadE) / 8.0f);
        float vCenter = max(spd * 0.36f, spd * fwdFactor);

        float kpDynamic = cfg.kp * (1.0f + (cfg.kpBoost - 1.0f) * min(2.2f, max(0.0f, lookAheadE - 0.5f)));
        float gyroDamp = 0.035f * (cfg.gsgn * gz);
        float u = kpDynamic * e + cfg.kd * de - gyroDamp;

        // Pull to cut the corner early when the sensor bar touches a 90-degree corner (only when it is NOT a straight-through T inside a cluster)
        if (!junc && millis() - tCorner < 180 && cornerSide != 0 && absE > 1.0f) {
          float arcPull = cornerSide * (spd * 0.52f);
          if (u * arcPull > 0 && fabsf(u) < fabsf(arcPull)) u = arcPull;
        }

        float vLeft  = vCenter + u;
        float vRight = vCenter - u;

        // At high speed let the inner wheel reverse flexibly with lookAheadE (from -15% to -37% spd)
        // so the arc radius R shrinks automatically when the robot dives fast into a 90-degree corner!
        float maxOuter = constrain(spd * 1.32f + 12.0f, 48.0f, 88.0f);   // NOTE: 88 % also caps the STRAIGHT speed (vmax above 88 changes nothing)
        float innerBack = (cfg.pivE > 0 && lookAheadE >= cfg.pivE)
                          ? (0.15f + 0.22f * min(1.0f, (lookAheadE - cfg.pivE) / 1.5f))
                          : 0.06f;
        float minInner = -spd * innerBack;

        if (vLeft > maxOuter)  { vRight -= (vLeft - maxOuter) * 0.55f; vLeft = maxOuter; }
        if (vRight > maxOuter) { vLeft -= (vRight - maxOuter) * 0.55f; vRight = maxOuter; }
        vLeft  = max(vLeft, minInner);
        vRight = max(vRight, minInner);

        driveV(vLeft, vRight);
      }
    } else {
      // LINE LOSS WHEN ENTERING CORNERS AT HIGH SPEED:
      lineCtl = 0; centeredD = -1e9; nR = nL = 0;
      logEv('L');
      bool corner = cornerSide != 0 && millis() - tCorner < 600 && dist() - dCornerBar < 300;
      float recW = gClus ? 70.0f : 85.0f;   // C3.1: inside a cluster use the 70 mm window as in v3.8
      bool rRec = dist() - lastRD < recW, lRec = dist() - lastLD < recW;
      int s; char why2 = 'f';
      if (rRec != lRec) {
        why2 = 'b';
        s = rRec ? 1 : -1;
        if (!corner) { corner = true; dCornerBar = rRec ? lastRD : lastLD; }
      } else if (rRec && lRec) {
        if (dist() - lastBD < 70) { s = jPref ? 1 : -1; why2 = 'n'; }
        else { s = (cornerSide != 0 && !gClus) ? cornerSide : (lastRD > lastLD ? 1 : -1); why2 = 'b'; }
        if (!corner) { corner = true; dCornerBar = max(lastRD, lastLD); }
      } else s = corner ? cornerSide : (lastPos > 0 ? 1 : -1);
      bool mapGap = false; float hLoss = heading(), dLoss = dist() - d0, mLoss = mapPos();
      if (mapUse) {
        int j = mapFind(mLoss, "Lg", 150, hLoss);
        if (j >= 0) {
          if (mnode[j].t == 'g') mapGap = true;
          else if (mnode[j].s != 0) { s = mnode[j].s; why2 = 'm'; if (!corner) { corner = true; dCornerBar = lastSeenD; } }
          mapSync(j);
        }
      }

      // Dashed line in the middle -> hold heading and glide straight through
      if (mapGap || (why2 != 'm' && !corner && !rRec && !lRec && fabsf(lastPos) < 1.5f)) {
        logEv('i');   // FIX-001: tell straight-through dashed-line search apart from arc line search
        phase = 'g'; float g0 = dist(), hg = heading(); bool back = false; uint32_t tg = millis();
        while (!aborted && dist() - g0 < GAP_MM && millis() - tg < 400) {
          update(); readLine();
          if (seen && peakV >= 0.6f && maxRun >= 1) { back = true; break; }   // C3.33: a 1-channel line is real at 12 mm spacing
          float b = min(max(spd, 30.0f), 55.0f), corr = constrain(2.0f * (hg - heading()) - 0.05f * gz, -15.0f, 15.0f);
          driveV(b - corr, b + corr);
        }
        phase = '-';
        if (back) { logEv('g'); mapNode('g', 0, dLoss, hLoss); lastErr = 0; tPrev = micros(); continue; }
      }

      if (corner) cornerSide = s;
      logEv(s > 0 ? '>' : '<'); logEv(why2);

      // HIGH-SPEED ROLLING ARC:
      // Only enable sweepAvoidH when REALLY inside a square / hexagon cluster (inCluster() == true).
      // Not enabled at 2 L 90-degree corners 60 cm apart (U-shaped lane change) so the robot can freely turn 90+90 = 180 deg into the new lane!
      bool ok = false;
      // C3: REMOVED C2's 'reach the apex then turn' (xv) because it STALLED the robot on square pulses. Every corner / line loss uses the gemini ROLLING ARC;
      //     anti U-turn using the DRIVEN PATH (goingBack) while rolling the arc + sweeping for the line.
      // C3: outside clusters DO NOT go to the corner apex (no more stalling on square pulses). C3.1: INSIDE SQUARE CLUSTERS (cluster 1) -> old v3.8 style:
      //     reach the corner apex / junction then turn to the chosen side (adjacent squares: robot exits at the center of the new branch, does not cut across into the next square)
      const bool vertexMode = gClus && (corner || fabsf(lastPos) > 2.0f);
      if (vertexMode) {
        phase = 'K';
        float mv = (corner ? dCornerBar : lastSeenD) + cfg.sensAx - 10 - dist();   // remaining distance until the wheel axle reaches the corner point
        if (mv > 15) moveMM(mv, heading(), min(spd, cfg.cornerSpd));
        else { hardStop(); if (mv < -15) moveMM(mv, heading(), 30); }
        phase = 'S';
        sweepAvoidH = inCluster() ? hRef : 1e9; backH = 1e9;
        ok = sweepFind(s, SWEEP_DEG, SWEEP_DEG, 2, 1.8f, PIVOT_PCT + 4, corner ? 50 : 0, cfg.spdTurn, corner ? 40 : 0);
        if (!ok && backH < 1e8) { turnTo(backH, PIVOT_PCT + 4, true); readLine(); ok = turnHitLine || (seen && maxRun >= 2); }
      }
      phase = 'S';
      if (!vertexMode) { sweepAvoidH = inCluster() ? hRef : 1e9; backH = 1e9; }
      float h0 = heading();
      uint32_t tArc = millis();
      float vOuter = constrain(max(spd, cfg.cornerSpd) * 1.25f, 54.0f, 74.0f);
      float vInnerRatio = (spd > 62.0f) ? -0.26f : -0.18f;

      while (!vertexMode && !aborted && millis() - tArc < 850) {
        update(); readLine();
        float turned = (h0 - heading()) * s;
        float maxP = (turned < 18.0f) ? 1.2f : 2.4f;
        if (seen && maxRun >= 2 && fabsf(posC) < maxP) {
          if ((sweepAvoidH < 1e8 && fabsf(wrap180(heading() - sweepAvoidH)) > 150.0f) || goingBack()) {
            if (backH > 1e8) { backH = heading(); nBack++; logEv('u'); }
          } else {
            ok = true;
            break;
          }
        }
        if (turned > 100.0f) break;
        float curInner = (turned > 50.0f) ? (-vOuter * 0.34f) : (vOuter * vInnerRatio);
        if (s > 0) driveV(vOuter, curInner);
        else       driveV(curInner, vOuter);
      }

      if (!ok && !vertexMode) {
        ok = sweepFind(s, SWEEP_DEG, SWEEP_DEG, 2, 2.2f, PIVOT_PCT + 8, 20, cfg.spdTurn, 0);
        // C3: only the OLD line (reversed) seen -> keep turning another 120 deg the other way to find the onward branch (narrow square pulse / short segment)
        if (!ok && backH < 1e8) { logEv('w'); ok = sweepFind(-s, 120, 0, 2, 2.2f, PIVOT_PCT + 8, 0, cfg.spdTurn, 0); }
        if (!ok && backH < 1e8) { turnTo(backH, PIVOT_PCT + 4, true); readLine(); ok = turnHitLine || (seen && maxRun >= 2); }
      }

      // WRONG-WAY GUARD:
      // sweepFind may re-catch the old line after turning close to 180 deg. Then
      // the sensor still saw black so the old logic thought it had returned to the line successfully.
      // Compare the heading at line loss (hLoss) with the heading when the line is re-caught.
      // Only checked in the bend/line-loss context, not applied to dashed lines
      // in the middle of the straight to avoid a wrong correction.
      if (ok && backH > 1e8) {   // C3: only correct when REALLY on the old path & reversed (no raw heading compare -> no more false triggers on sharp S-bends)
        float dhBack = wrap180(heading() - hLoss);
        if (goingBack(150.0f)) {
          if (wrongWayFixes < WRONG_WAY_MAX_FIX) {
            wrongWayFixes++;
            logEv('D');
            phase = 'D';
            Serial.printf("!! GRABBED LINE IN REVERSE heading %+0.1f deg -> turning 180 (%d/%d)\n",
                          dhBack, wrongWayFixes, WRONG_WAY_MAX_FIX);

            // Turn 180 in the direction opposite to the initial line search.
            // After turning, the robot faces the same direction as before the line loss.
            float hBad = heading();
            turnTo(hBad + (s > 0 ? 180.0f : -180.0f),
                   max((float)cfg.spdTurn, WRONG_WAY_FIX_PCT), false);
            readLine();

            // Try to re-catch the line right at the corrected position. If the sensor is
            // if the error is at the edge, sweep a little in the initial search direction, not 120 deg.
            bool fixedLine = seen && maxRun >= 2;
            if (!fixedLine) fixedLine = sweepFind(s, 45, 90, 2, 2.2f,
                                                   PIVOT_PCT + 4, 0,
                                                   max((float)cfg.spdTurn, 40.0f), 0);
            if (!fixedLine) {
              phase = '-';
              why = "LINE LOST AFTER FIX";
              break;
            }
            // Do not let the map record a 180-degree turn by mistake. From this point treat it as
            // the robot is back on the heading it had before the line loss and continues following the line.
            hLoss = heading();
            phase = '-';
          } else {
            Serial.println("!! WRONG LINE GRABBED REPEATEDLY -> STOP TO AVOID RUNNING BACKWARD");
            why = "REPEATED REVERSE";
            break;
          }
        }
      }
      sweepAvoidH = 1e9;
      phase = '-';
      if (!ok) { why = "LINE LOST"; break; }

      { float dh = heading() - hLoss; int real = dh < -25 ? 1 : dh > 25 ? -1 : 0;
        mapNode('L', real, dLoss, hLoss);
        if (why2 == 'm' && real != 0 && real != s && ++mapBad >= 2) { mapUse = false; logEv('x'); Serial.println("!! MAP MISMATCH -> switching to NORMAL run"); } }

      lastRecD = dist(); jRecD = dist(); jCom = 0; jPend = 0; lastErr = pos; tPrev = micros();
      // FIX-001: re-catching the line does not mean it is stable yet; do not rush into the next apex
      // at 88% of the speed before the line loss. Re-accelerates with the existing ramp.
      spd = min(spd, (float)cfg.cornerSpd); curSpd = spd; logEv('r');
      hint = 0; tStraight = millis(); cornerSide = 0; lastRD = lastLD = lastBD = -1e9;
    }
    if (millis() - tP >= 200) { tP = millis(); Serial.printf("d %5.0f pos %+5.2f black %d %s v %.0f vl %u\n", d, pos, nBlack, junc ? "JUNC" : "", spd, vlMM); }
    // real-time screen: drawn 4 times/s, each loop sends only one small packet (does not slow the line loop)
    static uint32_t tO = 0;
    if (cfg.runOled && millis() - tO >= 300) { tO = millis(); uiRun((millis() - tRun0) / 1000.0f, d, spd, junc ? "JUNCTION" : (vlOn && vlOk && vlMM < SLOW_MM) ? "OBJECT" : "FOLLOW LINE"); }
    uiRunStep();
  }
  brake(); delay(200); coast(); tracing = false; runActive = false;
  if (spinStop) { why = "SPINNING - STOPPED"; logEv('V'); }
  float t = (millis() - tRun0) / 1000.0f, D = dist() - d0;
  Serial.printf("\n=== %s | %.2f s | %.0f mm | %.2f m/s AVG | %d obstacles | %lu loops/s ===\n",
                why, t, D, D / 1000.0f / max(0.1f, t), nObs, (unsigned long)(loops / max(0.1f, t)));
  if (stuckEv) { Serial.print("!! STUCK CHANNELS (ignored while running):"); for (int i = 0; i < 8; i++) if (stuckEv >> i & 1) Serial.printf(" D%d", i + 1); Serial.println("  -> clean / resolder / adjust the height of this channel, or disable it with the mask command"); }
  Serial.println("EVENT LOG (J = junction, L = line lost/corner turn, > / < = chose turn RIGHT / LEFT (reason right after: b = branch seen on 1 side, n = T-junction by preference, f = unclear), O = obstacle met, o = line re-caught, F = finish):");
  Serial.println("FIX-001: a = 20 mm center line, release old heading lock; h = old heading lock blocks the opposite edge; i = start driving straight over dashed line; r = line re-caught, slow down.");
  for (int i = 0; i < evCount(); i++) { const Ev &e = evAt(i); if (e.c != 'J') Serial.printf("  %c %6.0f mm  %5.2f s\n", e.c, e.d, e.t); }
  bool fin = strcmp(why, "TO FINISH") == 0;
  if (recOn) {
    recOn = false;
    if (fin) { mapOk = true; mapT = t; mapLen = D; mapSave(); Serial.printf("MAP SAVED: %d points, %.1f m -> select FAST mode for real runs\n", nNode, D / 1000); }
    else { mapOk = false; nProf = nNode = 0; mapLoad(); Serial.println("DEMO DID NOT REACH FINISH -> NOT saved (old map kept if any)"); }
  }
  res.has = true; strncpy(res.why, why, sizeof(res.why) - 1); res.why[sizeof(res.why) - 1] = 0;
  res.t = t; res.d = D; res.v = D / 1000.0f / max(0.1f, t); res.obs = nObs; res.lost = 0; res.junc = 0;
  res.lost = cntL; res.junc = cntJ;
  uiAfterRun();
  if (fin && FIN_SONG) playBirthday(); else beep(fin ? 3 : 1, fin ? 70 : 400);
}
