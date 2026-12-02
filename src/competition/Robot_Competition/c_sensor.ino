// ---------- line sensor ----------
uint16_t raw[8]; float val[8];
int nBlack = 0, nBlob = 0, b0s = 0, b0e = 0, bLs = 0, bLe = 0;   // first branch (leftmost) and last branch (rightmost)
uint32_t adc2Zero = 0;   // number of ADC2 reads (D1..D4) returning 0 - a sign that WiFi is holding ADC2
int maxRun = 0;   // longest run of consecutive black (channels)
bool sStuck[8] = {false}; uint8_t stuckEv = 0;   // stuck channels (auto-ignored), channels that were ever stuck during the run
bool runActive = false;   // stuck channels are auto-disabled only during a CONTEST RUN (sensor page / raw / calibration always show REAL values)
bool inAvoid = false;  // while avoiding an obstacle: do NOT use the stuck-channel filter (a line under one edge channel is normal)
float lineC = 0;      // line center (before a junction) - to know which side a wide trace flares to
float wrap180(float a) { while (a > 180) a -= 360; while (a < -180) a += 360; return a; }
float jDh = 0, hRefG = 0; bool gridG = false; bool hexG = false;   // hexG: C3.11 inside a HEXAGON (honeycomb) cluster
//   // gridG: in grid mode (square cluster)   // C3: heading offset from hRef (deg), used at junctions
// C3 DECISIVE TURN AT JUNCTIONS (touching circles): chose the HEADING-KEEPING branch but the branch only flashed past the sensor bar (robot rolling along
// old circle) -> HOLD the turn command toward that side until the heading is close to hRef (<= 20 deg) or 450 ms pass. Only while following the line.
bool gClus = false;   // C3.1: inside a CLUSTER (>= 2 junctions within 45 cm) and 'cluster 1' -> v3.8-style junction / corner handling
int8_t jCom = 0, jPend = 0; uint32_t tJCom = 0; float jPendD = 0; float gzSlow = 0;   // gzSlow: turn rate filtered over ~0.25 s (curving around a circle CONTINUOUSLY)
 bool onOldPath(float lat, float r = 35.0f, float back = 600.0f); float jRecD = -1e9;   // jRecD: position where the line was just re-caught after a loss (search turn)
bool jCommitOK();
uint8_t jPref = 0;   // side followed at the current junction (0 left, 1 right): = cfg.pref, or chosen automatically when jMode = 1
uint8_t lineMask = 0; float pos = 0, posC = 0, peakV = 0; bool seen = false, junc = false;
void readLine() {
  float sw = 0, s = 0, peak = 0; nBlack = 0; nBlob = 0; lineMask = 0;
  for (int i = 0; i < 8; i++) {
    { uint8_t pn = LPIN[cfg.flip ? 7 - i : i]; uint16_t a1 = analogRead(pn), a2 = analogRead(pn), a3 = analogRead(pn), a4 = analogRead(pn);
      raw[i] = (a1 + a2 + a3 + a4) / 4;   // v2.9.5: read 4 times and average -> motor noise (PWM 20 kHz) drops ~2x
      if (a1 == 0 && pn >= 11 && pn <= 14) adc2Zero++; }
    float span = max(1, (int)cfg.lmax[i] - (int)cfg.lmin[i]);
    float v = constrain(((int)raw[i] - (int)cfg.lmin[i]) / span, 0.0f, 1.0f);
    if (!cfg.blackHigh) v = 1 - v;
    val[i] = v;
  }
  // v3.2 LAG COMPENSATION (slow sensor, e.g. photoresistor): a channel responds like a 'first-order lag' with time constant 'sdly' ms:
  //   read = real + lag  ->  real ~= read + sdly x (rate of change of read). After compensation a channel reports black/white AS SOON AS the line arrives.
  {
    static float vPrev[8]; static uint32_t tPrevR = 0; static bool okPrev = false;
    uint32_t nw = micros(); float dtr = (nw - tPrevR) * 1e-6f; tPrevR = nw;
    bool use = cfg.sdly > 0 && okPrev && dtr > 0.0003f && dtr < 0.03f;
    for (int i = 0; i < 8; i++) {
      float v0 = val[i];
      if (use) val[i] = constrain(v0 + cfg.sdly * 0.001f * (v0 - vPrev[i]) / dtr, 0.0f, 1.0f);
      vPrev[i] = v0;
    }
    okPrev = true;
  }
  // 0. STUCK CHANNEL: a channel reports black ALONE (both sides white) > 40% of the time (e.g. D8 at the wrong height / misreading the brick)
  //    -> automatically IGNORE that channel (treated as white) until it reads normally again. Or disable it manually on the web page.
  {
    static uint16_t isoCnt[8] = {0}, winN = 0;
    if (runActive && !inAvoid && !cfg.noAuto) {
      // "stuck" channel: reports black ALONE while the REAL line (>= 2 adjacent black channels) is elsewhere, >= 2 channels away.
      // (a channel with the real line under it is NOT counted -> never wrongly disables a channel that sees the line)
      for (int i = 0; i < 8; i++) {
        bool l = i > 0 && val[i - 1] > 0.4f, r = i < 7 && val[i + 1] > 0.4f;
        if (!(val[i] > 0.5f && !l && !r)) continue;
        bool other = false;
        for (int j = 0; j < 7; j++) if (abs(j - i) >= 2 && abs(j + 1 - i) >= 2 && val[j] > 0.5f && val[j + 1] > 0.5f) other = true;
        if (other) isoCnt[i]++;
      }
      // only count while REALLY seeing the line (>= 2 adjacent channels): when the line is lost / searching, KEEP the previous verdict
      bool realLine = false;
      for (int j = 0; j < 7; j++) if (val[j] > 0.5f && val[j + 1] > 0.5f) realLine = true;
      if (realLine && ++winN >= 200) {
        for (int i = 0; i < 8; i++) {
          bool was = sStuck[i];
          if (isoCnt[i] > 50) sStuck[i] = true; else if (isoCnt[i] < 5) sStuck[i] = false;   // > 25% of reads are lost
          if (sStuck[i] && !was) stuckEv |= 1 << i;
          isoCnt[i] = 0;
        }
        winN = 0;
      }
    }
    for (int i = 0; i < 8; i++) if ((sStuck[i] && runActive && !inAvoid && !cfg.noAuto) || ((cfg.maskBits >> i) & 1)) val[i] = 0;
  }
  // 1. black channel (1 "missing" channel between 2 black channels still counts as black)
  bool bk[8];
  for (int i = 0; i < 8; i++) {
    bk[i] = val[i] > 0.5f || (i > 0 && i < 7 && val[i] > 0.2f && val[i - 1] > 0.5f && val[i + 1] > 0.5f);
    if (val[i] > 0.5f) lineMask |= 1 << i;
    peak = max(peak, val[i]);
  }
  // 2. split into consecutive "black traces". A 2 cm line always covers >= 2 adjacent channels.
  //    A trace on ONE isolated channel (e.g. outer channel D1/D8 misreading the brick edge, a shadow) when a real line exists -> IGNORE (noise)
  int rs[8], re[8], nr = 0;
  for (int i = 0; i < 8; i++) if (bk[i]) { if (i == 0 || !bk[i - 1]) rs[nr] = i; if (i == 7 || !bk[i + 1]) re[nr++] = i; }
  int big = 0; for (int k = 0; k < nr; k++) if (re[k] - rs[k] >= 1) big++;
  bool drop[8] = {false};
  maxRun = 0;
  for (int k = 0; k < nr; k++) {
    int w = re[k] - rs[k] + 1;
    if (w == 1 && big > 0) { drop[rs[k]] = true; continue; }
    maxRun = max(maxRun, w); nBlack += w; nBlob++;
    if (nBlob == 1) { b0s = rs[k]; b0e = re[k]; }
    bLs = rs[k]; bLe = re[k];
  }
  for (int i = 0; i < 8; i++) {
    if (drop[i]) continue;
    float v = val[i];
    if (v > FLOOR_CUT) { float w = (v - FLOOR_CUT) / (1 - FLOOR_CUT); sw += w; s += w * (i - 3.5f); }   // remove background
  }
  // on/off with hysteresis so it does not flicker LINE <-> LINE LOST
  peakV = peak;
  if (sw <= 0) seen = false; else if (peak >= 0.60f) seen = true; else if (peak < 0.45f) seen = false;
  if (seen && sw > 0) posC = s / sw;
  junc = nBlob >= 2 || nBlack >= 5;   // a 2 cm line covers only 2-4 channels; >= 5 channels or 2 branches means a junction
  if (!seen) return;
  if (!junc) {
    pos = posC;
    if (jPend != 0) {
      if (!jCommitOK() || dist() - jPendD > 120.0f) jPend = 0;
      else if (fabsf(posC - lineC) < 1.2f && dist() - jPendD > 15.0f) { jCom = jPend; tJCom = millis(); jPend = 0; }   // straight line still present -> real T-junction
    }
    if (jCom != 0 && jCommitOK()) {
      if (millis() - tJCom > 450 || fabsf(wrap180(heading() - hRefG)) <= 20.0f) jCom = 0;
      else {   // prefer the black trace on the chosen side; none -> steer hard toward that side to catch the new branch
        float c0 = 0.5f * (b0s + b0e) - 3.5f, cL = 0.5f * (bLs + bLe) - 3.5f;
        float c = jCom > 0 ? cL : c0;
        pos = (jCom > 0 ? c > lineC + 0.6f : c < lineC - 0.6f) ? c : jCom * 2.6f;
        return;   // keep the old lineC (old branch) for comparison
      }
    }
    lineC = posC; return;
  }
  // v2.9.3: 1 WIDE BLACK TRACE flaring to only ONE side of the previous line center = CORNER (only 1 branch) -> follow that edge,
  // NOT by the preferred side. (old: always followed the LEFT edge -> left corners smooth, right corners pulled straight then turned wrong)
  int side = jPref;
  // Follow the edge only for a SINGLE-BRANCH L CORNER (one side touches the edge, the other still has >= 2 white channels).
  // If it is a T / 4-WAY JUNCTION inside the 3-square cluster (black covering both sides b0s <= 1 && b0e >= 6 or 2 branches) -> FOLLOW jPref (jMode 1)!
  float edgePos;
  if (gClus) {
    // C3.1 SQUARE CLUSTER OLD STYLE (v3.8): one trace clearly flaring to one side (>= 2.5 channels) = corner -> follow that side; otherwise (T / 4-way)
    // -> by jPref (KEEP HEADING: drifted left then turn right to compensate, drifted right then turn left). FOLLOW the 2 outermost channels of the branch.
    if (nBlob == 1) {
      float extL = lineC - (b0s - 3.5f), extR = (b0e - 3.5f) - lineC;
      if (extR > extL + 2.5f) side = 1; else if (extL > extR + 2.5f) side = 0;
    }
    if (side == 0) { int a = b0s, b = min(b0s + 1, b0e); pos = (a + b) * 0.5f - 3.5f; }
    else           { int b = bLe, a = max(bLe - 1, bLs);  pos = (a + b) * 0.5f - 3.5f; }
    edgePos = (side == 0) ? ((float)b0s - 3.5f) : ((float)bLe - 3.5f);
  } else {
  if (nBlob == 1 && !(b0s <= 1 && b0e >= 6)) {
    float extL = lineC - (b0s - 3.5f), extR = (b0e - 3.5f) - lineC;
    if (extR > extL + 2.0f) side = 1; else if (extL > extR + 2.0f) side = 0;
  }
  edgePos = (side == 0) ? ((float)b0s - 3.5f) : ((float)bLe - 3.5f);
  pos = 0.78f * edgePos + 0.22f * posC;
  }
  // C3 TOUCHING CIRCLES: the robot is FAR OFF heading (>= 35 deg vs the cluster entry heading) and the junction has a branch on the HEADING-KEEPING SIDE
  // -> FOLLOW the edge of that branch firmly -> turn decisively onto the right branch, no further looping on the old circle.
  // only when the robot is ROLLING BACKWARD on that side (e.g. circling the old loop): L corners / square pulses (driving straight into the corner) are unaffected
  if (jCommitOK() && fabsf(jDh) >= 35.0f && side == jPref && (side ? gzSlow > (hexG ? 90.0f : CIRC_COMMIT) : gzSlow < -(hexG ? 90.0f : CIRC_COMMIT)) && dist() - jRecD > 200.0f) {
    float ext = side ? (bLe - 3.5f) - lineC : lineC - (b0s - 3.5f);
    if (ext >= 1.0f && !onOldPath(edgePos)) { pos = edgePos * 1.15f; jCom = side ? 1 : -1; tJCom = millis(); }
  }
  // C3.1 SQUARE CLUSTER (cluster 1): robot driving PERPENDICULAR to the main heading (>= 60 deg), junction with a branch on the HEADING-KEEPING SIDE -> REMEMBER it.
  //   After the junction the STRAIGHT line still continues (= real T-junction, not an L corner) -> turn decisively onto that branch (see the 'jPend' branch above).
  //   (the exit branch at the side only passes the sensor bar for ~0.1 s -> v3.8 cannot turn in time -> robot circles the cluster)
}
