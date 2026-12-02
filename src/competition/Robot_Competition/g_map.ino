// =====================================================================
//   v3.0 TRACK MAP: DEMO (record) -> FAST (run by the map)
// =====================================================================
// DEMO: normal (safe) run, every 25 mm record the heading change -> track "shape"; every line loss records
//       position + ACTUAL side turned (after the search turn finishes). Reaching the finish -> saved to flash (kept after power-off).
// FAST: still follows the line / avoids obstacles normally, but:
//   - segments the map says are STRAIGHT (no heading change in the next 200-250 mm) -> run at 'vfast' %
//   - approaching a curve / corner / obstacle (look ahead 'mpre' mm) -> slow down EARLY (no overshoot)
//   - line lost at a known place -> turn IMMEDIATELY to the side taken in the demo (no wrong-side turn), dashed line -> keep straight
//   - at every corner / obstacle RE-ALIGN the position to the map (encoder error does not accumulate)
const int MAP_STEP = 25, NPROF = 1800, NNODE = 220;       // 25 mm/sample -> max 45 m
struct MNode { uint16_t d2; int16_t h; char t; int8_t s; };   // d2 = position / 2 (mm), h = robot heading at that point (deg), t: L line lost, g dashed line, O obstacle, o avoid done, F finish; s: +1 right -1 left
int8_t prof[NPROF]; int nProf = 0; MNode mnode[NNODE]; int nNode = 0;
bool mapOk = false; float mapT = 0, mapLen = 0;
uint8_t runMode = 0;                                      // 0 NORMAL | 1 DEMO (record map) | 2 FAST (follow map)
const char* MODEN[3] = {"NORMAL", "DEMO", "FAST"};
float mapOff = 0, lastProfH = 0; int kNode = 0, mapBad = 0; bool recOn = false, mapUse = false;
Preferences pmap;
void mapSave() {
  pmap.begin("bando", false);   // NVS name kept from the first firmware so data already stored on the robot survives updates
  pmap.putBytes("p", prof, nProf); pmap.putBytes("n", mnode, nNode * sizeof(MNode));
  float h[4] = {(float)nProf, (float)nNode, mapT, mapLen}; pmap.putBytes("h", h, sizeof h);
  pmap.end();
}
void mapLoad() {
  pmap.begin("bando", true);   // NVS name kept from the first firmware so data already stored on the robot survives updates
  float h[4] = {0, 0, 0, 0};
  if (pmap.getBytes("h", h, sizeof h) == sizeof h && h[0] > 0 && h[0] <= NPROF && h[1] >= 0 && h[1] <= NNODE) {
    nProf = (int)h[0]; nNode = (int)h[1]; mapT = h[2]; mapLen = h[3];
    mapOk = pmap.getBytes("p", prof, nProf) == (size_t)nProf && pmap.getBytes("n", mnode, nNode * sizeof(MNode)) == nNode * sizeof(MNode);
  }
  pmap.end();
  if (!mapOk) { nProf = nNode = 0; }
}
void mapClear() { nProf = nNode = 0; mapOk = false; mapSave(); }
float mapPos() { return dist() - d0 - mapOff; }
void mapNode(char t, int8_t sd, float at = -1, float hAt = 1e9) {   // at: position (mm from the start), hAt: heading - default = now
  if (!recOn || nNode >= NNODE) return;
  float md = max(0.0f, at >= 0 ? at : dist() - d0); if (hAt > 1e8) hAt = heading();
  mnode[nNode].d2 = (uint16_t)min(65535.0f, md / 2); mnode[nNode].h = (int16_t)constrain(lroundf(hAt), -32000L, 32000L); mnode[nNode].t = t; mnode[nNode].s = sd; nNode++;
}
void mapRecTick() {                                       // called every loop during DEMO: record the heading change every 25 mm
  if (!recOn) return;
  float md = dist() - d0;
  while (nProf < NPROF && md >= (nProf + 1) * MAP_STEP) {
    float dh = heading() - lastProfH; lastProfH = heading();
    prof[nProf++] = (int8_t)constrain(lroundf(dh), -127L, 127L);
  }
}
// total |heading change| (deg) within 'look' mm ahead of map position md
float mapTurnAhead(float md, float look) {
  int a = max(0, (int)(md / MAP_STEP)), b = min(nProf, (int)((md + look) / MAP_STEP) + 1); float sum = 0;
  for (int i = a; i < b; i++) sum += abs(prof[i]);
  return sum;
}
// map point (type t1/t2) closest to position md within +-win mm, from kNode onward (skips points already passed)
int mapFind(float md, const char* types, float win, float h = 1e9) {   // h: current heading -> the point must have the SAME HEADING (+-50 deg)
  while (kNode < nNode && mnode[kNode].d2 * 2.0f < md - win) kNode++;
  int best = -1; float bd = win;                          // pick the CLOSEST point (not the first one) -> no confusion with the neighboring corner
  for (int j = kNode; j < nNode && j < kNode + 8; j++) {
    float nd = mnode[j].d2 * 2.0f;
    if (nd > md + win) break;
    if (h < 1e8 && fabsf(h - mnode[j].h) > 50) continue;
    if (strchr(types, mnode[j].t) && fabsf(nd - md) <= bd) { bd = fabsf(nd - md); best = j; }
  }
  return best;
}
void mapSync(int j) { if (j < 0) return; mapOff += mapPos() - mnode[j].d2 * 2.0f; kNode = j + 1; }
bool mapNear(float md, char t, float ahead) {             // is there a point of type t in [md, md+ahead]?
  for (int j = kNode; j < nNode; j++) { float nd = mnode[j].d2 * 2.0f; if (nd > md + ahead) break; if (mnode[j].t == t && nd >= md - 20) return true; }
  return false;
}
void mapPrint() {
  Serial.printf("MAP: %s | %d heading samples (%.1f m) | %d points | demo %.2f s\n", mapOk ? "YES" : "NONE", nProf, nProf * MAP_STEP / 1000.0f, nNode, mapT);
  for (int j = 0; j < nNode; j++) Serial.printf("  %c %6.0f mm heading %+5d %s\n", mnode[j].t, mnode[j].d2 * 2.0f, mnode[j].h, mnode[j].s > 0 ? "RIGHT" : mnode[j].s < 0 ? "LEFT" : "");
}
