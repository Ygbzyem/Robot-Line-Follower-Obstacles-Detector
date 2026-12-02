// =====================================================================
//                         OLED USER INTERFACE 128x64
// =====================================================================
GFXcanvas1 oled(128, 64);          // draw into the RAM buffer, then send to the OLED
bool oledOk = false; uint8_t oledAddr = 0x3C;
uint8_t oledBuf[1024]; bool oledPending = false; int oledChunk = 0;
void oledCmd(uint8_t c) { Wire.beginTransmission(oledAddr); Wire.write(0x00); Wire.write(c); Wire.endTransmission(); }
void oledInit() {
  const uint8_t init[] = {0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40, 0x8D, 0x14, 0x20, 0x00,   // 0x20 0x00: horizontal addressing
                          0xA1, 0xC8, 0xDA, 0x12, 0x81, 0xCF, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0xAF};
  for (uint8_t c : init) oledCmd(c);
}
// convert the canvas (horizontal rows) -> SSD1306 page format, start sending
void oledPrepare() {
  const uint8_t* src = oled.getBuffer();
  memset(oledBuf, 0, sizeof oledBuf);
  for (int y = 0; y < 64; y++) {
    uint8_t bit = 1 << (y & 7); int pg = (y >> 3) << 7; const uint8_t* row = src + (y << 4);
    for (int x = 0; x < 128; x++) if (row[x >> 3] & (0x80 >> (x & 7))) oledBuf[pg + x] |= bit;
  }
  oledChunk = 0; oledPending = true;
}
// send one 16-byte packet (~0.45 ms at 400 kHz). 64 packets = 1 frame
void oledStep() {
  if (!oledPending) return;
  if (oledChunk == 0) { oledCmd(0x21); oledCmd(0); oledCmd(127); oledCmd(0x22); oledCmd(0); oledCmd(7); }
  Wire.beginTransmission(oledAddr); Wire.write(0x40); Wire.write(oledBuf + oledChunk * 16, 16); Wire.endTransmission();
  if (++oledChunk >= 64) oledPending = false;
}
enum { P_HOME, P_SPEED, P_VMAX, P_SENSOR, P_CAL, P_AVOID, P_RESULT, P_INFO, P_WIFI, NPAGE };
const char* PNAME[NPAGE] = {"READY", "CORNER SPEED", "STRAIGHT SPEED", "SENSOR", "CALIBRATE", "OBSTACLE AVOID", "RESULT", "INFO", "WIFI LOG"};
const char* PHINT[NPAGE] = {"SET:MODE", "SET: +10%", "SET: +10%", "", "SET: START", "SET: SWAP SIDE", "START: RUN", "SET: WHEEL CAL", "SET: ON/OFF"};
int page = P_HOME; bool dirty = true; uint32_t tDraw = 0, tBat = 0;
float vbat = 0;
float readVbat() {
  uint32_t t = 0; for (int i = 0; i < 8; i++) t += analogRead(PIN_VBAT);
  return t / 8.0f * 3.3f / 4095.0f * VBAT_RATIO * cfg.vcal;
}
bool batLow() { return vbat > 3.0f && vbat < VBAT_LOW; }
void oledShow() {                       // draw the whole frame (used when the robot is still, ~30 ms)
  if (!oledOk) return;
  oledPrepare(); while (oledPending) oledStep();
}
void txt(int x, int y, int sz, const char* s) { oled.setTextSize(sz); oled.setCursor(x, y); oled.print(s); }
void txtC(int y, int sz, const char* s) { txt((128 - (int)strlen(s) * 6 * sz) / 2, y, sz, s); }
void txtR(int xr, int y, int sz, const char* s) { txt(xr - (int)strlen(s) * 6 * sz, y, sz, s); }
// status box: pass = white background black text, fail = border + diagonal stripe
void chip(int x, int y, int w, const char* s, bool ok) {
  if (ok) { oled.fillRoundRect(x, y, w, 11, 2, SSD1306_WHITE); oled.setTextColor(SSD1306_BLACK); }
  else    { oled.drawRoundRect(x, y, w, 11, 2, SSD1306_WHITE); oled.drawLine(x + 2, y + 9, x + w - 3, y + 1, SSD1306_WHITE); }
  txt(x + (w - (int)strlen(s) * 6) / 2 + 1, y + 2, 1, s);
  oled.setTextColor(SSD1306_WHITE);
}
void battIcon(int x, int y) {
  oled.drawRect(x, y, 13, 7, SSD1306_BLACK); oled.fillRect(x + 13, y + 2, 2, 3, SSD1306_BLACK);
  float f = constrain((vbat - 6.6f) / (8.4f - 6.6f), 0.0f, 1.0f);
  int w = (int)(f * 9 + 0.5f);
  if (w > 0) oled.fillRect(x + 2, y + 2, w, 3, SSD1306_BLACK);
}
void header() {
  oled.fillRect(0, 0, 128, 11, SSD1306_WHITE);
  oled.setTextColor(SSD1306_BLACK);
  txt(2, 2, 1, PNAME[page]);
  char b[8];
  if (vbat > 3.0f) snprintf(b, sizeof b, "%.1fV", vbat); else snprintf(b, sizeof b, "--V");
  txtR(110, 2, 1, b);
  battIcon(112, 2);
  oled.setTextColor(SSD1306_WHITE);
}
void footer() {
  oled.drawFastHLine(0, 53, 128, SSD1306_WHITE);
  if (page == P_SENSOR) { char b[16]; snprintf(b, sizeof b, "D %.0fmm", dist()); txt(0, 56, 1, b); }   // push the robot 1 m to check cpr
  else txt(0, 56, 1, PHINT[page]);
  for (int i = 0; i < NPAGE; i++) {        // page dots
    int x = 128 - NPAGE * 5 + i * 5 + 1;
    if (i == page) oled.fillRect(x, 57, 3, 5, SSD1306_WHITE); else oled.drawPixel(x + 1, 59, SSD1306_WHITE);
  }
}
void bigValue(int v, int vmin, int vmax, const char* note) {
  char b[8]; snprintf(b, sizeof b, "%d%%", v);
  txtC(15, 3, b);
  (void)note;
  oled.drawRoundRect(4, 41, 120, 8, 3, SSD1306_WHITE);
  int w = (int)(116.0f * (v - vmin) / max(1, vmax - vmin));
  if (w > 0) oled.fillRoundRect(6, 43, w, 4, 1, SSD1306_WHITE);
}
void pageHome() {
  if (!cfg.calOk) {
    oled.fillRoundRect(4, 14, 120, 16, 3, SSD1306_WHITE); oled.setTextColor(SSD1306_BLACK);
    txtC(18, 1, "NOT CALIBRATED"); oled.setTextColor(SSD1306_WHITE);
  } else if (batLow() && (millis() / 500) % 2) {
    oled.fillRoundRect(4, 13, 120, 18, 3, SSD1306_WHITE); oled.setTextColor(SSD1306_BLACK);
    txtC(15, 2, "BATT LOW!"); oled.setTextColor(SSD1306_WHITE);
  } else txtC(15, 2, "READY");
  char b[26];
  if (runMode == 0) snprintf(b, sizeof b, "NORMAL %d/%d%%", cfg.base, cfg.vmax);
  else if (runMode == 1) snprintf(b, sizeof b, "DEMO: RECORD MAP");
  else if (mapOk) snprintf(b, sizeof b, "FAST %.1fm %dd", mapLen / 1000, nNode);
  else snprintf(b, sizeof b, "FAST: NO MAP");
  if (runMode) { oled.fillRect(0, 31, 128, 10, SSD1306_WHITE); oled.setTextColor(SSD1306_BLACK); }
  txtC(32, 1, b); oled.setTextColor(SSD1306_WHITE);
  chip(1, 41, 30, "MPU", mpuOk); chip(33, 41, 30, "VL53", vlOk); chip(65, 41, 30, "LINE", cfg.calOk);
  chip(97, 41, 30, "BAT", vbat > 3.0f && !batLow());
}
void pageSensor() {
  const int top = 13, h = 22;
  for (int i = 0; i < 8; i++) {
    int x = 3 + i * 16;
    oled.drawRect(x, top, 13, h, SSD1306_WHITE);
    int f = (int)(val[i] * (h - 2) + 0.5f);
    if (f > 0) oled.fillRect(x + 1, top + h - 1 - f, 11, f, SSD1306_WHITE);
  }
  // belongs to the line position
  oled.drawFastHLine(3, 39, 125, SSD1306_WHITE);
  oled.drawFastVLine(65, 37, 5, SSD1306_WHITE);
  if (seen) { int x = 65 + (int)(pos / 3.5f * 58); oled.fillTriangle(x - 3, 43, x + 3, 43, x, 38, SSD1306_WHITE); }
  char b[28];
  if (seen) snprintf(b, sizeof b, "P%+.1f", pos); else snprintf(b, sizeof b, "P --");
  txt(0, 45, 1, b);
  if (vlOk) snprintf(b, sizeof b, "VL%4u", vlMM > 2000 ? 0 : vlMM); else snprintf(b, sizeof b, "VL --");
  txt(40, 45, 1, b);
  if (junc) chip(98, 44, 30, "JUNC", true);
  else { snprintf(b, sizeof b, "Y%+4.0f", heading()); txt(86, 45, 1, b); }
}
void pageCal() {
  txtC(14, 1, "Sensor bar on LINE");
  txtC(24, 1, "auto turn ~5 s");
  char b[32];
  if (calGood < 0) snprintf(b, sizeof b, "%s", cfg.calOk ? "Calibrated (saved)" : "Not calibrated");
  else snprintf(b, sizeof b, "Result: %d/8 channels %s", calGood, cfg.calOk ? "OK" : "ERROR");
  if (calGood >= 0 && !cfg.calOk) { oled.fillRect(0, 34, 128, 10, SSD1306_WHITE); oled.setTextColor(SSD1306_BLACK); }
  txtC(35, 1, b); oled.setTextColor(SSD1306_WHITE);
  snprintf(b, sizeof b, "enc %+d %+d  gyro %+d", cfg.sgnL, cfg.sgnR, cfg.gsgn);
  txtC(45, 1, b);
}
void pageAvoid() {
  txt(2, 15, 1, "Avoid side:");
  txtR(126, 13, 2, cfg.side ? "RIGHT" : "LEFT");
  char b[24];
  if (cfg.avMode) {
    snprintf(b, sizeof b, "MN out%3.0f par%3.0f", cfg.outMm, cfg.parMm);   txt(2, 33, 1, b);
    snprintf(b, sizeof b, "obs %3.0f ang %.0f/%.0f", cfg.obs, cfg.aout, cfg.aback); txt(2, 43, 1, b);
  } else {
    snprintf(b, sizeof b, "AUTO lat %3.0f", cfg.lat);   txt(2, 33, 1, b);
    snprintf(b, sizeof b, "obs %3.0f ang %.0f/%.0f", cfg.obs, cfg.aout, cfg.aback); txt(2, 43, 1, b);
  }
}
void pageResult() {
  if (!res.has) { txtC(26, 1, "No run yet"); return; }
  bool fin = strcmp(res.why, "TO FINISH") == 0;
  if (fin) txtC(14, 1, "TO FINISH");
  else { oled.fillRect(0, 13, 128, 10, SSD1306_WHITE); oled.setTextColor(SSD1306_BLACK); txtC(14, 1, res.why); oled.setTextColor(SSD1306_WHITE); }
  char b[24]; snprintf(b, sizeof b, "%.2fs", res.t); txtC(25, 2, b);
  snprintf(b, sizeof b, "%.2fm %.2fm/s OB%d", res.d / 1000.0f, res.v, res.obs); txtC(43, 1, b);
}
void pageInfo() {
  char b[26];
  snprintf(b, sizeof b, "kp %.1f  kd %.2f", cfg.kp, cfg.kd);              txt(0, 13, 1, b);
  snprintf(b, sizeof b, "cpr %.0f  wheel %.0f", cfg.cpr, cfg.wheel);         txt(0, 23, 1, b);
  snprintf(b, sizeof b, "track %.0f  sens %.0f", cfg.track, cfg.sensAx);    txt(0, 33, 1, b);
  snprintf(b, sizeof b, "vfull %.0f lag %.0f %s", cfg.vfull, cfg.sdly, wpidOk() ? "PID" : "");  txt(0, 43, 1, b);
}
bool wifiOn = false;
void pageWifi() {
  if (!cfg.wifi) { txtC(20, 1, "WiFi is OFF"); txtC(34, 1, "SET to turn on"); return; }
  txt(0, 13, 1, "Net: LINE-ROBOT"); txt(0, 23, 1, "Pass: 12345678");
  txt(0, 33, 1, "Web : 192.168.4.1");
  char b[24];
  if (wifiOn) snprintf(b, sizeof b, "ON | %d clients connected", WiFi.softAPgetStationNum()); else snprintf(b, sizeof b, "starting...");
  txt(0, 43, 1, b);
}
void drawPage() {
  if (!oledOk) return;
  oled.fillScreen(0); oled.setTextColor(SSD1306_WHITE);
  header();
  switch (page) {
    case P_HOME: pageHome(); break;
    case P_SPEED: bigValue(cfg.base, 20, 80, "corner"); break;
    case P_VMAX: bigValue(cfg.vmax, 30, 100, "straight"); break;
    case P_SENSOR: pageSensor(); break;
    case P_CAL: pageCal(); break;
    case P_AVOID: pageAvoid(); break;
    case P_RESULT: pageResult(); break;
    case P_INFO: pageInfo(); break;
    case P_WIFI: pageWifi(); break;
  }
  footer();
  oledShow();
}
// "working" screen (calibration, get ready, errors)
void uiBusy(const char* title, const char* l1, const char* l2) {
  if (!oledOk) return;
  oled.fillScreen(0);
  oled.fillRect(0, 0, 128, 11, SSD1306_WHITE); oled.setTextColor(SSD1306_BLACK); txtC(2, 1, title);
  oled.setTextColor(SSD1306_WHITE);
  txtC(22, 1, l1); txtC(36, 1, l2);
  oled.drawRoundRect(0, 0, 128, 64, 3, SSD1306_WHITE);
  oledShow();
}
// screen while RUNNING: drawn once, not updated any more
void uiGo() {
  if (!oledOk) return;
  oled.fillScreen(0);
  oled.fillRect(0, 0, 128, 64, SSD1306_WHITE); oled.setTextColor(SSD1306_BLACK);
  txtC(8, 3, "GO!");
  char b[24]; snprintf(b, sizeof b, "CRN %d%%  STR %d%%", cfg.base, cfg.vmax); txtC(38, 1, b);
  txtC(50, 1, "press a button = STOP");
  oled.setTextColor(SSD1306_WHITE);
  oledShow();
}
void uiAfterRun() { page = P_RESULT; dirty = true; }
float vbatQuick() { return analogRead(PIN_VBAT) * 3.3f / 4095.0f * VBAT_RATIO * cfg.vcal; }
void uiRun(float tS, float dMm, float spd, const char* st) {
  if (!oledOk || oledPending) return;          // previous frame not fully sent -> skip
  static float vb = 0; float v = vbatQuick(); vb = vb < 0.1f ? v : vb * 0.8f + v * 0.2f;
  oled.fillScreen(0); oled.setTextColor(SSD1306_WHITE);
  oled.fillRect(0, 0, 128, 11, SSD1306_WHITE); oled.setTextColor(SSD1306_BLACK);
  txt(2, 2, 1, st);
  char b[24]; snprintf(b, sizeof b, "%.1fV", vb); txtR(126, 2, 1, b);
  oled.setTextColor(SSD1306_WHITE);
  snprintf(b, sizeof b, "%.1fs", tS); txtC(16, 3, b);
  snprintf(b, sizeof b, "%.2fm", dMm / 1000.0f); txt(2, 44, 1, b);
  snprintf(b, sizeof b, "OB %d", nObs); txtC(44, 1, b);
  snprintf(b, sizeof b, "%3.0f%%", spd); txtR(126, 44, 1, b);
  int w = (int)(124 * constrain(spd, 0.0f, 100.0f) / 100.0f);
  oled.drawRect(0, 55, 128, 8, SSD1306_WHITE); if (w > 0) oled.fillRect(2, 57, w, 4, SSD1306_WHITE);
  oledPrepare();
}
void uiRunStep() {
  static uint32_t t = 0;
  if (oledPending && micros() - t >= 3000) { t = micros(); oledStep(); }
}
void uiAfterCal() { page = P_CAL; dirty = true; }
void splash() {
  if (!oledOk) return;
  oled.fillScreen(0); oled.setTextColor(SSD1306_WHITE);
  oled.drawRoundRect(0, 0, 128, 64, 4, SSD1306_WHITE);
  txtC(7, 2, "ROBOT");
  txtC(26, 1, "LINE ROBOT");
  oled.drawFastHLine(24, 37, 80, SSD1306_WHITE);
  chip(4, 44, 38, "MPU", mpuOk); chip(45, 44, 38, "VL53", vlOk); chip(86, 44, 38, "LINE", cfg.calOk);
  oledShow();
}
