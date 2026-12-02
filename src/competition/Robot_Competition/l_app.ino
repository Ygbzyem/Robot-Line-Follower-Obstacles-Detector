void uiLoop() {
  uint32_t now = millis();
  if (now - tBat >= 500) {                 // read the battery 2 times/s, light filtering
    tBat = now; float v = readVbat();
    if (fabsf(v - vbat) > 0.05f) dirty = true;
    vbat = vbat < 0.1f ? v : vbat * 0.7f + v * 0.3f;
  }
  if (page == P_SENSOR) {                  // sensor page: read continuously, drawn ~8 times/s (WiFi off because it holds ADC2)
    wifiStop(); update(); readLine();
    if (now - tDraw >= 120) dirty = true;
  }
  if (page == P_HOME && batLow() && now - tDraw >= 500) dirty = true;   // blink the battery warning
  if (page == P_WIFI && now - tDraw >= 1000) dirty = true;
  if (page != P_SENSOR) wifiStart();
  if (wifiOn) web.handleClient();
  if (dirty) { dirty = false; tDraw = now; drawPage(); }
}
void uiButton(int b) {
  if (b < 0) return;
  if (b == 0) { runCourse(); dirty = true; return; }           // START: run from any page
  if (b == 2) { page = (page + 1) % NPAGE; dirty = true; digitalWrite(PIN_BUZ, HIGH); delay(8); digitalWrite(PIN_BUZ, LOW); return; }
  // SET: action for the current page
  switch (page) {
    case P_SPEED: cfg.base = cfg.base >= 80 ? 20 : min(80, cfg.base + 10); cfgSave(); break;
    case P_VMAX:  cfg.vmax = cfg.vmax >= 100 ? 30 : min(100, cfg.vmax + 10); cfgSave(); break;   // C3.18: 73 -> 83 -> 93 -> 100 (was 103)
    case P_CAL:   calibrate(); break;
    case P_AVOID: cfg.side ^= 1; cfgSave(); break;
    case P_WIFI:  cfg.wifi ^= 1; cfgSave(); if (!cfg.wifi) wifiStop(); break;
    case P_HOME: runMode = (runMode + 1) % 3; break;              // SET on the home page: switch mode NORMAL -> DEMO -> FAST
    case P_RESULT: page = P_SENSOR; break;
    case P_INFO: wheelCal(); break;               // v3.2: SET on the INFO page = measure wheel speed (wcal)
    default: break;
  }
  beep(1, 25); dirty = true;
}
void robotSetup() {   // called by setup() in Robot_Competition.ino
  Serial.setRxBufferSize(1024);   // the 'export' line is ~600 characters -> pasting it back at once loses nothing
  Serial.begin(115200);
  pinMode(PIN_BUZ, OUTPUT); digitalWrite(PIN_BUZ, LOW);
  pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT); pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT);
  PWM_ATTACH(PIN_PWMA, 0); PWM_ATTACH(PIN_PWMB, 1);
  coast();
  for (int i = 0; i < 3; i++) pinMode(BTN[i], INPUT_PULLUP);
  pinMode(ENC_LA, INPUT_PULLUP); pinMode(ENC_LB, INPUT_PULLUP); pinMode(ENC_RA, INPUT_PULLUP); pinMode(ENC_RB, INPUT_PULLUP);
  prevL = (digitalRead(ENC_LA) << 1) | digitalRead(ENC_LB);
  prevR = (digitalRead(ENC_RA) << 1) | digitalRead(ENC_RB);
  attachInterrupt(digitalPinToInterrupt(ENC_LA), isrL, CHANGE); attachInterrupt(digitalPinToInterrupt(ENC_LB), isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_RA), isrR, CHANGE); attachInterrupt(digitalPinToInterrupt(ENC_RB), isrR, CHANGE);
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_VBAT, ADC_11db);
  for (int i = 0; i < 8; i++) analogSetPinAttenuation(LPIN[i], ADC_11db);
  Wire.begin(PIN_SDA, PIN_SCL); Wire.setClock(I2C_HZ); Wire.setTimeOut(5);
  delay(800);
  cfgLoad(); mapLoad(); dBand = prefs.getFloat("db", 25.0f);
  for (int i = 0; i < 3 && !mpuOk; i++) { mpuOk = mpuInit(); if (!mpuOk) delay(200); }
  for (int i = 0; i < 3 && !vlOk; i++) { vlOk = vl.begin(0x29, false, &Wire); if (!vlOk) delay(200); }
  if (vlOk) {
    if (VL_LONG) vl.configSensor(Adafruit_VL53L0X::VL53L0X_SENSE_LONG_RANGE);   // v3.8: longer range (sees the brick earlier)
    else vl.setMeasurementTimingBudgetMicroSeconds(20000);
    vlOk = vl.startRangeContinuous(VL_LONG ? 33 : 20);
  }
  if (mpuOk) calibrateGyro();
  // OLED: only enabled if it answers on I2C (the robot still runs without OLED)
  for (uint8_t a : {0x3C, 0x3D}) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { oledAddr = a; oledInit(); oledOk = true; break; }
  }
  vbat = readVbat();
  webInit();
  Serial.printf("\n=== LINE ROBOT v3.8 ===  OLED %s | MODE = page | SET = action | START = run\n", oledOk ? "OK" : "NONE");
  info();
  splash();
  beep(cfg.calOk ? 1 : 2, 60);
  delay(1200);
  dirty = true;
}
void robotLoop() {    // called by loop() in Robot_Competition.ino
  uiButton(pressed());
  uiLoop();
  handleSerial();
}
