// navi_integration.ino
// ─────────────────────────────────────────────────────────────────────────────
// Adds navi_comm serial protocol to navi_uno without touching motor/servo code.
//
// Publishes (Pi receives):
//   HBT,SEQ,,uptime_ms                            1 Hz
//   DAT,SEQ,ULTRA,front,left,right,back            5 Hz
//
// Parses (Pi sends):
//   CMD,SEQ,,DRIVE,left_pwm,right_pwm  → autonomous drive, replies ACK
//   CMD,SEQ,,STOP                      → stop motors, replies ACK
//   CMD,SEQ,,PING                      → replies ACK
//
// Autonomous mode:
//   DRIVE overrides the joystick. Motors are written directly via driveMotor()
//   AFTER updateRamp() so the autonomous command always wins.
//   Times out after 500 ms if the Pi goes silent → joystick takes back over.
//   Ultrasonic safety and limit switch (SW_FRONT) are still respected.
//
// No IMU — BNO055 not present on this hardware revision.
// ─────────────────────────────────────────────────────────────────────────────

// ── Protocol state ────────────────────────────────────────────────────────────
static char     naviRxBuf[128];
static uint8_t  naviRxPos = 0;
static uint16_t naviTxSeq = 0;

// ── Autonomous mode ───────────────────────────────────────────────────────────
static bool          autoMode    = false;
static int           autoL       = 0;
static int           autoR       = 0;
static unsigned long lastDriveMs = 0;

static const unsigned long AUTO_TIMEOUT_MS = 500;

// ── Publish timers ────────────────────────────────────────────────────────────
static unsigned long lastUltraMs = 0;
static unsigned long lastHbtMs   = 0;

// ─────────────────────────────────────────────────────────────────────────────
// naviSetup — call at end of setup()
// ─────────────────────────────────────────────────────────────────────────────
void naviSetup() {
  // Serial already started in setup(). Nothing extra needed.
}

// ─────────────────────────────────────────────────────────────────────────────
// naviLoop — call at end of loop()
// ─────────────────────────────────────────────────────────────────────────────
void naviLoop() {
  unsigned long now = millis();

  // ── Parse incoming bytes from Pi ──────────────────────────────────────────
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (naviRxPos > 0) {
        naviRxBuf[naviRxPos] = '\0';
        naviHandleLine(naviRxBuf);
        naviRxPos = 0;
      }
    } else if (naviRxPos < 127) {
      naviRxBuf[naviRxPos++] = c;
    }
  }

  // ── Auto timeout — joystick takes back over if Pi goes silent ────────────
  if (autoMode && (now - lastDriveMs > AUTO_TIMEOUT_MS)) {
    autoMode = false;
  }

  // ── Autonomous motor override ─────────────────────────────────────────────
  // Runs AFTER updateRamp() so this write wins. Applies safety stops.
  if (autoMode) {
    int safeL = autoL;
    int safeR = autoR;

    // Ultrasonic safety
    if (safeL > 0 && safeR > 0 && distFront < safeDistance) { safeL = 0; safeR = 0; }
    if (safeL < 0 && safeR < 0 && distBack  < safeDistance) { safeL = 0; safeR = 0; }

    // Limit switch — front bumper
    if (safeL > 0 && safeR > 0 && mcp.digitalRead(SW_FRONT) == LOW) { safeL = 0; safeR = 0; }

    driveMotor(safeL, ML_RPWM, ML_LPWM);
    driveMotor(safeR, MR_RPWM, MR_LPWM);
    currentL = safeL;
    currentR = safeR;
  }

  // ── Publish ultrasonic at 5 Hz ────────────────────────────────────────────
  if (now - lastUltraMs >= 200) {
    lastUltraMs = now;
    char buf[64];
    snprintf(buf, sizeof(buf), "DAT,%03u,ULTRA,%d,%d,%d,%d",
      naviTxSeq, distFront, distLeft, distRight, distBack);
    Serial.println(buf);
    naviTxSeq = (naviTxSeq + 1) % 1000;
  }

  // ── Heartbeat at 1 Hz ─────────────────────────────────────────────────────
  if (now - lastHbtMs >= 1000) {
    lastHbtMs = now;
    char buf[40];
    snprintf(buf, sizeof(buf), "HBT,%03u,,%lu", naviTxSeq, now);
    Serial.println(buf);
    naviTxSeq = (naviTxSeq + 1) % 1000;
  }
}

// ─────────────────────────────────────────────────────────────────────────────
// naviHandleLine — parse one incoming navi_comm line.
// Manual split — strtok must NOT be used (collapses empty CSV fields).
// ─────────────────────────────────────────────────────────────────────────────
void naviHandleLine(char* line) {
  char* parts[8] = {};
  uint8_t count = 0;
  char* p = line;
  while (count < 8) {
    parts[count++] = p;
    char* comma = strchr(p, ',');
    if (!comma) break;
    *comma = '\0';
    p = comma + 1;
  }

  if (count < 4 || strcmp(parts[0], "CMD") != 0) return;

  uint16_t inSeq = (uint16_t)atoi(parts[1]);
  char*    cmd   = parts[3];
  char     ack[32];

  if (strcmp(cmd, "DRIVE") == 0 && count >= 6) {
    autoL       = constrain(atoi(parts[4]), -255, 255);
    autoR       = constrain(atoi(parts[5]), -255, 255);
    autoMode    = true;
    lastDriveMs = millis();
    snprintf(ack, sizeof(ack), "ACK,%03u,,%03u", naviTxSeq, inSeq);
    Serial.println(ack);
    naviTxSeq = (naviTxSeq + 1) % 1000;

  } else if (strcmp(cmd, "STOP") == 0) {
    autoMode = false;
    autoL    = 0;
    autoR    = 0;
    stopMotorsNow();
    snprintf(ack, sizeof(ack), "ACK,%03u,,%03u", naviTxSeq, inSeq);
    Serial.println(ack);
    naviTxSeq = (naviTxSeq + 1) % 1000;

  } else if (strcmp(cmd, "PING") == 0) {
    snprintf(ack, sizeof(ack), "ACK,%03u,,%03u", naviTxSeq, inSeq);
    Serial.println(ack);
    naviTxSeq = (naviTxSeq + 1) % 1000;
  }
}
