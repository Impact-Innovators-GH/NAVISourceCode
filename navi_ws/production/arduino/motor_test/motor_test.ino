// motor_test.ino
// Minimal motor + joystick sketch for bench testing.
// No MCP23017, no sensors, no I2C.
//
// Serial protocol (navi_comm subset):
//   Outgoing:  HBT,SEQ,,uptime_ms          — 1 Hz
//              DBG,SEQ,,jX,jY,L,R          — 10 Hz live state
//              ACK,SEQ,,acked_seq           — reply to every CMD
//   Incoming:  CMD,SEQ,,PING
//              CMD,SEQ,,DRIVE,left,right    — override joystick (500 ms timeout)
//              CMD,SEQ,,STOP               — kill motors, return to joystick

// ── Motor pins ────────────────────────────────────────────────────────────────
#define ML_RPWM 13
#define ML_LPWM 10
#define MR_RPWM  5
#define MR_LPWM  6
#define L_REN   11
#define L_LEN   12
#define R_REN    7
#define R_LEN    8

// ── Joystick ──────────────────────────────────────────────────────────────────
#define JOY_X A0
#define JOY_Y A1

// ── Settings ──────────────────────────────────────────────────────────────────
const int DEAD_ZONE = 40;
const int MAX_SPEED = 200;
const int RAMP_STEP = 6;

// ── State ─────────────────────────────────────────────────────────────────────
static int currentL = 0;
static int currentR = 0;

static bool          autoMode    = false;
static int           autoL       = 0;
static int           autoR       = 0;
static unsigned long lastDriveMs = 0;
static const unsigned long AUTO_TIMEOUT_MS = 500;

// ── Serial protocol ───────────────────────────────────────────────────────────
static char     rxBuf[128];
static uint8_t  rxPos = 0;
static uint16_t txSeq = 0;

static unsigned long lastHbtMs   = 0;
static unsigned long lastDebugMs = 0;

// ── Motor helpers ─────────────────────────────────────────────────────────────
void driveMotor(int speed, int rpwm, int lpwm) {
  int pwm = abs(speed);
  if (pwm > 0 && pwm < 90) pwm = 90;
  if (speed > 0) {
    analogWrite(rpwm, pwm);
    analogWrite(lpwm, 0);
  } else if (speed < 0) {
    analogWrite(rpwm, 0);
    analogWrite(lpwm, pwm);
  } else {
    analogWrite(rpwm, 0);
    analogWrite(lpwm, 0);
  }
}

void updateRamp(int targetL, int targetR) {
  if (targetL == 0) currentL = 0;
  else currentL += constrain(targetL - currentL, -RAMP_STEP, RAMP_STEP);

  if (targetR == 0) currentR = 0;
  else currentR += constrain(targetR - currentR, -RAMP_STEP, RAMP_STEP);

  driveMotor(currentL, ML_RPWM, ML_LPWM);
  driveMotor(currentR, MR_RPWM, MR_LPWM);
}

void stopMotors() {
  currentL = 0; currentR = 0;
  driveMotor(0, ML_RPWM, ML_LPWM);
  driveMotor(0, MR_RPWM, MR_LPWM);
}

// ── Protocol helpers ──────────────────────────────────────────────────────────
void sendAck(uint16_t inSeq) {
  char buf[32];
  snprintf(buf, sizeof(buf), "ACK,%03u,,%03u", txSeq, inSeq);
  Serial.println(buf);
  txSeq = (txSeq + 1) % 1000;
}

void handleLine(char* line) {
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
  char* cmd = parts[3];

  if (strcmp(cmd, "PING") == 0) {
    sendAck(inSeq);

  } else if (strcmp(cmd, "DRIVE") == 0 && count >= 6) {
    autoL = constrain(atoi(parts[4]), -255, 255);
    autoR = constrain(atoi(parts[5]), -255, 255);
    autoMode    = true;
    lastDriveMs = millis();
    sendAck(inSeq);

  } else if (strcmp(cmd, "STOP") == 0) {
    autoMode = false;
    autoL = 0; autoR = 0;
    stopMotors();
    sendAck(inSeq);
  }
}

// ── Setup ─────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);

  pinMode(ML_RPWM, OUTPUT); pinMode(ML_LPWM, OUTPUT);
  pinMode(MR_RPWM, OUTPUT); pinMode(MR_LPWM, OUTPUT);
  pinMode(L_REN, OUTPUT);   pinMode(L_LEN, OUTPUT);
  pinMode(R_REN, OUTPUT);   pinMode(R_LEN, OUTPUT);

  digitalWrite(L_REN, HIGH); digitalWrite(L_LEN, HIGH);
  digitalWrite(R_REN, HIGH); digitalWrite(R_LEN, HIGH);

  // Wait for USB CDC host so boot message isn't dropped
  unsigned long t = millis();
  while (!Serial && millis() - t < 3000) {}

  Serial.println("MOTOR_TEST_READY");
}

// ── Loop ──────────────────────────────────────────────────────────────────────
void loop() {
  unsigned long now = millis();

  // ── Parse incoming serial ─────────────────────────────────────────────────
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (rxPos > 0) {
        rxBuf[rxPos] = '\0';
        handleLine(rxBuf);
        rxPos = 0;
      }
    } else if (rxPos < 127) {
      rxBuf[rxPos++] = c;
    }
  }

  // ── Auto timeout ──────────────────────────────────────────────────────────
  if (autoMode && (now - lastDriveMs > AUTO_TIMEOUT_MS)) {
    autoMode = false;
  }

  // ── Drive ─────────────────────────────────────────────────────────────────
  if (autoMode) {
    driveMotor(autoL, ML_RPWM, ML_LPWM);
    driveMotor(autoR, MR_RPWM, MR_LPWM);
    currentL = autoL;
    currentR = autoR;
  } else {
    int x = analogRead(JOY_X) - 512;
    int y = analogRead(JOY_Y) - 512;
    if (abs(x) < DEAD_ZONE) x = 0;
    if (abs(y) < DEAD_ZONE) y = 0;
    int throttle = map(y, -512, 512, -MAX_SPEED, MAX_SPEED);
    int steering = map(x, -512, 512, -MAX_SPEED, MAX_SPEED);
    int targetL  = constrain(throttle + steering, -255, 255);
    int targetR  = constrain(throttle - steering, -255, 255);
    updateRamp(targetL, targetR);
  }

  // ── Heartbeat at 1 Hz ─────────────────────────────────────────────────────
  if (now - lastHbtMs >= 1000) {
    lastHbtMs = now;
    char buf[40];
    snprintf(buf, sizeof(buf), "HBT,%03u,,%lu", txSeq, now);
    Serial.println(buf);
    txSeq = (txSeq + 1) % 1000;
  }

  // ── Debug state at 10 Hz ──────────────────────────────────────────────────
  if (now - lastDebugMs >= 100) {
    lastDebugMs = now;
    int jx = analogRead(JOY_X) - 512;
    int jy = analogRead(JOY_Y) - 512;
    char buf[64];
    snprintf(buf, sizeof(buf), "DBG,%03u,,%d,%d,%d,%d",
             txSeq, jx, jy, currentL, currentR);
    Serial.println(buf);
    txSeq = (txSeq + 1) % 1000;
  }
}
