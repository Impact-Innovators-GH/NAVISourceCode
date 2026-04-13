#include <Wire.h>
#include <Adafruit_MCP23X17.h>
#include <Adafruit_PWMServoDriver.h>

#define ML_RPWM 13
#define ML_LPWM 10
#define MR_RPWM 5
#define MR_LPWM 6

#define L_REN 11
#define L_LEN 12
#define R_REN 7
#define R_LEN 8

#define joyX A0
#define joyY A1

#define MCP_ADDR 0x27
#define PCA_ADDR 0x40
#define SW_FRONT 8

// Ultrasonic TRIG on MCP
#define TRIG_FRONT 0
#define TRIG_LEFT  1
#define TRIG_RIGHT 2
#define TRIG_BACK  3

// Ultrasonic ECHO on UNO
#define ECHO_FRONT 2
#define ECHO_LEFT  3
#define ECHO_RIGHT 4
#define ECHO_BACK  9

// PCA9685 channels
#define SERVO_FRONT_LEFT   0
#define SERVO_FRONT_RIGHT  1
#define SERVO_BACK_LEFT    3
#define SERVO_BACK_RIGHT   5

Adafruit_MCP23X17 mcp;
Adafruit_PWMServoDriver pca = Adafruit_PWMServoDriver(PCA_ADDR);

// ================= DRIVE SETTINGS =================
const int deadZone = 40;
const int SPEED_LIMIT = 20;

const int RAMP_INTERVAL = 40;   // ms
const int FWD_RAMP_STEP = 2;    // forward acceleration
const int REV_RAMP_STEP = 1;    // reverse acceleration
const int BRAKE_STEP    = 4;    // soft braking

const int safeDistance = 20;

// ================= SERVO SETTINGS =================
#define SERVO_MIN 130
#define SERVO_MAX 500

// ================= STATE =================
int currentL = 0;
int currentR = 0;

int distFront = 999;
int distLeft  = 999;
int distRight = 999;
int distBack  = 999;

unsigned long lastPrint = 0;
unsigned long lastUltraRead = 0;
unsigned long lastServoMove = 0;
unsigned long lastRampTime = 0;

// Servo scan state
int frontLeftAngle  = 135;
int frontRightAngle = 45;
int backLeftAngle   = 135;
int backRightAngle  = 45;

int frontLeftStep  = 3;
int frontRightStep = 3;
int backLeftStep   = 3;
int backRightStep  = 3;

int servoIndex = 0;

// ================= SERVO FUNCTIONS =================
int angleToPulse(int angle) {
  return map(angle, 0, 180, SERVO_MIN, SERVO_MAX);
}

void setServoAngle(uint8_t channel, int angle) {
  pca.setPWM(channel, 0, angleToPulse(angle));
}

void updateOneServo() {
  switch (servoIndex) {
    case 0:
      frontLeftAngle += frontLeftStep;
      if (frontLeftAngle >= 170 || frontLeftAngle <= 100) {
        frontLeftStep = -frontLeftStep;
      }
      setServoAngle(SERVO_FRONT_LEFT, frontLeftAngle);
      break;

    case 1:
      frontRightAngle += frontRightStep;
      if (frontRightAngle >= 80 || frontRightAngle <= 10) {
        frontRightStep = -frontRightStep;
      }
      setServoAngle(SERVO_FRONT_RIGHT, frontRightAngle);
      break;

    case 2:
      backLeftAngle += backLeftStep;
      if (backLeftAngle >= 170 || backLeftAngle <= 100) {
        backLeftStep = -backLeftStep;
      }
      setServoAngle(SERVO_BACK_LEFT, backLeftAngle);
      break;

    case 3:
      backRightAngle += backRightStep;
      if (backRightAngle >= 80 || backRightAngle <= 10) {
        backRightStep = -backRightStep;
      }
      setServoAngle(SERVO_BACK_RIGHT, backRightAngle);
      break;
  }

  servoIndex++;
  if (servoIndex > 3) servoIndex = 0;
}

// ================= MOTOR FUNCTIONS =================
void driveMotor(int speedValue, int RPWM, int LPWM) {
  int pwm = abs(speedValue);
  if (pwm > 0 && pwm < 90) pwm = 90;

  if (speedValue > 0) {
    analogWrite(RPWM, pwm);
    analogWrite(LPWM, 0);
  } else if (speedValue < 0) {
    analogWrite(RPWM, 0);
    analogWrite(LPWM, pwm);
  } else {
    analogWrite(RPWM, 0);
    analogWrite(LPWM, 0);
  }
}

void stopMotorsNow() {
  currentL = 0;
  currentR = 0;
  analogWrite(ML_RPWM, 0);
  analogWrite(ML_LPWM, 0);
  analogWrite(MR_RPWM, 0);
  analogWrite(MR_LPWM, 0);
}

void updateRamp(int targetL, int targetR) {
  targetL = constrain(targetL, -SPEED_LIMIT, SPEED_LIMIT);
  targetR = constrain(targetR, -SPEED_LIMIT, SPEED_LIMIT);

  if (millis() - lastRampTime >= RAMP_INTERVAL) {
    // LEFT
    if (currentL < targetL) {
      if (targetL > 0) currentL += FWD_RAMP_STEP;
      else currentL += BRAKE_STEP;
      if (currentL > targetL) currentL = targetL;
    } else if (currentL > targetL) {
      if (targetL < 0) currentL -= REV_RAMP_STEP;
      else currentL -= BRAKE_STEP;
      if (currentL < targetL) currentL = targetL;
    }

    // RIGHT
    if (currentR < targetR) {
      if (targetR > 0) currentR += FWD_RAMP_STEP;
      else currentR += BRAKE_STEP;
      if (currentR > targetR) currentR = targetR;
    } else if (currentR > targetR) {
      if (targetR < 0) currentR -= REV_RAMP_STEP;
      else currentR -= BRAKE_STEP;
      if (currentR < targetR) currentR = targetR;
    }

    lastRampTime = millis();
  }

  driveMotor(currentL, ML_RPWM, ML_LPWM);
  driveMotor(currentR, MR_RPWM, MR_LPWM);
}

// ================= ULTRASONIC FUNCTIONS =================
void triggerUltrasonic(uint8_t trigPin) {
  mcp.digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  mcp.digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  mcp.digitalWrite(trigPin, LOW);
}

int readDistance(uint8_t trigPin, int echoPin) {
  triggerUltrasonic(trigPin);
  long duration = pulseIn(echoPin, HIGH, 20000);
  if (duration == 0) return 999;
  return duration * 0.034 / 2;
}

void updateUltrasonics() {
  distFront = readDistance(TRIG_FRONT, ECHO_FRONT);
  delayMicroseconds(200);

  distLeft = readDistance(TRIG_LEFT, ECHO_LEFT);
  delayMicroseconds(200);

  distRight = readDistance(TRIG_RIGHT, ECHO_RIGHT);
  delayMicroseconds(200);

  distBack = readDistance(TRIG_BACK, ECHO_BACK);
}

// ================= SETUP =================
void setup() {
  Serial.begin(115200);
  delay(1000);

  Wire.begin();
  Wire.setClock(100000);

  if (!mcp.begin_I2C(MCP_ADDR)) {
    Serial.println("MCP FAIL");
    while (1);
  }

  pca.begin();
  pca.setPWMFreq(50);

  setServoAngle(SERVO_FRONT_LEFT, frontLeftAngle);
  setServoAngle(SERVO_FRONT_RIGHT, frontRightAngle);
  setServoAngle(SERVO_BACK_LEFT, backLeftAngle);
  setServoAngle(SERVO_BACK_RIGHT, backRightAngle);

  mcp.pinMode(SW_FRONT, INPUT_PULLUP);

  mcp.pinMode(TRIG_FRONT, OUTPUT);
  mcp.pinMode(TRIG_LEFT, OUTPUT);
  mcp.pinMode(TRIG_RIGHT, OUTPUT);
  mcp.pinMode(TRIG_BACK, OUTPUT);

  mcp.digitalWrite(TRIG_FRONT, LOW);
  mcp.digitalWrite(TRIG_LEFT, LOW);
  mcp.digitalWrite(TRIG_RIGHT, LOW);
  mcp.digitalWrite(TRIG_BACK, LOW);

  pinMode(ECHO_FRONT, INPUT);
  pinMode(ECHO_LEFT, INPUT);
  pinMode(ECHO_RIGHT, INPUT);
  pinMode(ECHO_BACK, INPUT);

  pinMode(ML_RPWM, OUTPUT);
  pinMode(ML_LPWM, OUTPUT);
  pinMode(MR_RPWM, OUTPUT);
  pinMode(MR_LPWM, OUTPUT);

  pinMode(L_REN, OUTPUT);
  pinMode(L_LEN, OUTPUT);
  pinMode(R_REN, OUTPUT);
  pinMode(R_LEN, OUTPUT);

  digitalWrite(L_REN, HIGH);
  digitalWrite(L_LEN, HIGH);
  digitalWrite(R_REN, HIGH);
  digitalWrite(R_LEN, HIGH);

  stopMotorsNow();
  Serial.println("READY");

  naviSetup();
}

// ================= LOOP =================
void loop() {
  if (millis() - lastUltraRead > 70) {
    updateUltrasonics();
    lastUltraRead = millis();
  }

  if (millis() - lastServoMove > 15) {
    updateOneServo();
    lastServoMove = millis();
  }

  bool hitFront = (mcp.digitalRead(SW_FRONT) == LOW);

  int x = analogRead(joyX) - 512;
  int y = analogRead(joyY) - 512;

  if (abs(x) < deadZone) x = 0;
  if (abs(y) < deadZone) y = 0;

  int throttle = map(y, -512, 512, -SPEED_LIMIT, SPEED_LIMIT);
  int steering = map(x, -512, 512, -SPEED_LIMIT, SPEED_LIMIT);

  // Direction-aware blocking
  if (throttle > 0 && distFront < safeDistance) throttle = 0;
  if (throttle < 0 && distBack  < safeDistance) throttle = 0;

  if (steering < 0 && distLeft  < safeDistance) steering = 0;
  if (steering > 0 && distRight < safeDistance) steering = 0;

  int targetL = constrain(throttle + steering, -SPEED_LIMIT, SPEED_LIMIT);
  int targetR = constrain(throttle - steering, -SPEED_LIMIT, SPEED_LIMIT);

  bool stopNow = hitFront;

  if (stopNow) {
    stopMotorsNow();
  } else {
    updateRamp(targetL, targetR);
  }

  if (millis() - lastPrint > 150) {
    Serial.print("SW:");
    Serial.print(hitFront);
    Serial.print(" F:");
    Serial.print(distFront);
    Serial.print(" L:");
    Serial.print(distLeft);
    Serial.print(" R:");
    Serial.print(distRight);
    Serial.print(" B:");
    Serial.print(distBack);
    Serial.print(" T:");
    Serial.print(throttle);
    Serial.print(" S:");
    Serial.print(steering);
    Serial.print(" CL:");
    Serial.print(currentL);
    Serial.print(" CR:");
    Serial.println(currentR);
    lastPrint = millis();
  }

  naviLoop();
}
