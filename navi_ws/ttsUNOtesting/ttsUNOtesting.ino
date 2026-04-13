#//arduino-cli compile --fqbn arduino:renesas_uno:minima --upload -p /dev/ttyACM0  ~/navi_ws/ttsUNO
#include <Wire.h>
#include <Adafruit_MCP23X17.h>
#include <Adafruit_PWMServoDriver.h>

// =====================================================
// MCP23017 / PCA9685
// =====================================================
#define MCP_ADDR 0x27
#define PCA_ADDR 0x40

// =====================================================
// 2 FRONT ULTRASONIC SENSORS
// =====================================================
#define TRIG_FRONT_LEFT   0
#define TRIG_FRONT_RIGHT  1

#define ECHO_FRONT_LEFT   2
#define ECHO_FRONT_RIGHT  3

// =====================================================
// 2 FRONT LIMIT SWITCHES ON MCP
// =====================================================
#define LIMIT_FRONT_LEFT   8
#define LIMIT_FRONT_RIGHT  9

// =====================================================
// MOTOR DRIVER PINS
// =====================================================
#define ML_RPWM 13
#define ML_LPWM 10
#define MR_RPWM 5
#define MR_LPWM 6

#define L_REN 11
#define L_LEN 12
#define R_REN 7
#define R_LEN 8

// =====================================================
// JOYSTICK PINS
// =====================================================
#define joyX A0
#define joyY A1

// =====================================================
// FRONT SERVO CHANNELS
// =====================================================
#define SERVO_FRONT_LEFT_CH   0
#define SERVO_FRONT_RIGHT_CH  2

Adafruit_MCP23X17 mcp;
Adafruit_PWMServoDriver pca = Adafruit_PWMServoDriver(PCA_ADDR);

// =====================================================
// DRIVE SETTINGS
// =====================================================
const int deadZone = 40;
const int SPEED_LIMIT = 40;
const int PWM_MAX = 60;

const int RAMP_INTERVAL = 80;
const int FWD_RAMP_STEP = 1;
const int REV_RAMP_STEP = 1;
const int BRAKE_STEP    = 2;

const int immediateStopDistance = 20;  // cm
const int slowDownDistance      = 70;  // cm

// =====================================================
// SERVO SETTINGS
// =====================================================
#define SERVO_MIN 130
#define SERVO_MAX 500

int servoAngle = 90;
int servoStep = 2;

const int servoMinAngle = 45;
const int servoMaxAngle = 135;

// =====================================================
// STATE
// =====================================================
int currentL = 0;
int currentR = 0;

int distFrontLeft = 999;
int distFrontRight = 999;
int closestFront = 999;

unsigned long lastRead = 0;
unsigned long lastRampTime = 0;
unsigned long lastPrint = 0;
unsigned long lastServoMove = 0;

// =====================================================
// ULTRASONIC
// =====================================================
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
  distFrontLeft = readDistance(TRIG_FRONT_LEFT, ECHO_FRONT_LEFT);
  delayMicroseconds(500);
  distFrontRight = readDistance(TRIG_FRONT_RIGHT, ECHO_FRONT_RIGHT);

  closestFront = min(distFrontLeft, distFrontRight);
}

// =====================================================
// LIMIT SWITCHES
// INPUT_PULLUP => pressed = LOW, so invert
// =====================================================
bool isAnyLimitPressed() {
  bool leftPressed  = !mcp.digitalRead(LIMIT_FRONT_LEFT);
  bool rightPressed = !mcp.digitalRead(LIMIT_FRONT_RIGHT);
  return leftPressed || rightPressed;
}

// =====================================================
// SERVO
// =====================================================
int angleToPulse(int angle) {
  return map(angle, 0, 180, SERVO_MIN, SERVO_MAX);
}

void setFrontServosCenter() {
  int pulse = angleToPulse(90);
  pca.setPWM(SERVO_FRONT_LEFT_CH, 0, pulse);
  pca.setPWM(SERVO_FRONT_RIGHT_CH, 0, pulse);
}

void updateFrontServos() {
  servoAngle += servoStep;

  if (servoAngle >= servoMaxAngle || servoAngle <= servoMinAngle) {
    servoStep = -servoStep;
  }

  int leftPulse  = angleToPulse(servoAngle);
  int rightPulse = angleToPulse(180 - servoAngle);  // mirrored

  pca.setPWM(SERVO_FRONT_LEFT_CH, 0, leftPulse);
  pca.setPWM(SERVO_FRONT_RIGHT_CH, 0, rightPulse);
}

// =====================================================
// MOTOR
// Left motor forward  = ML_RPWM
// Right motor forward = MR_LPWM
// =====================================================
void driveLeftMotor(int speedValue) {
  int pwm = map(abs(speedValue), 0, SPEED_LIMIT, 0, PWM_MAX);
  pwm = constrain(pwm, 0, PWM_MAX);

  if (speedValue > 0) {
    analogWrite(ML_RPWM, pwm);
    analogWrite(ML_LPWM, 0);
  } else if (speedValue < 0) {
    analogWrite(ML_RPWM, 0);
    analogWrite(ML_LPWM, pwm);
  } else {
    analogWrite(ML_RPWM, 0);
    analogWrite(ML_LPWM, 0);
  }
}

void driveRightMotor(int speedValue) {
  int pwm = map(abs(speedValue), 0, SPEED_LIMIT, 0, PWM_MAX);
  pwm = constrain(pwm, 0, PWM_MAX);

  if (speedValue > 0) {
    analogWrite(MR_RPWM, 0);
    analogWrite(MR_LPWM, pwm);
  } else if (speedValue < 0) {
    analogWrite(MR_RPWM, pwm);
    analogWrite(MR_LPWM, 0);
  } else {
    analogWrite(MR_RPWM, 0);
    analogWrite(MR_LPWM, 0);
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
    if (currentL < targetL) {
      if (targetL > 0) currentL += FWD_RAMP_STEP;
      else currentL += BRAKE_STEP;
      if (currentL > targetL) currentL = targetL;
    } else if (currentL > targetL) {
      if (targetL < 0) currentL -= REV_RAMP_STEP;
      else currentL -= BRAKE_STEP;
      if (currentL < targetL) currentL = targetL;
    }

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

  driveLeftMotor(currentL);
  driveRightMotor(currentR);
}

// =====================================================
// SPEED SCALING
// >70 cm      = full joystick command
// 20..70 cm   = scale speed down gradually
// <20 cm      = immediate stop
// =====================================================
int applyDistanceSlowdown(int cmd, int distanceCm) {
  if (distanceCm >= slowDownDistance) return cmd;
  if (distanceCm <= immediateStopDistance) return 0;

  long scaled = map(distanceCm,
                    immediateStopDistance,
                    slowDownDistance,
                    0,
                    abs(cmd));

  return (cmd < 0) ? -scaled : scaled;
}

// =====================================================
// SETUP
// =====================================================
void setup() {
  Serial.begin(115200);
  delay(1000);

  Wire.begin();

  if (!mcp.begin_I2C(MCP_ADDR)) {
    Serial.println("MCP FAIL");
    while (1);
  }

  pca.begin();
  pca.setPWMFreq(50);
  delay(300);

  // Ultrasonic
  mcp.pinMode(TRIG_FRONT_LEFT, OUTPUT);
  mcp.pinMode(TRIG_FRONT_RIGHT, OUTPUT);
  mcp.digitalWrite(TRIG_FRONT_LEFT, LOW);
  mcp.digitalWrite(TRIG_FRONT_RIGHT, LOW);

  pinMode(ECHO_FRONT_LEFT, INPUT);
  pinMode(ECHO_FRONT_RIGHT, INPUT);

  // Limit switches
  mcp.pinMode(LIMIT_FRONT_LEFT, INPUT_PULLUP);
  mcp.pinMode(LIMIT_FRONT_RIGHT, INPUT_PULLUP);

  // Motors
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
  setFrontServosCenter();

  Serial.println("MOTOR + ULTRASONIC + JOYSTICK + LIMIT + SERVO TEST READY");
}

// =====================================================
// LOOP
// =====================================================
void loop() {
  // Read ultrasonic sensors
  if (millis() - lastRead > 100) {
    updateUltrasonics();
    lastRead = millis();
  }

  // Read limit switches
  bool limitPressed = isAnyLimitPressed();

  // Read joystick
  int rawX = analogRead(joyX) - 512;
  int rawY = analogRead(joyY) - 512;

  if (abs(rawX) < deadZone) rawX = 0;
  if (abs(rawY) < deadZone) rawY = 0;

  // Your working joystick mapping
  int throttle = map(rawX, -512, 512, -SPEED_LIMIT, SPEED_LIMIT);
  int steering = map(rawY, -512, 512, SPEED_LIMIT, -SPEED_LIMIT);

  bool shouldScan = (throttle != 0 || steering != 0);

  // Servo scan only when moving and limit switch is not pressed
  if (shouldScan && !limitPressed) {
    if (millis() - lastServoMove > 30) {
      updateFrontServos();
      lastServoMove = millis();
    }
  }

  // Immediate stop if any limit switch is pressed
  if (limitPressed) {
    stopMotorsNow();
  }
  // Immediate stop if obstacle is too close
  else if (closestFront < immediateStopDistance) {
    stopMotorsNow();
  }
  else {
    // Gradual slowdown between 20 cm and 70 cm
    int slowedThrottle = applyDistanceSlowdown(throttle, closestFront);
    int slowedSteering = applyDistanceSlowdown(steering, closestFront);

    int targetL = constrain(slowedThrottle + slowedSteering, -SPEED_LIMIT, SPEED_LIMIT);
    int targetR = constrain(slowedThrottle - slowedSteering, -SPEED_LIMIT, SPEED_LIMIT);

    updateRamp(targetL, targetR);
  }

  // Debug
  if (millis() - lastPrint > 200) {
    Serial.print("US_L:");
    Serial.print(distFrontLeft);
    Serial.print(" US_R:");
    Serial.print(distFrontRight);
    Serial.print(" MIN:");
    Serial.print(closestFront);

    Serial.print(" LIMIT:");
    Serial.print(limitPressed ? "PRESSED" : "RELEASED");

    Serial.print(" TH:");
    Serial.print(throttle);
    Serial.print(" ST:");
    Serial.print(steering);

    Serial.print(" Servo:");
    Serial.print(servoAngle);

    Serial.print(" CL:");
    Serial.print(currentL);
    Serial.print(" CR:");
    Serial.println(currentR);

    lastPrint = millis();
  }
}