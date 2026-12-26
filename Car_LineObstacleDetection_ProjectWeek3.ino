/*
  Project Week 3, Task 3:  Obstacle Detection with Autonomous Response
  Arduino Uno + HC-SR04
  Stops when an obstacle is in front (LCD shows STOPPED) and drives on
  when the path is clear (LCD shows RESUMED).
  Contains rotary encoder and line following code, but car only moves straight (no line following)

  Ultrasonic (HC-SR04): 1 -> TRIG, 2 -> ECHO 
*/

#include <LiquidCrystal.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// ---------- Motor driver pins ----------
const int ENA = 3;
const int IN1 = A2;
const int IN2 = A3;
const int ENB = 11;
const int IN3 = A4;
const int IN4 = A1;

// ---------- Light sensors ----------
const int SENSOR_L = 12;
const int SENSOR_R = 13;
const bool BLACK_IS_HIGH_L = false;
const bool BLACK_IS_HIGH_R = false;

// ---------- Ultrasonic sensor (HC-SR04) ----------
const int TRIG_PIN = 1;
const int ECHO_PIN = 2;                      // D1
const int OBSTACLE_CM = 20;                  // stop when something is closer than this
const int CLEAR_MARGIN_CM = 3;               // must be this much further than OBSTACLE_CM to resume
const unsigned long PING_INTERVAL_MS = 60;   // time between distance checks
const unsigned long ECHO_TIMEOUT_US = 6000;  // about 100 cm; no echo = nothing in range
const int OBSTACLE_HITS = 2;                 // consecutive close readings needed to stop
const int CLEAR_HITS = 3;                    // consecutive clear readings needed to resume
const int RESUME_KICK_SPEED = 140;           // brief boost to get moving again from a standstill
const unsigned long RESUME_KICK_MS = 80;
const unsigned long RESUME_GRACE_MS = 300;   // ignore the sensor briefly after resuming
const unsigned long RESUME_MSG_MS = 800;     // how long RESUMED stays on the screen
const float SPEED_OF_SOUND_CM_PER_US = 0.0343f;   // 343 m/s at about 20 C

// ---------- Encoders (LM393) ----------
const int ENC_L_PIN = A0;
const int ENC_R_PIN = A5;
const int   SLOTS_PER_REV = 20;
const float WHEEL_CIRCUMFERENCE_CM = 20.42f;
const float DIST_CALIBRATION = 0.85f;
const unsigned long DEBOUNCE_US = 2000;

// ---------- Speeds (0-255) ----------
const int RUN_SPEED      = 75;   // steady approach speed for sharp 90° corners
const int TURN_FORWARD   = 90;   // enough torque to overcome 4WD skid-steer friction
const int TURN_BACKWARD  = 200;  // slightly higher reverse to keep pivot tight

// ---------- Turn settings ----------
const float MIN_TURN_PULSES          = 2.0f;  // tiny minimum to ignore sensor flicker (NOT a forced 90° spin)
const unsigned long ON_CONFIRM_MS    = 20;    // both sensors white this long ends the turn
const unsigned long TURN_BRAKE_MS    = 25;    // brief brake after turn to kill rotational momentum
const unsigned long TURN_TIMEOUT_MS  = 1500;  // safety stop if line is completely lost

// ---------- Timing ----------
const int START_DELAY_S = 3;
const unsigned long STOP_CONFIRM_MS  = 100;   // both sensors black this long = real finish line

// ---------- Encoder counts ----------
volatile unsigned long leftPulses = 0;
volatile unsigned long rightPulses = 0;
volatile unsigned long lastLeftUs = 0;
volatile unsigned long lastRightUs = 0;

// ---------- Car Brake ----------
const unsigned long BRAKE_MS         = 100;
const unsigned long REVERSE_PULSE_MS = 30;
const int           REVERSE_PULSE_SPEED = 150;

void leftISR() {
  unsigned long now = micros();
  if (now - lastLeftUs > DEBOUNCE_US) {
    leftPulses++;
    lastLeftUs = now;
  }
}

ISR(PCINT1_vect) {
  if (PINC & (1 << 5)) {
    unsigned long now = micros();
    if (now - lastRightUs > DEBOUNCE_US) {
      rightPulses++;
      lastRightUs = now;
    }
  }
}

// ---------- State ----------
enum Mode { FORWARD, TURNING };
Mode mode = FORWARD;
int turnDir = 0;  // -1 = spinning left, 1 = spinning right

bool running = false;
unsigned long runStart = 0, elapsedMs = 0, lastDisplay = 0;
unsigned long bothBlackSince = 0, whiteSince = 0, turnStartMs = 0;
float turnStartAvg = 0;
float spinPulses = 0;
unsigned long resultMs = 0;
float resultDist = 0;

// Obstacle state
unsigned long lastPing = 0;
unsigned long pausedTotal = 0;          // time spent stopped for obstacles (not counted in run time)
unsigned long ignoreObstacleUntil = 0;
unsigned long resumeMsgUntil = 0;
int nearCount = 0;

int prevL = 0, prevR = 0;

float avgPulses() {
  noInterrupts();
  unsigned long lp = leftPulses, rp = rightPulses;
  interrupts();
  return (lp + rp) / 2.0f;
}

float distanceCm() {
  float a = avgPulses();
  float spin = spinPulses;
  if (mode == TURNING) spin += a - turnStartAvg;
  return ((a - spin) / SLOTS_PER_REV) * WHEEL_CIRCUMFERENCE_CM * DIST_CALIBRATION;
}

bool seesBlack(int pin, bool blackIsHigh) {
  bool high = (digitalRead(pin) == HIGH);
  return blackIsHigh ? high : !high;
}

// ---------- Ultrasonic ----------
// One raw ping: distance in cm, or -1 if no echo
//TRIG_PIN = 1, ECHO_PIN = 2
long pingOnce() {
  digitalWrite(TRIG_PIN, LOW);        
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long us = pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT_US);
  if (us == 0) return -1;

  // d = v * t / 2  (divide by 2 because the echo time is the round trip)
  float distanceCm = SPEED_OF_SOUND_CM_PER_US * us / 2.0f;
  return (long)(distanceCm + 0.5f);   // round to the nearest cm
}

// Median of 3 pings, so one bad reading can't stop the car or block it from resuming
long readObstacleCm() {
  long a = pingOnce(); delay(5);
  long b = pingOnce(); delay(5);
  long c = pingOnce();
  if (a < 0) a = 999;       // treat "no echo" as far away so it sorts last
  if (b < 0) b = 999;
  if (c < 0) c = 999;
  long m = max(min(a, b), min(max(a, b), c));
  return (m == 999) ? -1 : m;
}

void setup() {
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(SENSOR_L, INPUT);
  pinMode(SENSOR_R, INPUT);
  pinMode(ENC_L_PIN, INPUT);
  pinMode(ENC_R_PIN, INPUT);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  attachInterrupt(digitalPinToInterrupt(ENC_L_PIN), leftISR, RISING);
  PCICR  |= (1 << PCIE1);
  PCMSK1 |= (1 << PCINT13);

  stopCar();
  lcd.begin(16, 2);
  lcd.print("Line Follower");

  for (int s = START_DELAY_S; s > 0; s--) {
    lcd.setCursor(0, 1);
    lcd.print("Starting in ");
    lcd.print(s);
    lcd.print("s ");
    delay(1000);
  }

  noInterrupts(); leftPulses = 0; rightPulses = 0; interrupts();
  lcd.clear();
  runStart = millis();
  running = true;
}

void loop() {
  if (!running) return;

  elapsedMs = millis() - runStart - pausedTotal;

  bool blackL = seesBlack(SENSOR_L, BLACK_IS_HIGH_L);
  bool blackR = seesBlack(SENSOR_R, BLACK_IS_HIGH_R);

  // ---------- Debounced finish line: both sensors on black for STOP_CONFIRM_MS ----------
  if (blackL && blackR) {
    if (bothBlackSince == 0) {
      bothBlackSince = millis();
      resultMs = elapsedMs;
      resultDist = distanceCm();
    } else if (millis() - bothBlackSince >= STOP_CONFIRM_MS) {
      finishRun();
      return;
    }
  } else {
    bothBlackSince = 0;
  }

  // ---------- Obstacle check (only while driving straight) ----------
  if (mode == FORWARD && millis() >= ignoreObstacleUntil && millis() - lastPing >= PING_INTERVAL_MS) {
    lastPing = millis();
    long d = readObstacleCm();
    if (d > 0 && d <= OBSTACLE_CM) nearCount++;
    else                           nearCount = 0;

    if (nearCount >= OBSTACLE_HITS) {  //OBSTACLE_HITS = 2
      nearCount = 0;
      handleObstacle(d);
      return;
    }
  }

  // ---------- Driving straight ----------
  if (mode == FORWARD) {
    if (blackL && !blackR) {
      startTurn(-1);
    } else if (blackR && !blackL) {
      startTurn(1);
    } else {
      setMotors(RUN_SPEED, RUN_SPEED);
    }
  }

  // ---------- Reactive pivot turn ----------
  if (mode == TURNING) {
    if (millis() - turnStartMs >= TURN_TIMEOUT_MS) {
      finishRun();
      return;
    }

    float turned = avgPulses() - turnStartAvg;
    bool clearedMin = (turned >= MIN_TURN_PULSES);

    // Exit turn once the line is back between both sensors
    if (clearedMin && !blackL && !blackR) {
      if (whiteSince == 0) whiteSince = millis();
      if (millis() - whiteSince >= ON_CONFIRM_MS) {
        endTurn();
      }
    } else {
      whiteSince = 0;
    }

    if (mode == TURNING) spin(turnDir);
  }

  // ---------- Display (the RESUMED message stays up first) ----------
  if (resumeMsgUntil != 0 && millis() >= resumeMsgUntil) {
    resumeMsgUntil = 0;
    lcd.clear();
    lastDisplay = 0;
  }
  if (resumeMsgUntil == 0 && millis() - lastDisplay >= 200) {
    lastDisplay = millis();
    lcd.setCursor(0, 0);
    lcd.print("Dist:");
    lcd.print(distanceCm(), 1);
    lcd.print("cm   ");
    lcd.setCursor(0, 1);
    lcd.print("Time:");
    lcd.print(elapsedMs / 1000.0, 1);
    lcd.print("s   ");
  }
}

// Stop, show STOPPED, wait until the path is clear, show RESUMED, then carry on
void handleObstacle(long firstReading) {
  unsigned long pauseStart = millis();

  holdBrake();
  lcd.clear();
  lcd.print("STOPPED");
  lcd.setCursor(0, 1);
  lcd.print("Ahead: ");
  lcd.print(firstReading);
  lcd.print(" cm   ");

  int clearCount = 0;
  while (clearCount < CLEAR_HITS) {
    long d = readObstacleCm();

    lcd.setCursor(0, 1);
    lcd.print("Ahead: ");
    if (d < 0) lcd.print("--");
    else       lcd.print(d);
    lcd.print(" cm   ");

    if (d < 0 || d > OBSTACLE_CM + CLEAR_MARGIN_CM) clearCount++;
    else                                            clearCount = 0;

    delay(PING_INTERVAL_MS);
  }

  pausedTotal += millis() - pauseStart;   // waiting time is not counted in the run time
  bothBlackSince = 0;
  nearCount = 0;

  lcd.clear();
  lcd.print("RESUMED");
  lcd.setCursor(0, 1);
  lcd.print("Path is clear");
  resumeMsgUntil = millis() + RESUME_MSG_MS;

  // Boost to get moving again, then ignore the sensor briefly so a borderline reading can't re-stop it
  prevL = 0;
  prevR = 0;
  setMotors(RESUME_KICK_SPEED, RESUME_KICK_SPEED);
  delay(RESUME_KICK_MS);
  setMotors(RUN_SPEED, RUN_SPEED);
  ignoreObstacleUntil = millis() + RESUME_GRACE_MS;
  lastPing = millis();
}

void startTurn(int dir) {
  mode = TURNING;
  turnDir = dir;
  turnStartMs = millis();
  turnStartAvg = avgPulses();
  whiteSince = 0;
  resultMs = elapsedMs;
  resultDist = distanceCm();
  spin(turnDir);
}

void endTurn() {
  // Brief active brake to kill spin inertia so it doesn't overshoot into the opposite sensor
  digitalWrite(IN1, HIGH); digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, HIGH);
  analogWrite(ENA, 255);
  analogWrite(ENB, 255);
  delay(TURN_BRAKE_MS);

  spinPulses += avgPulses() - turnStartAvg;
  mode = FORWARD;
  whiteSince = 0;
  prevL = 0;
  prevR = 0;
  setMotors(RUN_SPEED, RUN_SPEED);
}

void spin(int dir) {
  if (dir < 0) setMotors(-TURN_BACKWARD, TURN_FORWARD);
  else         setMotors(TURN_FORWARD, -TURN_BACKWARD);
}

void finishRun() {
  brakeCar();
  running = false;
  lcd.clear();
  lcd.print("Dist:");
  lcd.print(resultDist, 1);
  lcd.print("cm");
  lcd.setCursor(0, 1);
  lcd.print("Time:");
  lcd.print(resultMs / 1000.0, 1);
  lcd.print("s");
}

void setMotors(int leftSpeed, int rightSpeed) {
  if ((leftSpeed < 0 && prevL > 0) || (leftSpeed > 0 && prevL < 0) ||
      (rightSpeed < 0 && prevR > 0) || (rightSpeed > 0 && prevR < 0)) {
    analogWrite(ENA, 0);
    analogWrite(ENB, 0);
    delay(5);
  }
  prevL = leftSpeed;
  prevR = rightSpeed;

  if (leftSpeed >= 0) { digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW); }
  else                { digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH); }

  if (rightSpeed >= 0) { digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH); }
  else                 { digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW); }

  analogWrite(ENA, abs(leftSpeed));
  analogWrite(ENB, abs(rightSpeed));
}

// Simple brake used for obstacles: short-circuit the motors, then release
void holdBrake() {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, HIGH);
  analogWrite(ENA, 255);
  analogWrite(ENB, 255);
  delay(BRAKE_MS);
  stopCar();
  prevL = 0;
  prevR = 0;
}

void brakeCar() {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, HIGH);
  analogWrite(ENA, 255);
  analogWrite(ENB, 255);
  delay(BRAKE_MS);

  if (REVERSE_PULSE_MS > 0) {
    digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH);
    digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
    analogWrite(ENA, REVERSE_PULSE_SPEED);
    analogWrite(ENB, REVERSE_PULSE_SPEED);
    delay(REVERSE_PULSE_MS);
  }

  stopCar();
  prevL = 0;
  prevR = 0;
}

void stopCar() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}