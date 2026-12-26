//Project Week 3: Task 1 Line following with timed stop & LCD display
//Distance stopped: 160 cm, time stopped: 3s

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

// ---------- Encoders (LM393) ----------
const int ENC_L_PIN = 2;
const int ENC_R_PIN = A5;
const int   SLOTS_PER_REV = 20;
const float WHEEL_CIRCUMFERENCE_CM = 20.42f;
const float DIST_CALIBRATION = 0.85f;
const unsigned long DEBOUNCE_US = 2000;

// ---------- Pause at a set distance ----------
const float PAUSE_AT_CM = 160.0f;            // stop when the distance reaches this
const unsigned long PAUSE_MS = 3000;         // how long to stay stopped
const bool COUNT_PAUSE_IN_TIME = true;       // false = the pause is not added to the run time

// ---------- Speeds (0-255) ----------
const int RUN_SPEED      = 72;   // steady approach speed for sharp 90° corners
const int TURN_FORWARD   = 90;   // enough torque to overcome 4WD skid-steer friction
const int TURN_BACKWARD  = 200;   // slightly higher reverse to keep pivot tight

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

//Veroboard
void leftISR() {
  unsigned long now = micros();
  if (now - lastLeftUs > DEBOUNCE_US) {
    leftPulses++;
    lastLeftUs = now;
  }
}

//KY-033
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

bool pauseDone = false;           // the 160 cm pause only happens once
unsigned long pausedTotal = 0;    // pause time excluded from the run time (if enabled)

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

void setup() {
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(SENSOR_L, INPUT);
  pinMode(SENSOR_R, INPUT);
  pinMode(ENC_L_PIN, INPUT);
  pinMode(ENC_R_PIN, INPUT);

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

  // ---------- One-time pause at 160 cm (only while driving straight) ----------
  if (mode == FORWARD && !pauseDone && distanceCm() >= PAUSE_AT_CM) {
    pauseAtDistance();
    return;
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

  if (millis() - lastDisplay >= 200) {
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

// Brake, stay stopped for PAUSE_MS with a countdown, then carry on
void pauseAtDistance() {
  unsigned long pauseStart = millis();
  pauseDone = true;

  brakeCar();
  lcd.clear();
  lcd.print("Dist:");
  lcd.print(distanceCm(), 1);
  lcd.print("cm");

  unsigned long t0 = millis();
  int lastShown = -1;
  while (millis() - t0 < PAUSE_MS) {
    int secsLeft = (PAUSE_MS - (millis() - t0)) / 1000 + 1;
    if (secsLeft != lastShown) {
      lastShown = secsLeft;
      lcd.setCursor(0, 1);
      lcd.print("Paused ");
      lcd.print(secsLeft);
      lcd.print("s   ");
    }
  }

  if (!COUNT_PAUSE_IN_TIME) pausedTotal += millis() - pauseStart;

  bothBlackSince = 0;
  whiteSince = 0;
  lastDisplay = 0;
  lcd.clear();
  setMotors(RUN_SPEED, RUN_SPEED);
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