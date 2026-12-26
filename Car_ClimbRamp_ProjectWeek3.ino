/*
  Project Week 3, Task 2: Orientation Sensing with Ramp Navigation & LCD display
  Arduino Uno + MPU-6050
  Drives forward with extra power on a slope. When the car reaches level
  ground at the top of the ramp (angle back to about 0), it stops for 4 s,
  spins 360 degrees (measured with the gyro), then stays stopped.
  The LCD shows the car's live angle and the measured angle of the ramp.
  Light sensors and encoders are not used.

  MPU6050: SDA -> A4, SCL -> A5, VCC -> 5V, GND -> GND, AD0 -> GND
  Mount it flat on the chassis, X axis pointing forward, Z pointing up.
  Motor pin change: IN3 on D2 (A4 is the I2C data line).
*/

#include <LiquidCrystal.h>
#include <Wire.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// ---------- Motor driver pins ----------
const int ENA = 3;
const int IN1 = A2;
const int IN2 = A3;
const int ENB = 11;
const int IN3 = 2;
const int IN4 = A1;

// ---------- MPU6050 ----------
const uint8_t MPU_ADDR = 0x68;
const float GYRO_LSB   = 65.5f;     // gyro range is set to +-500 deg/s
const float PITCH_SIGN = -1.0f;      // set to -1.0f if the angle goes negative when the nose points up

// ---------- Driving and ramp climbing ----------
const int   FLAT_SPEED     = 110;   // speed on level ground (also the run-up before the ramp)
const float RAMP_START_DEG = 12.0f;  // above this angle the car adds power
const float BOOST_PER_DEG  = 8.0f;  // extra PWM per degree above RAMP_START_DEG
const int   MAX_BOOST      = 130;   // upper limit on the extra PWM (FLAT_SPEED + MAX_BOOST must be <= 255)

// ---------- Detecting the top of the ramp ----------
const float LEVEL_DEG                = 6.0f;    // |angle| below this counts as level ground
const unsigned long CLIMB_CONFIRM_MS = 250;     // steeper than RAMP_START_DEG this long = the climb has started
const unsigned long MIN_CLIMB_MS     = 800;     // must have been climbing this long before "level" counts as the top
const unsigned long LEVEL_CONFIRM_MS = 300;     // level this long after climbing = reached the top
const unsigned long RUN_TIMEOUT_MS   = 30000;   // safety: stop after this long whatever happens

// ---------- Top-of-ramp sequence ----------
const unsigned long TOP_PAUSE_MS     = 4000;    // stop for 4 seconds
const float SPIN_TARGET_DEG          = 360.0f;
const float SPIN_COAST_DEG           = 10.0f;   // stop this many degrees early, the car coasts the rest
const int   SPIN_SPEED               = 160;     // PWM used for the spin
const unsigned long SPIN_TIMEOUT_MS  = 6000;    // safety: give up on the spin after this long
const unsigned long BRAKE_MS         = 150;

// ---------- Timing ----------
const int START_DELAY_S = 3;                    // keep the car still and level during this countdown

// ---------- State ----------
enum RampState { BEFORE_RAMP, CLIMBING };
RampState rampState = BEFORE_RAMP;

bool running = false;
bool mpuOK = false;
unsigned long runStart = 0, lastDisplay = 0;
unsigned long steepSince = 0, levelSince = 0, climbStartMs = 0;

float pitchDeg = 0;          // nose up = positive, relative to the level start position
float pitchOffset = 0;       // accelerometer pitch measured while level
float gyroYBias = 0;         // gyro Y reading while still
float gyroZBias = 0;         // gyro Z reading while still
unsigned long lastImuUs = 0;
int currentSpd = 0;

// Ramp angle measurement
float rampAngleSum = 0;          // running total of the angle while climbing
unsigned long rampAngleCount = 0;
float rampAngleDeg = 0;          // average angle of the ramp while climbing
float maxAngleDeg = 0;           // steepest angle reached

// ---------- MPU6050 ----------
int16_t read16() {
  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();
  return (int16_t)(((uint16_t)hi << 8) | lo);
}

// Reads accelerometer X/Y/Z and gyro Y/Z. Returns false if the sensor doesn't answer.
bool readMPU(int16_t &ax, int16_t &ay, int16_t &az, int16_t &gy, int16_t &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, 14, (int)true) != 14) return false;

  ax = read16();
  ay = read16();
  az = read16();
  read16();            // temperature (unused)
  read16();            // gyro X (unused)
  gy = read16();
  gz = read16();
  return true;
}

float accelPitchDeg(int16_t ax, int16_t ay, int16_t az) {
  float rest = sqrt((float)ay * ay + (float)az * az);
  return PITCH_SIGN * atan2((float)ax, rest) * 57.2958f;
}

// Collect readings while the car is still and level (used during the countdown)
float accelSum = 0, gySum = 0, gzSum = 0;
int samples = 0;

void sampleFor(unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    int16_t ax, ay, az, gy, gz;
    if (readMPU(ax, ay, az, gy, gz)) {
      accelSum += accelPitchDeg(ax, ay, az);
      gySum += gy;
      gzSum += gz;
      samples++;
    }
    delay(5);
  }
}

// Complementary filter: gyro for fast changes, accelerometer to stop drift
void updatePitch() {
  int16_t ax, ay, az, gy, gz;
  if (!readMPU(ax, ay, az, gy, gz)) return;

  unsigned long now = micros();
  float dt = (now - lastImuUs) / 1000000.0f;
  lastImuUs = now;
  if (dt <= 0 || dt > 0.2f) return;          // skip a bad first or stale sample

  float rate = PITCH_SIGN * -(gy - gyroYBias) / GYRO_LSB;    // degrees per second, nose up = positive
  float accelAngle = accelPitchDeg(ax, ay, az) - pitchOffset;
  pitchDeg = 0.98f * (pitchDeg + rate * dt) + 0.02f * accelAngle;
}

// Motor speed for the current slope
// RAMP_START_DEG = 12, BOOST_PER_DEG =8
int currentSpeed() {
  if (pitchDeg > RAMP_START_DEG) {      
    int boost = (int)((pitchDeg - RAMP_START_DEG) * BOOST_PER_DEG);
    return FLAT_SPEED + min(boost, MAX_BOOST);
  }
  return FLAT_SPEED;
}

// True once the car has climbed the ramp and the angle is back to level
bool reachedTop() {
  if (rampState == BEFORE_RAMP) {
    if (pitchDeg > RAMP_START_DEG) {
      if (steepSince == 0) steepSince = millis();
      if (millis() - steepSince >= CLIMB_CONFIRM_MS) {
        rampState = CLIMBING;
        climbStartMs = millis();
        levelSince = 0;
      }
    } else {
      steepSince = 0;
    }
    return false;
  }

  // CLIMBING: wait for level ground after a real climb
  if (fabs(pitchDeg) < LEVEL_DEG && millis() - climbStartMs >= MIN_CLIMB_MS) {
    if (levelSince == 0) levelSince = millis();
    if (millis() - levelSince >= LEVEL_CONFIRM_MS) return true;
  } else {
    levelSince = 0;
  }
  return false;
}

// ---------- LCD helper ----------
void showAngle() {
  lcd.setCursor(0, 0);
  lcd.print("Angle:");
  lcd.print(pitchDeg, 1);
  lcd.print(" deg   ");
}

// Stop for 4 s, then spin 360 degrees measured with the gyro
void topSequence() {
  brakeCar();
  lcd.clear();

  // 1) Wait at the top. The ramp angle and the current angle are shown.
  unsigned long t0 = millis();
  while (millis() - t0 < TOP_PAUSE_MS) {
    updatePitch();
    if (millis() - lastDisplay >= 200) {
      lastDisplay = millis();
      int secsLeft = (TOP_PAUSE_MS - (millis() - t0)) / 1000 + 1;
      lcd.setCursor(0, 0);
      lcd.print("Ramp:");
      lcd.print(rampAngleDeg, 1);
      lcd.print(" deg   ");
      lcd.setCursor(0, 1);
      lcd.print("Now:");
      lcd.print((int)pitchDeg);
      lcd.print(" Wait ");
      lcd.print(secsLeft);
      lcd.print("s ");
    }
  }

  // 2) Spin 360 degrees. The rotation so far is shown on the LCD.
  lcd.clear();
  lcd.print("Spinning 360");
  float yaw = 0;
  unsigned long spinStart = millis();
  unsigned long lastSpinLcd = 0;
  lastImuUs = micros();
  driveSpin();

  while (fabs(yaw) < SPIN_TARGET_DEG - SPIN_COAST_DEG && millis() - spinStart < SPIN_TIMEOUT_MS) {
    int16_t ax, ay, az, gy, gz;
    if (readMPU(ax, ay, az, gy, gz)) {
      unsigned long now = micros();
      float dt = (now - lastImuUs) / 1000000.0f;
      lastImuUs = now;
      if (dt > 0 && dt < 0.2f) 
      yaw += (gz - gyroZBias) / GYRO_LSB * dt;
    }
    if (millis() - lastSpinLcd >= 150) {
      lastSpinLcd = millis();
      lcd.setCursor(0, 1);
      lcd.print("Turned: ");
      lcd.print((int)fabs(yaw));
      lcd.print(" deg  ");
    }
  }

  brakeCar();
}

void setup() {
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  stopCar();

  lcd.begin(16, 2);
  lcd.print("Ramp Climber");

  // MPU6050: wake it up, set the filter and the gyro range
  Wire.begin();
  Wire.setClock(400000);
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B); Wire.write(0x00);          // wake up
  mpuOK = (Wire.endTransmission() == 0);
  if (mpuOK) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x1A); Wire.write(0x03);        // low-pass filter about 44 Hz
    Wire.endTransmission();
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x1B); Wire.write(0x08);        // gyro range +-500 deg/s (fast spins won't saturate)
    Wire.endTransmission();
  }

  if (!mpuOK) {                                // without the tilt sensor the car stays stopped
    lcd.setCursor(0, 1);
    lcd.print("MPU6050 missing!");
    while (true) { }
  }

  // Countdown. Keep the car still and level: the tilt sensor is calibrated now.
  for (int s = START_DELAY_S; s > 0; s--) {
    lcd.setCursor(0, 1);
    lcd.print("Starting in ");
    lcd.print(s);
    lcd.print("s ");
    sampleFor(1000);
  }

  if (samples > 0) {
    pitchOffset = accelSum / samples;
    gyroYBias = gySum / samples;
    gyroZBias = gzSum / samples;
  }
  pitchDeg = 0;
  lastImuUs = micros();

  lcd.clear();
  runStart = millis();
  running = true;
}

void loop() {
  if (!running) return;

  updatePitch();

  // Measure the ramp's slope: average angle while climbing, plus the steepest angle
  if (rampState == CLIMBING && pitchDeg > RAMP_START_DEG) {
    rampAngleSum += pitchDeg;
    rampAngleCount++;
    rampAngleDeg = rampAngleSum / rampAngleCount;
    if (pitchDeg > maxAngleDeg) maxAngleDeg = pitchDeg;
  }

  if (millis() - runStart >= RUN_TIMEOUT_MS) {      // safety stop
    brakeCar();
    running = false;
    lcd.clear();
    lcd.print("Timeout!");
    lcd.setCursor(0, 1);
    lcd.print("Angle:");
    lcd.print(pitchDeg, 1);
    return;
  }

  if (reachedTop()) {
    topSequence();
    running = false;
    lcd.clear();
    lcd.print("Ramp:");
    lcd.print(rampAngleDeg, 1);
    lcd.print(" deg");
    lcd.setCursor(0, 1);
    lcd.print("Max:");
    lcd.print(maxAngleDeg, 1);
    lcd.print(" deg");
    return;
  }

  currentSpd = currentSpeed();
  driveForward(currentSpd);

  if (millis() - lastDisplay >= 200) {
    lastDisplay = millis();
    showAngle();
    lcd.setCursor(0, 1);
    lcd.print("Spd:");
    lcd.print(currentSpd);
    lcd.print(" Ramp:");
    lcd.print((int)rampAngleDeg);
    lcd.print(" ");
  }
}

// ---------- Motors ----------
void driveForward(int speed) {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);   // left side forward
  digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH);  // right side forward
  analogWrite(ENA, speed);
  analogWrite(ENB, speed);
}

// Spin clockwise: left side forward, right side backward
void driveSpin() {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
  analogWrite(ENA, SPIN_SPEED);
  analogWrite(ENB, SPIN_SPEED);
}

// Short-circuit brake (no reverse kick, so the car doesn't roll back down the ramp)
void brakeCar() {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, HIGH);
  analogWrite(ENA, 255);
  analogWrite(ENB, 255);
  delay(BRAKE_MS);
  stopCar();
}

void stopCar() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}