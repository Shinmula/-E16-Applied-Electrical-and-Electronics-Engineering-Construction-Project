/*THIS IS THE DEFINITIVE CODE FOR WEEK 1
  4WD Car + LCD Keypad Shield (Arduino Uno R3)
  Starts automatically after a short delay, drives forward for 10 s
  with a live countdown on the LCD, then stops.

  Motor driver (L298N) wiring:
    D3  -> ENA (left speed, PWM)
    A2  -> IN1
    D12 -> IN2
    D11 -> ENB (right speed, PWM)
    D13 -> IN3
    A1  -> IN4
    GND -> L298N GND (shared with motor battery ground)
*/

#include <LiquidCrystal.h>

// LCD keypad shield pins: RS, EN, D4, D5, D6, D7
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// Motor driver pins
const int ENA = 3;
const int IN1 = A2;
const int IN2 = A3;
const int ENB = 11;
const int IN3 = A4;
const int IN4 = A1;

const int MOTOR_SPEED = 120;                // 0-255
const float LEFT_TRIM = 1.0;
const int START_DELAY_S = 3;               // seconds to wait after power-up before moving
const unsigned long RUN_TIME_MS = 10000;   // 10 seconds

void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  stopCar();

  lcd.begin(16, 2);
  lcd.print("4WD Start Drive");

  // Countdown, then start automatically
  for (int s = START_DELAY_S; s > 0; s--) {
    lcd.setCursor(0, 1);
    lcd.print("Starting in ");
    lcd.print(s);
    lcd.print("s ");
    delay(1000);
  }

  runForTenSeconds();

  lcd.clear();
  lcd.print("Done! Stopped");
}

void loop() {
  // Runs once after power-up. Press RESET (or switch off and on) to run again.
}

//function for moving the car
void runForTenSeconds() {
  lcd.clear();
  lcd.print("Driving...");

  moveForwardLeft(MOTOR_SPEED * LEFT_TRIM);
  moveForwardRight(MOTOR_SPEED);

  unsigned long start = millis();
  int lastShown = -1;
  while (millis() - start < RUN_TIME_MS) {
    int secondsLeft = (RUN_TIME_MS - (millis() - start)) / 1000 + 1;
    if (secondsLeft != lastShown) {
      lcd.setCursor(0, 1);
      lcd.print("Time left: ");
      lcd.print(secondsLeft);
      lcd.print("s  ");
      lastShown = secondsLeft;
    }
  }
  stopCar();
}

//controls direction of rotation of wheels
void moveForwardLeft(int speed) {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  analogWrite(ENA, speed);
}

//controls direction of rotation of wheels
void moveForwardRight(int speed) {
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  analogWrite(ENB, speed);
}

//stops the car from moving
void stopCar() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}