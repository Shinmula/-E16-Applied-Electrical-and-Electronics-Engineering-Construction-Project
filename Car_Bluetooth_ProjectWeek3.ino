/*
  Project Week 3: Task 4, Bluetooth-Controlled Behaviour
  Arduino Uno R3 + LCD Keypad Shield + HC-05

  Phone commands (9600 baud):
    F = forward   B = backward   L = spin left   R = spin right
    S = stop      X = stop       + / - = speed up / down     ? = status

  HC-05:  VCC -> 5V, GND -> GND, TXD -> D0, RXD -> D1 (through a 1k/2k divider)
          Unplug TXD and RXD while uploading.
*/

#include <LiquidCrystal.h>

// LCD keypad shield pins: RS, EN, D4, D5, D6, D7
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// ---------- Motor driver pins ----------
const int ENA = 3;
const int IN1 = A2;
const int IN2 = A3;
const int ENB = 11;
const int IN3 = 2;      // use 2 here if the wire is still on D2
const int IN4 = A1;

// ---------- Bluetooth and speed settings ----------
const long BT_BAUD = 9600;
const int  SPEED_START = 120;
const int  SPEED_STEP  = 20;
const int  SPEED_MIN   = 60;     // below this your motors may stall
const int  SPEED_MAX   = 255;
const unsigned long BRAKE_MS   = 60;   // short brake when you press stop
const unsigned long TIMEOUT_MS = 0;    // stop if no command for this long (0 = off).
                                       // Use ~500 if your app keeps sending while a button is held.

// ---------- State ----------
int speedNow = SPEED_START;
char cmd = 'S';                  // current command: F, B, L, R or S
unsigned long lastCmdMs = 0;
int prevL = 0, prevR = 0;

void setup() {
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  stopCar();

  Serial.begin(BT_BAUD);

  lcd.begin(16, 2);
  showDisplay();
  Serial.println("Ready. F/B/L/R=drive, S=stop, +/-=speed, ?=status");
}

void loop() {
  handleBluetooth();

  if (TIMEOUT_MS > 0 && cmd != 'S' && millis() - lastCmdMs > TIMEOUT_MS) {
    halt();
  }
}

// ---------- Bluetooth commands ----------
void handleBluetooth() {
  while (Serial.available() > 0) {
    char c = toupper(Serial.read());
    if (c == '\r' || c == '\n' || c == ' ') continue;

    switch (c) {
      case 'F': case 'B': case 'L': case 'R': drive(c);                 break;
      case 'S': case 'X':                     halt();                   break;
      case '+':                               changeSpeed(SPEED_STEP);  break;
      case '-':                               changeSpeed(-SPEED_STEP); break;
      case '?':                               sendStatus();             break;
    }
  }
}

void drive(char c) {
  cmd = c;
  lastCmdMs = millis();

  if      (c == 'F') setMotors(speedNow, speedNow);     // move forward
  else if (c == 'B') setMotors(-speedNow, -speedNow);   // move backwards
  else if (c == 'L') setMotors(-speedNow, speedNow);    // spin left
  else if (c == 'R') setMotors(speedNow, -speedNow);    // spin right

  showDisplay();
}

void halt() {
  cmd = 'S';
  brakeCar();
  showDisplay();
}

void changeSpeed(int delta) {
  speedNow = constrain(speedNow + delta, SPEED_MIN, SPEED_MAX);
  if (cmd != 'S') drive(cmd);      // apply the new speed straight away
  else            showDisplay();
  Serial.print("Speed: ");
  Serial.println(speedNow);
}

void sendStatus() {
  Serial.print("Command: ");
  Serial.print(cmd);
  Serial.print("  Speed: ");
  Serial.println(speedNow);
}

// ---------- Display ----------
void showDisplay() {
  lcd.setCursor(0, 0);
  lcd.print("Cmd: ");
  if      (cmd == 'F') lcd.print("Forward   ");
  else if (cmd == 'B') lcd.print("Backward  ");
  else if (cmd == 'L') lcd.print("Spin left ");
  else if (cmd == 'R') lcd.print("Spin right");
  else                 lcd.print("Stopped   ");

  lcd.setCursor(0, 1);
  lcd.print("Speed: ");
  lcd.print(speedNow);
  lcd.print("   ");
}

// ---------- Motors ----------
// Speeds are -255 to 255 per side (negative = reverse)
void setMotors(int leftSpeed, int rightSpeed) {
  // Short pause when a side flips direction, to protect the battery and driver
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

// Short-circuit the motor terminals for a moment so the car stops quickly
void brakeCar() {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, HIGH);
  analogWrite(ENA, 255);
  analogWrite(ENB, 255);
  delay(BRAKE_MS);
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