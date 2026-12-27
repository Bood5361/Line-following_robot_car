#include <LiquidCrystal.h>

// PHONE CONNECTION - control the car from an Android phone over the ZS-040 (HC-05)
//
// Commands (what the phone app sends):
//   F = forward      L = left (pivot)      R = right (pivot)
//   B = back (NOT possible, motors have one PWM pin per side -> only shown on LCD)
//   S = stop
//   0-9 = speed (0 = slowest, 9 = fastest)      Q = full speed
//
// The car keeps doing the last command until a new one arrives (S stops it).

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

const int IN1 = 3;          // left side PWM
const int IN4 = 11;         // right side PWM

int driveSpeed = 150;       // 0-255, default speed

// DISTANCE
const float WHEEL_DIAMETER_CM = 6.5;
const int PULSES_PER_REV = 20;
const float CM_PER_PULSE = 3.14159 * WHEEL_DIAMETER_CM / PULSES_PER_REV;

volatile unsigned long countL = 0, countR = 0;
volatile unsigned long lastPulseL = 0, lastPulseR = 0;
volatile uint8_t lastPinB = 0;

char currentCmd = 'S';
unsigned long lastDraw = 0;


// ENCODER INTERRUPT
ISR(PCINT0_vect) {
  uint8_t s = PINB;
  uint8_t changed = s ^ lastPinB;
  unsigned long t = micros();

  if ((changed & 0x10) && (s & 0x10)) {
    if (t - lastPulseL > 400) {
      countL++;
      lastPulseL = t;
    }
  }

  if ((changed & 0x20) && (s & 0x20)) {
    if (t - lastPulseR > 400) {
      countR++;
      lastPulseR = t;
    }
  }

  lastPinB = s;
}


// WHEEL DISTANCE CALCULATION
float getDistanceCm() {
  noInterrupts();
  unsigned long l = countL, r = countR;
  interrupts();

  return (l + r) / 2.0 * CM_PER_PULSE;
}


const char* dirName() {
  switch (currentCmd) {
    case 'F': return "FORWARD";
    case 'L': return "LEFT";
    case 'R': return "RIGHT";
    case 'B': return "BACK (N/A)";
    default:  return "STOP";
  }
}


// Writes text padded with spaces to the full 16 characters of a row
void drawLine(int row, const char* text) {
  lcd.setCursor(0, row);
  lcd.print(text);
  for (int i = strlen(text); i < 16; i++) {
    lcd.print(' ');
  }
}


// LCD: line 1 = direction, line 2 = total distance (counts up)
void drawLCD() {
  char line[17];
  char num[10];

  snprintf(line, sizeof(line), "Dir: %s", dirName());
  drawLine(0, line);

  dtostrf(getDistanceCm() / 100.0, 1, 2, num);
  snprintf(line, sizeof(line), "Dist: %s m", num);
  drawLine(1, line);
}


void applyDrive() {
  int speedL = 0, speedR = 0;

  switch (currentCmd) {
    case 'F': speedL = driveSpeed; speedR = driveSpeed; break;
    case 'L': speedL = 0;          speedR = driveSpeed; break;
    case 'R': speedL = driveSpeed; speedR = 0;          break;
    default: break;   // 'S' and 'B' keep the motors stopped
  }

  analogWrite(IN1, speedL);
  analogWrite(IN4, speedR);
}


void setup() {
  pinMode(IN1, OUTPUT);
  pinMode(IN4, OUTPUT);

  pinMode(12, INPUT);
  pinMode(13, INPUT);

  lastPinB = PINB;
  PCICR |= (1 << PCIE0);
  PCMSK0 |= (1 << PCINT4) | (1 << PCINT5);

  lcd.begin(16, 2);
  Serial.begin(9600);       // ZS-040 on D0 (RX) / D1 (TX)

  drawLCD();
  Serial.println("Ready. F/B/L/R/S, speed 0-9 or Q.");
}


void loop() {
  // READ PHONE COMMANDS
  while (Serial.available() > 0) {
    char c = toupper(Serial.read());

    if (c == 'F' || c == 'B' || c == 'L' || c == 'R' || c == 'S') {
      if (c != currentCmd) {
        currentCmd = c;
        Serial.print(dirName());
        Serial.println();
      }
    } else if (c >= '0' && c <= '9') {
      driveSpeed = 90 + (c - '0') * 18;     // 0 -> 90, 9 -> 252
      Serial.print("Speed: ");
      Serial.println(driveSpeed);
    } else if (c == 'Q') {
      driveSpeed = 255;
      Serial.println("Speed: 255");
    }
    // anything else (Enter, other buttons) is ignored
  }

  applyDrive();

  // REFRESH LCD (5 times per second, no flicker)
  if (millis() - lastDraw >= 200) {
    lastDraw = millis();
    drawLCD();
  }
}
