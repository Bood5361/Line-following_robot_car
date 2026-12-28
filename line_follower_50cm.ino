#include <Wire.h>
#include <LiquidCrystal.h>
#include <EEPROM.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// MOTOR DRIVER PINS (L298N)
const int IN1 = 3;          // left side PWM
const int IN4 = 11;         // right side PWM
const int IN2 = 2;          // left side direction  (D1 / TX):  LOW = forward, HIGH = reverse
const int IN3 = 12;         // right side direction (D12):      LOW = forward, HIGH = reverse
// NOTE: D1 is the USB serial TX pin. After a reset/upload the bootloader drives it HIGH for about a second,
// before this sketch starts, which makes the left wheels reverse. The sketch cannot control that period:
// fix it with 10k pull-up resistors to 5V on the IN1 and IN2 wires (both inputs HIGH = brake).
// Unplug the IN2 wire while uploading. Serial is not used.

const int SENSOR_L = A2;    // analog, low = black
const int SENSOR_M = A3;    // digital/analog pin A3 for middle sensor
const int SENSOR_R = A1;    // analog, low = black

// ENCODER (single encoder on D13, used for distance)
const int ENCODER_PIN = 13;

// ULTRASONIC SENSOR PINS
const int SONAR_PIN = 1;    // TRIG and ECHO shared on D2 (ECHO via resistor)

// MPU6050 I2C ADDRESS & CONSTANTS
const int MPU_ADDR = 0x68;
float gyroZOffset = 0;

// OBSTACLE STOP DISTANCE
const float OBSTACLE_STOP_DIST = 30.0; // Stops when obstacle is 30 cm away or closer
// At full speed the car needs room to slow down even with the active brake, so this is higher than the old 15 cm.
// Lower it if it stops too early, raise it if it still gets too close.

// OBSTACLE CHECK TIMING
// The old code pinged the sonar on EVERY loop with a 30 ms timeout. With nothing in front, each loop then
// blocked for 30 ms, so the steering only updated ~30 times a second. At full speed that slow, late
// steering is what makes the car over-correct and wiggle. Now the sonar is only checked every
// SONAR_INTERVAL_MS and gives up after SONAR_TIMEOUT_US (6000 us = about 100 cm).
const unsigned long SONAR_INTERVAL_MS = 40;
const unsigned long SONAR_TIMEOUT_US = 6000;

// MID-RUN PAUSE
const float PAUSE_DIST_CM = 50.0;          // pause when the car has travelled this far
const unsigned long PAUSE_MS = 2000;       // how long to stay stopped
const unsigned long AFTER_PAUSE_MS = 5000; // after the pause, drive this long, then stop for good

// LIVE LCD REFRESH
const unsigned long DISPLAY_MS = 200;

const int MID_LINE_LEVEL = HIGH;

const int DEFAULT_THRESH = 345;
const int DEFAULT_HYST = 30;

// FULL SPEED & GYRO SETTINGS
const int FOLLOW_SPEED = 255;     // cruising speed: FULL SPEED
// Higher speed = the same steering push turns the car's path much more, so the gain has to come DOWN to stay smooth.
// If it still wiggles lower this (try 20). If it drifts out to the edge sensors before correcting, raise it (try 40).
const float KP_NEAR = 30.0;
const float CORR_SMOOTH = 0.25;   // 0..1, smooths the steering output. Lower = smoother but slower to react (try 0.15 - 0.4)
const float KD_GYRO = 1.5;        // Gyro damping weight, used only while the line is centred (holds a straight heading)
const float KD_GYRO_TURNING = 0.0; // Gyro damping while the line is off-centre. 0 = none, so the car can hold a curve or circle

const int TURN_OUTER = 255;       // outer wheel speed in a hard turn (full speed)
const int TURN_INNER_REV = 120;   // inner wheel reverse PWM when the line is LOST (sharp 90 degree corner), unchanged
const int TURN_INNER_REV_EDGE = 60; // inner wheel reverse PWM when only an outer sensor still sees the line (gentler)
const int MAX_REVERSE = 80;       // most a wheel may reverse while following the line normally (0 = never reverse)

const unsigned long RAMP_MS = 300;

// TIMING
const unsigned long WHITE_CONFIRM_MS = 3000;
const unsigned long ALL_BLACK_CONFIRM_MS = 25;  // was 80: at full speed the car crosses a stop mark in well under 80 ms
const unsigned long LINE_STABLE_MS = 100;
const unsigned long CALIBRATION_MS = 5000;
const unsigned long RUN_TIME = 40000;

// DISTANCE
const float WHEEL_DIAMETER_CM = 6.5;
const int PULSES_PER_REV = 20;
const float CM_PER_PULSE = 3.14159 * WHEEL_DIAMETER_CM / PULSES_PER_REV;

volatile unsigned long encCount = 0;
volatile unsigned long lastPulseEnc = 0;
volatile uint8_t lastPinB = 0;

int threshL = DEFAULT_THRESH, threshR = DEFAULT_THRESH;
int hystL = DEFAULT_HYST, hystR = DEFAULT_HYST;

unsigned long startTime, lastDraw = 0, lastSonar = 0;
unsigned long whiteSince = 0, lineSeenSince = 0;
unsigned long allBlackSince = 0;

int lastSide = 1;       // +1 = right, -1 = left
int turnSide = 0;       // 0 = normal, +1 / -1 = hard turn

float corrFiltered = 0; // smoothed steering correction

bool lineL = false, lineR = false;
bool seenLine = false;
bool running = true;
bool pauseDone = false;  // becomes true after the 50 cm pause has happened
unsigned long resumeTime = 0;   // when the car started moving again after the pause
unsigned long rampStart = 0;    // start of the current soft start


// ENCODER INTERRUPT (D13 = PB5 = bit 0x20)
ISR(PCINT0_vect) {
  uint8_t s = PINB;
  uint8_t changed = s ^ lastPinB;
  unsigned long t = micros();

  if ((changed & 0x20) && (s & 0x20)) {
    if (t - lastPulseEnc > 400) {
      encCount++;
      lastPulseEnc = t;
    }
  }

  lastPinB = s;
}


// WHEEL DISTANCE CALCULATION (single encoder)
float getDistanceCm() {
  noInterrupts();
  unsigned long c = encCount;
  interrupts();

  return c * CM_PER_PULSE;
}


// ULTRASONIC DISTANCE MEASUREMENT
float getObstacleDistanceCm() {
  pinMode(SONAR_PIN, OUTPUT);
  digitalWrite(SONAR_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(SONAR_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(SONAR_PIN, LOW);

  pinMode(SONAR_PIN, INPUT);   // switch to listening for the echo
  unsigned long duration = pulseIn(SONAR_PIN, HIGH, SONAR_TIMEOUT_US); // short timeout: nothing within ~100 cm = no echo
  if (duration == 0) {
    return 999.0; 
  }
  return duration * 0.0343 / 2.0;
}


// MPU6050 GYRO Z-AXIS RATE (deg/sec)
float getGyroRateZ() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x47); // GYRO_ZOUT_H register
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 2, true);
  
  if (Wire.available() >= 2) {
    int16_t gz = (Wire.read() << 8) | Wire.read();
    // Default sensitivity scale factor for +-250 deg/s is 131.0 LSB/(deg/s)
    return ((float)gz - gyroZOffset) / 131.0;
  }
  return 0.0;
}


// SENSOR READING
int readAvg(int pin) {
  analogRead(pin);
  return (analogRead(pin) + analogRead(pin)) / 2;
}


void readSensorValues(int &l, int &m, int &r) {
  l = readAvg(SENSOR_L);
  r = readAvg(SENSOR_R);
  m = (digitalRead(SENSOR_M) == MID_LINE_LEVEL) ? 0 : 1;
}


// SENSOR BIT CALCULATION
int sensorBits(int l, int m, int r) {
  lineL = lineL ? (l < threshL + hystL) : (l < threshL - hystL);
  lineR = lineR ? (r < threshR + hystR) : (r < threshR - hystR);

  int bits = 0;
  if (lineL) bits |= 4;
  if (m == 0) bits |= 2;
  if (lineR) bits |= 1;

  return bits;
}


// LINE POSITION
int linePosition(int bits) {
  switch (bits) {
    case 0b100: return -2;
    case 0b110: return -1;
    case 0b010: return 0;
    case 0b011: return 1;
    case 0b001: return 2;
    default: return 0;
  }
}


// LCD LABELS
void drawLabel(int col, char name, bool white) {
  lcd.setCursor(col, 0);
  lcd.print(name);
  lcd.print('(');
  lcd.print(white ? 'W' : 'B');
  lcd.print(')');
}


// Shows a raw 0-1023 ADC value as volts (0.0V - 5.0V), 1 decimal place
void drawVolts(int col, int raw) {
  float volts = raw * 5.0 / 1023.0;
  lcd.setCursor(col, 1);
  lcd.print(volts, 1);
  lcd.print('V');
}


// mRaw = actual analog reading of the middle sensor (display only)
void drawSensors(int l, int m, int r, int mRaw) {
  drawLabel(0, 'L', l >= threshL);
  drawLabel(5, 'M', m == 1);        // W/B label still uses the original M logic
  drawLabel(10, 'R', r >= threshR);

  drawVolts(0, l);
  drawVolts(5, mRaw);
  drawVolts(10, r);
}


// LIVE DISPLAY: time on line 1, distance on line 2 (same format as the final screen)
void drawTimeDist(unsigned long elapsed) {
  lcd.setCursor(0, 0);
  lcd.print("T=");
  lcd.print(elapsed / 1000.0, 1);
  lcd.print("s        ");

  lcd.setCursor(0, 1);
  lcd.print("Dist=");
  lcd.print(getDistanceCm() / 100.0, 2);
  lcd.print(" m      ");
}


// SIGNED MOTOR DRIVE: speed is -255..255 (negative = reverse)
// Forward: direction pin LOW,  PWM pin = speed
// Reverse: direction pin HIGH, PWM pin = 255 - |speed|  (the LOW part of the PWM drives the motor backwards)
void driveLeft(int speed) {
  speed = constrain(speed, -255, 255);
  if (speed >= 0) {
    digitalWrite(IN2, LOW);
    analogWrite(IN1, speed);
  } else {
    digitalWrite(IN2, HIGH);
    analogWrite(IN1, 255 + speed);
  }
}

void driveRight(int speed) {
  speed = constrain(speed, -255, 255);
  if (speed >= 0) {
    digitalWrite(IN3, LOW);
    analogWrite(IN4, speed);
  } else {
    digitalWrite(IN3, HIGH);
    analogWrite(IN4, 255 + speed);
  }
}

// Direction pins go LOW first so a motor that was reversing doesn't keep reversing
void stopMotors() {
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  analogWrite(IN1, 0);
  analogWrite(IN4, 0);
}


// ACTIVE BRAKE: both inputs of a side HIGH makes the L298N short the motor, which stops a full-speed car
// much faster than coasting (both LOW). digitalWrite also switches the PWM off on D3 and D11.
void brakeMotors() {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, HIGH);
}


// STOP ROBOT
void finishRun(const char* reason, unsigned long elapsed) {
  brakeMotors();

  running = false;
  EEPROM.update(0, 0);
  delay(300);     // hold the brake while the car comes to rest
  stopMotors();   // then release so the motors are not left shorted

  // Show "BBB" instead of "3 BLACK"; other reasons shown as-is
  const char* shownReason = (strcmp(reason, "3 BLACK") == 0) ? "BBB" : reason;

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("T=");
  lcd.print(elapsed / 1000.0, 1);
  lcd.print("s ");
  lcd.print(shownReason);

  lcd.setCursor(0, 1);
  lcd.print("Dist=");
  lcd.print(getDistanceCm() / 100.0, 2);
  lcd.print(" m");
}


// ONE-TIME PAUSE AT 50 CM
// Brakes, then keeps the LCD updating (time keeps running, distance settles) for PAUSE_MS.
void pauseAtMark() {
  brakeMotors();
  unsigned long pauseStart = millis();

  while (millis() - pauseStart < PAUSE_MS) {
    unsigned long t = millis();
    if (t - lastDraw >= DISPLAY_MS) {
      lastDraw = t;
      drawTimeDist(t - startTime);
    }
  }

  stopMotors();

  // Clear timers that were running before the pause so they don't expire instantly
  whiteSince = 0;
  lineSeenSince = 0;
  allBlackSince = 0;
  corrFiltered = 0;

  resumeTime = millis();   // the 5 second countdown starts now
  rampStart = resumeTime;  // soft start again from standstill
}


// SETUP
void setup() {
  // Motor pins first: write LOW BEFORE switching to output so they can never glitch HIGH (= no motion at boot)
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  pinMode(SENSOR_L, INPUT);
  pinMode(SENSOR_M, INPUT);
  pinMode(SENSOR_R, INPUT);

  pinMode(ENCODER_PIN, INPUT);

  // Serial.begin(9600);   // DISABLED: D1 (TX) is now the IN2 direction pin

  // INITIALIZE I2C AND MPU6050
  Wire.begin();
  Wire.setClock(400000);   // fast I2C: the gyro read takes about a third of the time, so the loop runs faster
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B); // PWR_MGMT_1 register
  Wire.write(0);    // Wake up MPU-6050
  Wire.endTransmission(true);

  // Calibrate Gyro Z offset (keep robot still during boot)
  long gyroZSum = 0;
  for (int i = 0; i < 200; i++) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x47);
    Wire.endTransmission(false);
    Wire.requestFrom(MPU_ADDR, 2, true);
    if (Wire.available() >= 2) {
      int16_t gz = (Wire.read() << 8) | Wire.read();
      gyroZSum += gz;
    }
    delay(3);
  }
  gyroZOffset = (float)gyroZSum / 200.0;

  // Pin-change interrupt on the encoder only (D13 = PCINT5)
  lastPinB = PINB;
  PCICR |= (1 << PCIE0);
  PCMSK0 |= (1 << PCINT5);

  lcd.begin(16, 2);

  if (EEPROM.read(0) == 1) {
    EEPROM.update(0, 0);
    delay(4000);
  }

  // CALIBRATION: 5 SECONDS
  int minL = 1023, maxL = 0;
  int minR = 1023, maxR = 0;

  unsigned long t0 = millis();

  while (millis() - t0 < CALIBRATION_MS) {
    int l, m, r;
    readSensorValues(l, m, r);

    minL = min(minL, l);
    maxL = max(maxL, l);
    minR = min(minR, r);
    maxR = max(maxR, r);

    if (maxL - minL > 150) {
      threshL = (minL + maxL) / 2;
      hystL = constrain((maxL - minL) / 8, 10, 40);
    }

    if (maxR - minR > 150) {
      threshR = (minR + maxR) / 2;
      hystR = constrain((maxR - minR) / 8, 10, 40);
    }

    int mRaw = readAvg(SENSOR_M);   // actual analog value for display only
    drawSensors(l, m, r, mRaw);

    lcd.setCursor(15, 1);
    lcd.print((CALIBRATION_MS - (millis() - t0)) / 1000 + 1);

    delay(50);
  }

  lcd.clear();
  delay(500);

  noInterrupts();
  encCount = 0;
  interrupts();

  drawTimeDist(0);   // T=0.0s / Dist=0.00 m before the run starts

  EEPROM.update(0, 1);

  startTime = millis();
  rampStart = startTime;
  lastDraw = startTime;
  lastSonar = startTime;
}


// MAIN LOOP
void loop() {
  if (!running) return;

  unsigned long now = millis();
  unsigned long elapsed = now - startTime;

  // STOP 5 SECONDS AFTER THE PAUSE ENDED
  if (pauseDone && now - resumeTime >= AFTER_PAUSE_MS) {
    finishRun("Done", elapsed);
    return;
  }

  // CHECK OBSTACLE (only every SONAR_INTERVAL_MS so it doesn't slow the steering loop down)
  if (now - lastSonar >= SONAR_INTERVAL_MS) {
    lastSonar = now;
    if (getObstacleDistanceCm() <= OBSTACLE_STOP_DIST) {
      finishRun("Obstacle", elapsed);
      return;
    }
  }

  int l, m, r;
  readSensorValues(l, m, r);

  // RUN TIME LIMIT
  if (elapsed >= RUN_TIME) {
    finishRun("Time up", elapsed);
    return;
  }

  // ONE-TIME PAUSE AT 50 CM
  if (!pauseDone && getDistanceCm() >= PAUSE_DIST_CM) {
    pauseDone = true;
    pauseAtMark();
    return;   // restart the loop with fresh timing
  }

  // SENSOR PROCESSING
  int bits = sensorBits(l, m, r);

  // STOP WHEN ALL THREE SENSORS DETECT BLACK
  if (bits == 0b111) {
    if (allBlackSince == 0) {
      allBlackSince = now;
    }
    if (now - allBlackSince >= ALL_BLACK_CONFIRM_MS) {
      finishRun("3 BLACK", elapsed);
      return;
    }
  } else {
    allBlackSince = 0;
  }

  int p = 0;
  bool lost = false;

  // LINE LOST
  if (bits == 0) {
    lineSeenSince = 0;
    if (seenLine) {
      if (whiteSince == 0) {
        whiteSince = now;
      }
      if (now - whiteSince >= WHITE_CONFIRM_MS) {
        finishRun("WWW end", elapsed);
        return;
      }
      lost = true;
      if (turnSide == 0) {
        turnSide = lastSide;
      }
    }
  } else {
    seenLine = true;
    if (lineSeenSince == 0) {
      lineSeenSince = now;
    }
    if (now - lineSeenSince >= LINE_STABLE_MS) {
      whiteSince = 0;
    }

    p = linePosition(bits);

    if (p != 0) {
      lastSide = (p > 0) ? 1 : -1;
    }

    if (turnSide == 0 && abs(p) == 2) {
      turnSide = lastSide;
    }

    // If the line shows up on the opposite edge, the car overshot: pivot back the other way
    if (turnSide != 0 && p != 0 && lastSide != turnSide) {
      turnSide = lastSide;
    }

    // Leave the pivot as soon as the middle sensor is back on the line.
    if (bits & 0b010) {
      turnSide = 0;
    }
  }

  // MOTOR SPEED CALCULATION WITH GYRO DAMPING (PD CONTROL)
  int speedL, speedR;

  if (turnSide != 0) {
    // Outer wheel drives forward, inner wheel reverses (negative PWM) for a tighter, smoother pivot.
    // Full reverse only when the line is lost (sharp corner); gentler when an outer sensor still sees it.
    int inner = lost ? TURN_INNER_REV : TURN_INNER_REV_EDGE;
    speedL = (turnSide > 0) ? TURN_OUTER : -inner;
    speedR = (turnSide > 0) ? -inner : TURN_OUTER;
    corrFiltered = 0;   // start the next straight section with a clean steering value
  } else {
    // LINE POSITION (P) AND GYRO RATE (D)
    // Gyro damping is strong only while the line is centred. Off-centre it would fight the steering,
    // and the car could not hold a curve or circle.
    float gyroRate = getGyroRateZ();
    float kd = (p == 0) ? KD_GYRO : KD_GYRO_TURNING;
    float correction = (KP_NEAR * p) - (kd * gyroRate);

    // Smooth the steering so single-loop sensor flicker can't snap the wheels back and forth
    corrFiltered += CORR_SMOOTH * (correction - corrFiltered);

    int rawL = (int)(FOLLOW_SPEED + corrFiltered / 2);
    int rawR = (int)(FOLLOW_SPEED - corrFiltered / 2);

    // At max speed one wheel hits 255. Move the excess onto the other wheel
    // so the left/right speed difference (the steering) is kept.
    if (rawL > 255) { rawR -= (rawL - 255); rawL = 255; }
    if (rawR > 255) { rawL -= (rawR - 255); rawR = 255; }

    // The wheel on the turning side can go negative (reverse) to help the car steer
    speedL = constrain(rawL, -MAX_REVERSE, 255);
    speedR = constrain(rawR, -MAX_REVERSE, 255);
  }

  // SOFT START
  if (now - rampStart < RAMP_MS) {
    float f = (float)(now - rampStart) / RAMP_MS;
    speedL = (int)(speedL * f);
    speedR = (int)(speedR * f);
  }

  // APPLY MOTOR SPEEDS
  driveLeft(speedL);
  driveRight(speedR);

  // LIVE TIME + DISTANCE ON THE LCD
  if (now - lastDraw >= DISPLAY_MS) {
    lastDraw = now;
    drawTimeDist(elapsed);
  }
}
