#include <Wire.h>
#include <LiquidCrystal.h>
#include <math.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// ---------- Motor pins ----------
const int LEFT_PWM_PIN = 3;
const int LEFT_DIRECTION_PIN = 2;
const int RIGHT_PWM_PIN = 11;
const int RIGHT_DIRECTION_PIN = 12;

const byte MPU_ADDRESS = 0x68;
const float ACCEL_LSB_PER_G = 16384.0;
const float GYRO_LSB_PER_DPS = 16.4;   // +/-2000 dps
const float DEG2RAD = 0.0174533;

// ---------- Speeds ----------
const int LEFT_SPEED = 255;
const int RIGHT_SPEED = 255;
const int SPIN_SPEED = 220;
const int SPIN_FINAL_SPEED = 170;

// ---------- Straight-line (gyro heading hold) ----------
// If the car veers WORSE than without it, change HEADING_SIGN to -1.
const float HEADING_SIGN = 1.0;
const float HEADING_KP = 6.0;
const float HEADING_KD = 0.5;
const float HEADING_KI = 3.0;
const float HEADING_INT_LIMIT = 15.0;
const float MAX_CORRECTION = 90.0;

// ---------- Ramp logic: FLAT start -> sustained CLIMB -> FLAT top ----------
const float RAMP_ENTER_DEG = 5.0;      // tilt above this counts as "climbing"
const float TOP_LEVEL_DEG = 2.5;       // tilt below this counts as "level"
const float MIN_CLIMB_SEC = 0.5;       // total time climbing needed before a flat counts as the top
const unsigned long LEVEL_HOLD_MS = 150;     // must stay level this long at the top
const unsigned long DETECT_DELAY_MS = 500;   // ignore the launch jolt
const unsigned long SOFT_START_MS = 600;
const float CREST_SPEED_SCALE = 0.8;   // ease off near the top (1.0 = off)

// Tilt estimate: gyro does the work, accelerometer only corrects slow drift
const float ACC_TAU_S = 3.0;
const float ACC_TRUST_BAND = 0.03;     // trust accel only when |accel| is within 1g +/- this

// "Is the car still?" test used before starting (deviation from a smoothed baseline)
const float STILL_ACCEL_DEV = 0.12;    // g (sum over 3 axes)
const float STILL_GYRO_DEV = 20.0;     // deg/s (sum over 3 axes)
const unsigned long STILL_GIVE_UP_MS = 12000;  // never wait longer than this

// ---------- Pause + spin ----------
const unsigned long PAUSE_MS = 4000;
const float SPIN_TARGET_DEG = 360.0;
const float SPIN_STOP_EARLY_DEG = 6.0;
const float SPIN_SLOWDOWN_AT_DEG = 285.0;
const unsigned long SPIN_TIMEOUT_MS = 12000;

// ---------- IMU state ----------
float gOffX = 0, gOffY = 0, gOffZ = 0;       // gyro offsets (dps)
float upX = 0, upY = 0, upZ = 1;             // level "up" vector in sensor frame (calibrated)
float ux = 0, uy = 0, uz = 1;                // tracked gravity ("up") vector, updated by gyro
float tilt = 0;                              // tilt from level (deg), gyro-tracked
float accTilt = 0;                           // accelerometer-only tilt (debug)
float yawRate = 0;                           // deg/s about the up axis
float heading = 0;                           // integrated yaw (deg)
float headingInt = 0;
float dtSec = 0;
unsigned long lastUs = 0;

// ---------- MPU ----------
void writeMPU(byte reg, byte value) {
  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission(true);
}

bool readIMU(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  Wire.requestFrom(MPU_ADDRESS, (uint8_t)14, (uint8_t)true);
  if (Wire.available() < 14) return false;

  int16_t v[7];
  for (int i = 0; i < 7; i++) {
    int16_t hi = Wire.read();
    int16_t lo = Wire.read();
    v[i] = (int16_t)((hi << 8) | lo);
  }
  ax = v[0] / ACCEL_LSB_PER_G;
  ay = v[1] / ACCEL_LSB_PER_G;
  az = v[2] / ACCEL_LSB_PER_G;
  gx = v[4] / GYRO_LSB_PER_DPS;
  gy = v[5] / GYRO_LSB_PER_DPS;
  gz = v[6] / GYRO_LSB_PER_DPS;
  return true;
}

void normalizeU() {
  float m = sqrt(ux * ux + uy * uy + uz * uz);
  if (m > 0.0001) { ux /= m; uy /= m; uz /= m; }
}

void updateIMU() {
  float ax, ay, az, gx, gy, gz;
  dtSec = 0;
  if (!readIMU(ax, ay, az, gx, gy, gz)) return;

  unsigned long nowUs = micros();
  float dt = (nowUs - lastUs) / 1000000.0;
  lastUs = nowUs;
  if (dt > 0.2) dt = 0.0;
  dtSec = dt;

  gx -= gOffX; gy -= gOffY; gz -= gOffZ;

  // Turning rate about the car's up axis
  yawRate = gx * upX + gy * upY + gz * upZ;
  heading += yawRate * dt;

  // 1) Rotate the tracked gravity vector with the gyro:  du/dt = -(w x u)
  float wx = gx * DEG2RAD, wy = gy * DEG2RAD, wz = gz * DEG2RAD;
  float cx = wy * uz - wz * uy;
  float cy = wz * ux - wx * uz;
  float cz = wx * uy - wy * ux;
  ux -= cx * dt; uy -= cy * dt; uz -= cz * dt;
  normalizeU();

  // 2) Gently pull it toward the accelerometer, but ONLY when the car isn't being jolted
  float mag = sqrt(ax * ax + ay * ay + az * az);
  if (mag > 0.3) {
    float cA = constrain((ax * upX + ay * upY + az * upZ) / mag, -1.0, 1.0);
    accTilt = acos(cA) * 180.0 / PI;
    if (fabs(mag - 1.0) < ACC_TRUST_BAND && dt > 0) {
      float k = dt / ACC_TAU_S;
      ux += k * (ax / mag - ux);
      uy += k * (ay / mag - uy);
      uz += k * (az / mag - uz);
      normalizeU();
    }
  }

  float c = constrain(ux * upX + uy * upY + uz * upZ, -1.0, 1.0);
  tilt = acos(c) * 180.0 / PI;
}

// ---------- Motors ----------
void driveLeft(int s) {
  s = constrain(s, -255, 255);
  if (s >= 0) { digitalWrite(LEFT_DIRECTION_PIN, LOW);  analogWrite(LEFT_PWM_PIN, s); }
  else        { digitalWrite(LEFT_DIRECTION_PIN, HIGH); analogWrite(LEFT_PWM_PIN, 255 + s); }
}

void driveRight(int s) {
  s = constrain(s, -255, 255);
  if (s >= 0) { digitalWrite(RIGHT_DIRECTION_PIN, LOW);  analogWrite(RIGHT_PWM_PIN, s); }
  else        { digitalWrite(RIGHT_DIRECTION_PIN, HIGH); analogWrite(RIGHT_PWM_PIN, 255 + s); }
}

void stopMotors() {
  digitalWrite(LEFT_DIRECTION_PIN, LOW);
  digitalWrite(RIGHT_DIRECTION_PIN, LOW);
  analogWrite(LEFT_PWM_PIN, 0);
  analogWrite(RIGHT_PWM_PIN, 0);
}

void brake() {
  digitalWrite(LEFT_PWM_PIN, HIGH);  digitalWrite(LEFT_DIRECTION_PIN, HIGH);
  digitalWrite(RIGHT_PWM_PIN, HIGH); digitalWrite(RIGHT_DIRECTION_PIN, HIGH);
  delay(250);
  stopMotors();
}

void driveHeading(float scale) {
  headingInt += heading * dtSec;
  headingInt = constrain(headingInt, -HEADING_INT_LIMIT, HEADING_INT_LIMIT);

  float corr = HEADING_SIGN * (HEADING_KP * heading + HEADING_KD * yawRate + HEADING_KI * headingInt);
  corr = constrain(corr, -MAX_CORRECTION, MAX_CORRECTION);

  float l = LEFT_SPEED * scale;
  float r = RIGHT_SPEED * scale;
  if (corr > 0) r -= corr;
  else          l += corr;

  driveLeft((int)l);
  driveRight((int)r);
}

// ---------- Start-up: wait until the car is set down and still ----------
// Returns true when the car stayed still for holdMs.
// restartOnMove = true  -> movement just restarts the timer (keep waiting, give up after STILL_GIVE_UP_MS)
// restartOnMove = false -> movement makes it return false (countdown cancelled)
bool holdStill(unsigned long holdMs, const char *line1, bool restartOnMove) {
  lcd.clear();
  lcd.print(line1);

  float mx = 0, my = 0, mz = 0, gmx = 0, gmy = 0, gmz = 0;   // smoothed baselines
  bool have = false;
  int bad = 0;
  float devA = 0, devG = 0;
  unsigned long beginMs = millis();
  unsigned long stillSince = millis();
  unsigned long lastLCD = 0;

  while (true) {
    float ax, ay, az, gx, gy, gz;
    if (!readIMU(ax, ay, az, gx, gy, gz)) { delay(5); continue; }

    if (!have) {
      mx = ax; my = ay; mz = az; gmx = gx; gmy = gy; gmz = gz;
      have = true;
    }

    devA = fabs(ax - mx) + fabs(ay - my) + fabs(az - mz);
    devG = fabs(gx - gmx) + fabs(gy - gmy) + fabs(gz - gmz);

    // slowly follow the readings so tiny drifts don't count as movement
    mx += 0.05 * (ax - mx); my += 0.05 * (ay - my); mz += 0.05 * (az - mz);
    gmx += 0.05 * (gx - gmx); gmy += 0.05 * (gy - gmy); gmz += 0.05 * (gz - gmz);

    // only real movement counts: 3 bad samples in a row (ignores single spikes)
    if (devA > STILL_ACCEL_DEV || devG > STILL_GYRO_DEV) bad++;
    else bad = 0;

    if (bad >= 3) {
      bad = 0;
      if (!restartOnMove) return false;
      stillSince = millis();
      mx = ax; my = ay; mz = az; gmx = gx; gmy = gy; gmz = gz;   // re-settle baseline
    }

    unsigned long held = millis() - stillSince;
    if (held >= holdMs) return true;

    // never freeze forever
    if (restartOnMove && millis() - beginMs > STILL_GIVE_UP_MS) return true;

    delay(10);
  }
}

// Calibrates level + gyro offsets. Returns false if the car moved while calibrating.
bool calibrate() {
  lcd.clear();
  lcd.print("Starting");

  writeMPU(0x6B, 0x00); // wake
  writeMPU(0x1B, 0x18); // gyro +/-2000 dps
  writeMPU(0x1C, 0x00); // accel +/-2g
  delay(100);

  float sax = 0, say = 0, saz = 0, sgx = 0, sgy = 0, sgz = 0;
  float minMag = 9, maxMag = 0;
  float gmin[3] = {999, 999, 999}, gmax[3] = {-999, -999, -999};
  int n = 0;

  for (int i = 0; i < 250; i++) {
    float ax, ay, az, gx, gy, gz;
    if (readIMU(ax, ay, az, gx, gy, gz)) {
      sax += ax; say += ay; saz += az;
      sgx += gx; sgy += gy; sgz += gz;
      float m = sqrt(ax * ax + ay * ay + az * az);
      if (m < minMag) minMag = m;
      if (m > maxMag) maxMag = m;
      float g[3] = {gx, gy, gz};
      for (int k = 0; k < 3; k++) {
        if (g[k] < gmin[k]) gmin[k] = g[k];
        if (g[k] > gmax[k]) gmax[k] = g[k];
      }
      n++;
    }
    delay(4);
  }

  if (n < 200) return false;
  if (maxMag - minMag > 0.15) return false;
  for (int k = 0; k < 3; k++) if (gmax[k] - gmin[k] > 20.0) return false;

  gOffX = sgx / n; gOffY = sgy / n; gOffZ = sgz / n;
  float ax = sax / n, ay = say / n, az = saz / n;
  float m = sqrt(ax * ax + ay * ay + az * az);
  if (m < 0.3) return false;
  upX = ax / m; upY = ay / m; upZ = az / m;

  ux = upX; uy = upY; uz = upZ;
  tilt = 0; accTilt = 0;
  heading = 0; headingInt = 0;
  lastUs = micros();
  return true;
}

// ---------- The run ----------
void climbRamp() {
  lcd.clear();
  lcd.print("Moving");

  heading = 0;
  headingInt = 0;
  lastUs = micros();

  unsigned long start = millis();
  unsigned long lastLCD = 0;
  unsigned long levelSince = 0;
  bool levelTiming = false;
  bool climbed = false;
  float inclineSec = 0;
  float peak = 0;
  float angleSmooth = 0;   // lightly smoothed tilt (ignores short jolts)
  float angleMax = 0;      // ramp angle shown on the LCD

  while (true) {
    unsigned long now = millis();
    updateIMU();

    float scale = 0.55 + 0.45 * (float)(now - start) / SOFT_START_MS;
    scale = constrain(scale, 0.55, 1.0);
    if (climbed && peak > RAMP_ENTER_DEG && tilt < peak * 0.6) scale = min(scale, CREST_SPEED_SCALE);
    driveHeading(scale);

    if (now - start >= DETECT_DELAY_MS) {
      angleSmooth += (dtSec / (0.15 + dtSec)) * (tilt - angleSmooth);
      if (tilt >= RAMP_ENTER_DEG) {
        // climbing: count the time and remember the steepest angle
        inclineSec += dtSec;
        if (tilt > peak) peak = tilt;
        if (angleSmooth > angleMax) angleMax = angleSmooth;
        levelTiming = false;
        if (inclineSec >= MIN_CLIMB_SEC) climbed = true;
      } else if (tilt <= TOP_LEVEL_DEG) {
        if (!levelTiming) { levelTiming = true; levelSince = now; }
        if (now - levelSince >= LEVEL_HOLD_MS) {
          if (climbed) {
            // real climb, then level ground again = flat top
            brake();
            lcd.clear();
            lcd.setCursor(0, 0);
            lcd.print("Angle is "); lcd.print(angleMax, 1); lcd.print((char)223);
            unsigned long pauseStart = millis();
            while (millis() - pauseStart < PAUSE_MS) {
              unsigned long remaining = PAUSE_MS - (millis() - pauseStart);
              lcd.setCursor(0, 1);
              lcd.print((remaining + 999) / 1000); lcd.print("s   ");
              delay(80);
            }
            return;
          } else {
            // level again before a real climb: it was just a bump, forget it
            inclineSec = 0;
            peak = 0;
            angleMax = 0;
          }
        }
      } else {
        levelTiming = false;   // in-between angle
      }
    }

    delay(5);
  }
}

void spin360() {
  lcd.clear();
  lcd.print("Moving");

  float turned = 0.0;
  int speed = SPIN_SPEED;
  unsigned long start = millis();
  lastUs = micros();

  driveLeft(speed);
  driveRight(-speed);

  while (turned < SPIN_TARGET_DEG - SPIN_STOP_EARLY_DEG && millis() - start < SPIN_TIMEOUT_MS) {
    updateIMU();
    turned += fabs(yawRate) * dtSec;

    int wanted = (turned < SPIN_SLOWDOWN_AT_DEG) ? SPIN_SPEED : SPIN_FINAL_SPEED;
    if (wanted != speed) {
      speed = wanted;
      driveLeft(speed);
      driveRight(-speed);
    }
    delay(2);
  }
  brake();
  heading = 0;
  headingInt = 0;
}

void setup() {
  digitalWrite(LEFT_PWM_PIN, LOW);
  digitalWrite(LEFT_DIRECTION_PIN, LOW);
  digitalWrite(RIGHT_PWM_PIN, LOW);
  digitalWrite(RIGHT_DIRECTION_PIN, LOW);
  pinMode(LEFT_PWM_PIN, OUTPUT);
  pinMode(LEFT_DIRECTION_PIN, OUTPUT);
  pinMode(RIGHT_PWM_PIN, OUTPUT);
  pinMode(RIGHT_DIRECTION_PIN, OUTPUT);
  stopMotors();

  lcd.begin(16, 2);
  Wire.begin();
  Wire.setClock(100000);
#ifdef WIRE_HAS_TIMEOUT
  Wire.setWireTimeout(3000, true);
#endif
  writeMPU(0x6B, 0x00);   // wake the MPU so it can be read while waiting
  delay(100);

  // Motors stay OFF until the car has been set down and left still.
  bool ready = false;
  while (!ready) {
    holdStill(2000, "Starting", true);   // wait until it is still on the ground
    if (!calibrate()) {                         // moved during calibration -> start over
      lcd.clear();
      lcd.print("Starting");
      delay(700);
      continue;
    }
    ready = holdStill(2000, "Starting", false);  // movement cancels the countdown
  }

  climbRamp();   // drive, climb, stop on the flat top, 4 second pause
  spin360();     // 360 turn

  lastUs = micros();   // LCD keeps showing "Moving"
}

void loop() {
  updateIMU();
  driveHeading(1.0);
  delay(5);
}



