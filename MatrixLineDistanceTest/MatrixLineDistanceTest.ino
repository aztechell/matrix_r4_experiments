#include <MatrixMiniR4.h>

const uint8_t BATTERY_CELLS = 2;
const float WHEEL_DIAMETER_MM = 65.0;
const bool LEFT_MOTOR_REVERSED = false;
const bool RIGHT_MOTOR_REVERSED = true;
const int STEERING_SIGN = 1;

const long TEST_DISTANCE_MM = 1000;
const int LINE_MAX_SPEED_MM_S = 250;

const float DEFAULT_LINE_ACCEL_MM_S2 = 1200.0;
const float DEFAULT_LINE_JERK_MM_S3 = 18000.0;

const float LINE_KP = 7.0;
const float LINE_KI = 0.0;
const float LINE_KD = 18.0;
const float LINE_THRESHOLD = 30.0;
const float LINE_INTEGRAL_LIMIT = 60.0;
const int LINE_MAX_CORRECTION = 35;

const float DRIVE_STOP_TOLERANCE_MM = 2.0;
const int CONTROL_DT_MS = 20;
const unsigned long STOP_STABLE_MS = 120;
const unsigned long STOP_MAX_WAIT_MS = 800;

const uint8_t SENSOR_COUNT = 10;
const float SENSOR_WEIGHTS[SENSOR_COUNT] = {
  -4.5, -3.5, -2.5, -1.5, -0.5,
   0.5,  1.5,  2.5,  3.5,  4.5
};

uint8_t sensors[SENSOR_COUNT];
float lastLineError = 0.0;
float lineIntegral = 0.0;
bool hadLine = false;

enum DriveLineResult {
  DRIVE_LINE_DONE,
  DRIVE_LINE_LOST,
  DRIVE_LINE_TIMEOUT,
  DRIVE_LINE_STOPPED
};

struct LineState {
  bool online;
  float error;
  uint8_t width;
};

void setup() {
  MiniR4.begin();
  MiniR4.PWR.setBattCell(BATTERY_CELLS);

  MiniR4.M1.setReverse(LEFT_MOTOR_REVERSED);
  MiniR4.M2.setReverse(RIGHT_MOTOR_REVERSED);
  stopDrive(true);

  MiniR4.I2C0.MXLineTracer.begin();  // MS-018 on A3 / I2C0.
}

void loop() {
  static bool testDone = false;

  if (testDone) {
    return;
  }

  stopDrive(true);
  waitStartButtonWithVoltage();

  DriveLineResult result = driveLineMm(TEST_DISTANCE_MM, LINE_MAX_SPEED_MM_S);
  showResult(result);

  testDone = true;
}

DriveLineResult driveLineMm(long distanceMm, int maxSpeedMmS) {
  return driveLineMm(distanceMm, maxSpeedMmS, DEFAULT_LINE_ACCEL_MM_S2, DEFAULT_LINE_JERK_MM_S3);
}

DriveLineResult driveLineMm(long distanceMm, int maxSpeedMmS, float accelMmS2, float jerkMmS3) {
  if (distanceMm == 0) {
    return DRIVE_LINE_DONE;
  }

  float targetMm = absFloat((float)distanceMm);
  int direction = distanceMm > 0 ? 1 : -1;

  maxSpeedMmS = maxInt(absInt(maxSpeedMmS), 1);
  accelMmS2 = maxFloat(accelMmS2, 1.0);
  jerkMmS3 = maxFloat(jerkMmS3, 1.0);

  MiniR4.M1.resetCounter();
  MiniR4.M2.resetCounter();
  MiniR4.M1.setBrake(false);
  MiniR4.M2.setBrake(false);
  delay(50);

  resetLinePid();

  unsigned long startTime = millis();
  unsigned long lastMs = startTime;
  long lastLeftDeg = absLong(MiniR4.M1.getDegrees());
  long lastRightDeg = absLong(MiniR4.M2.getDegrees());
  float targetSpeed = 0.0;
  float targetAccel = 0.0;
  float motorPower = 0.0;

  while (millis() - startTime < driveTimeoutMsByMm(targetMm, maxSpeedMmS, accelMmS2, jerkMmS3)) {
    unsigned long now = millis();
    unsigned long dtMs = now - lastMs;
    if (dtMs == 0) {
      dtMs = 1;
    }

    float dtS = (float)dtMs / 1000.0;
    long leftDeg = absLong(MiniR4.M1.getDegrees());
    long rightDeg = absLong(MiniR4.M2.getDegrees());
    float leftMm = degreesToMm(leftDeg);
    float rightMm = degreesToMm(rightDeg);
    float averageMm = (leftMm + rightMm) / 2.0;
    float remainingMm = targetMm - averageMm;

    if (remainingMm <= DRIVE_STOP_TOLERANCE_MM) {
      smartStopDrive();
      return DRIVE_LINE_DONE;
    }

    if (isButtonPressed()) {
      smartStopDrive();
      return DRIVE_LINE_STOPPED;
    }

    LineState line = readLine();
    if (!line.online) {
      smartStopDrive();
      return DRIVE_LINE_LOST;
    }

    float leftSpeedMmS = degreesToMm(absLong(leftDeg - lastLeftDeg)) / dtS;
    float rightSpeedMmS = degreesToMm(absLong(rightDeg - lastRightDeg)) / dtS;
    float averageSpeedMmS = (leftSpeedMmS + rightSpeedMmS) / 2.0;
    float stopDistance = sCurveStopDistance(targetSpeed, targetAccel, accelMmS2, jerkMmS3);
    float desiredAccel = 0.0;

    if (remainingMm <= stopDistance + DRIVE_STOP_TOLERANCE_MM) {
      desiredAccel = -accelMmS2;
    } else if (targetSpeed < maxSpeedMmS) {
      desiredAccel = accelMmS2;
    }

    targetAccel = approachFloat(targetAccel, desiredAccel, jerkMmS3 * dtS);
    targetAccel = constrain(targetAccel, -accelMmS2, accelMmS2);
    targetSpeed += targetAccel * dtS;

    if (targetSpeed >= maxSpeedMmS) {
      targetSpeed = maxSpeedMmS;
      if (targetAccel > 0.0) {
        targetAccel = 0.0;
      }
    } else if (targetSpeed <= 0.0) {
      targetSpeed = 0.0;
      if (targetAccel < 0.0) {
        targetAccel = 0.0;
      }
    }

    motorPower = updateMotorPower(motorPower, targetSpeed, averageSpeedMmS, (float)maxSpeedMmS, dtS);

    int baseCommand = powerCommand(motorPower);
    int correction = lineCorrection(line.error);

    setDriveSpeed(
      direction * (baseCommand + correction),
      direction * (baseCommand - correction)
    );

    lastLeftDeg = leftDeg;
    lastRightDeg = rightDeg;
    lastMs = now;
    delay(CONTROL_DT_MS);
  }

  smartStopDrive();
  return DRIVE_LINE_TIMEOUT;
}

LineState readLine() {
  LineState line;
  line.online = MiniR4.I2C0.MXLineTracer.getAllSensors(sensors);
  line.error = 0.0;
  line.width = 0;

  if (!line.online) {
    return line;
  }

  float weightedSum = 0.0;
  float total = 0.0;

  for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
    float dark = 100.0 - sensors[i];
    if (dark > LINE_THRESHOLD) {
      weightedSum += dark * SENSOR_WEIGHTS[i];
      total += dark;
      line.width++;
    }
  }

  if (total <= 0.0) {
    line.online = false;
    return line;
  }

  line.error = weightedSum / total;
  return line;
}

int lineCorrection(float error) {
  float derivative = hadLine ? error - lastLineError : 0.0;

  lineIntegral += error;
  lineIntegral = constrain(lineIntegral, -LINE_INTEGRAL_LIMIT, LINE_INTEGRAL_LIMIT);

  float correction = STEERING_SIGN * (LINE_KP * error + LINE_KI * lineIntegral + LINE_KD * derivative);
  correction = constrain(correction, -LINE_MAX_CORRECTION, LINE_MAX_CORRECTION);

  lastLineError = error;
  hadLine = true;

  return (int)round(correction);
}

void resetLinePid() {
  lastLineError = 0.0;
  lineIntegral = 0.0;
  hadLine = false;
}

unsigned long driveTimeoutMsByMm(float distanceMm, float maxSpeedMmS, float accelMmS2, float jerkMmS3) {
  unsigned long minimumTime = 2500;
  unsigned long maximumTime = 15000;
  float cruiseTimeMs = distanceMm * 1000.0 / maxSpeedMmS;
  float rampTimeMs = maxSpeedMmS * 1000.0 / accelMmS2;
  float jerkTimeMs = accelMmS2 * 1000.0 / jerkMmS3;
  unsigned long estimatedTime = (unsigned long)(1500.0 + cruiseTimeMs + rampTimeMs * 2.0 + jerkTimeMs * 4.0);
  return constrain(estimatedTime, minimumTime, maximumTime);
}

float degreesToMm(long degrees) {
  float wheelCircumferenceMm = WHEEL_DIAMETER_MM * 3.1415926;
  return (float)degrees * wheelCircumferenceMm / 360.0;
}

float updateMotorPower(float power, float targetSpeedMmS, float actualSpeedMmS, float maxSpeedMmS, float dtS) {
  if (targetSpeedMmS <= 0.0) {
    return 0.0;
  }

  float speedError = targetSpeedMmS - actualSpeedMmS;
  power += speedError * 100.0 * dtS / maxSpeedMmS;

  return constrain(power, 0.0, 100.0);
}

float sCurveStopDistance(float speedMmS, float accelMmS2, float maxAccelMmS2, float jerkMmS3) {
  if (speedMmS <= 0.0) {
    return 0.0;
  }

  float brakeDistance = speedMmS * speedMmS / (2.0 * maxAccelMmS2);
  float accelChangeTime = (maxAccelMmS2 + maxFloat(accelMmS2, 0.0)) / jerkMmS3;
  float jerkReserve = speedMmS * accelChangeTime;

  return brakeDistance + jerkReserve;
}

float approachFloat(float current, float target, float maxStep) {
  if (current < target) {
    current += maxStep;
    if (current > target) {
      current = target;
    }
  } else if (current > target) {
    current -= maxStep;
    if (current < target) {
      current = target;
    }
  }

  return current;
}

int powerCommand(float power) {
  if (power <= 0.0) {
    return 0;
  }

  return constrain((int)(power + 0.5), 0, 100);
}

void setDriveSpeed(int leftSpeed, int rightSpeed) {
  MiniR4.M1.setSpeed(constrain(leftSpeed, -100, 100));
  MiniR4.M2.setSpeed(constrain(rightSpeed, -100, 100));
}

void stopDrive(bool brake) {
  MiniR4.M1.setSpeed(0);
  MiniR4.M2.setSpeed(0);
  MiniR4.M1.setBrake(brake);
  MiniR4.M2.setBrake(brake);
}

void smartStopDrive() {
  MiniR4.M1.setSpeed(0);
  MiniR4.M2.setSpeed(0);
  MiniR4.M1.setBrake(true);
  MiniR4.M2.setBrake(true);

  long lastLeftDeg = MiniR4.M1.getDegrees();
  long lastRightDeg = MiniR4.M2.getDegrees();
  unsigned long startTime = millis();
  unsigned long stableStart = millis();

  while (millis() - startTime < STOP_MAX_WAIT_MS) {
    delay(CONTROL_DT_MS);

    long leftDeg = MiniR4.M1.getDegrees();
    long rightDeg = MiniR4.M2.getDegrees();
    long leftDelta = absLong(leftDeg - lastLeftDeg);
    long rightDelta = absLong(rightDeg - lastRightDeg);

    lastLeftDeg = leftDeg;
    lastRightDeg = rightDeg;

    if (leftDelta == 0 && rightDelta == 0) {
      if (millis() - stableStart >= STOP_STABLE_MS) {
        break;
      }
    } else {
      stableStart = millis();
    }
  }

  stopDrive(true);
}

void waitStartButtonWithVoltage() {
  while (!isButtonPressed()) {
    showVoltage();
    delay(200);
  }

  delay(200);

  while (isButtonPressed()) {
    showVoltage();
    delay(50);
  }

  MiniR4.OLED.clearDisplay();
  MiniR4.OLED.setTextColor(SSD1306_WHITE);
  MiniR4.OLED.setTextSize(1);
  MiniR4.OLED.setCursor(0, 0);
  MiniR4.OLED.print("RUN");
  MiniR4.OLED.display();
}

void showVoltage() {
  float voltage = MiniR4.PWR.getBattVoltage();
  String text = String(voltage, 1) + "V";

  MiniR4.OLED.clearDisplay();
  MiniR4.OLED.setTextColor(SSD1306_WHITE);
  drawCenteredText(text, 2);
  MiniR4.OLED.display();
}

void showResult(DriveLineResult result) {
  MiniR4.OLED.clearDisplay();
  MiniR4.OLED.setTextColor(SSD1306_WHITE);
  MiniR4.OLED.setTextSize(2);
  MiniR4.OLED.setCursor(0, 0);

  if (result == DRIVE_LINE_DONE) {
    MiniR4.OLED.print("DONE");
  } else if (result == DRIVE_LINE_LOST) {
    MiniR4.OLED.print("LOST");
  } else if (result == DRIVE_LINE_STOPPED) {
    MiniR4.OLED.print("STOP");
  } else {
    MiniR4.OLED.print("TIME");
  }

  MiniR4.OLED.display();
}

void drawCenteredText(String text, int textSize) {
  MiniR4.OLED.setTextSize(textSize);

  int16_t x1;
  int16_t y1;
  uint16_t w;
  uint16_t h;
  MiniR4.OLED.getTextBounds(text, 0, 0, &x1, &y1, &w, &h);

  int x = (MiniR4.OLED.width() - w) / 2;
  int y = (MiniR4.OLED.height() - h) / 2;

  MiniR4.OLED.setCursor(max(0, x), max(0, y));
  MiniR4.OLED.print(text);
}

bool isButtonPressed() {
  return MiniR4.BTN_UP.getState() || MiniR4.BTN_DOWN.getState();
}

float maxFloat(float a, float b) {
  return a > b ? a : b;
}

int maxInt(int a, int b) {
  return a > b ? a : b;
}

float absFloat(float value) {
  return value < 0.0 ? -value : value;
}

int absInt(int value) {
  return value < 0 ? -value : value;
}

long absLong(long value) {
  return value < 0 ? -value : value;
}
