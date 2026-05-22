#include <MatrixMiniR4.h>

const uint8_t BATTERY_CELLS = 2;
const float WHEEL_DIAMETER_MM = 65.0;
const float WHEEL_BASE_MM = 142.0;
const bool LEFT_MOTOR_REVERSED = false;
const bool RIGHT_MOTOR_REVERSED = true;

const float DEFAULT_DRIVE_ACCEL_MM_S2 = 2000.0;
const float DEFAULT_DRIVE_JERK_MM_S3 = 35000.0;
const float DEFAULT_TURN_ACCEL_DEG_S2 = 720.0;
const float DEFAULT_TURN_JERK_DEG_S3 = 10000.0;

const float DRIVE_SYNC_KP = 0.35;
const float DRIVE_STOP_TOLERANCE_MM = 1.0;

struct DriveTiming {
  int controlPeriodMs;
  unsigned long stopStableMs;
  unsigned long stopMaxWaitMs;
};

const DriveTiming DRIVE = {
  10,
  120,
  800
};

void setup() {
  MiniR4.begin();
  MiniR4.PWR.setBattCell(BATTERY_CELLS);

  MiniR4.M1.setReverse(LEFT_MOTOR_REVERSED);
  MiniR4.M2.setReverse(RIGHT_MOTOR_REVERSED);
}

void loop() {
  static bool testDone = false;

  if (testDone) {
    return;
  }

  stopDrive(true);
  waitStartButtonWithVoltage();
  driveMm(500, 300);
  turnDeg(90, 180);
  stopDrive(true);
  testDone = true;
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

bool isButtonPressed() {
  return MiniR4.BTN_UP.getState() || MiniR4.BTN_DOWN.getState();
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

void driveMm(long distanceMm, int maxSpeedMmS) {
  driveMm(distanceMm, maxSpeedMmS, DEFAULT_DRIVE_ACCEL_MM_S2);
}

void driveMm(long distanceMm, int maxSpeedMmS, float accelMmS2) {
  driveMm(distanceMm, maxSpeedMmS, accelMmS2, DEFAULT_DRIVE_JERK_MM_S3);
}

void driveMm(long distanceMm, int maxSpeedMmS, float accelMmS2, float jerkMmS3) {
  if (distanceMm == 0) {
    return;
  }

  moveTankMm((float)distanceMm, (float)distanceMm, (float)absInt(maxSpeedMmS), accelMmS2, jerkMmS3);
}

void turnDeg(float angleDeg, int maxAngularSpeedDegS) {
  turnDeg(angleDeg, maxAngularSpeedDegS, DEFAULT_TURN_ACCEL_DEG_S2);
}

void turnDeg(float angleDeg, int maxAngularSpeedDegS, float accelDegS2) {
  turnDeg(angleDeg, maxAngularSpeedDegS, accelDegS2, DEFAULT_TURN_JERK_DEG_S3);
}

void turnDeg(float angleDeg, int maxAngularSpeedDegS, float accelDegS2, float jerkDegS3) {
  if (angleDeg == 0.0) {
    return;
  }

  float wheelDistanceMm = WHEEL_BASE_MM * 3.1415926 * absFloat(angleDeg) / 360.0;
  float wheelSpeedMmS = WHEEL_BASE_MM * 3.1415926 * absFloat((float)maxAngularSpeedDegS) / 360.0;
  float wheelAccelMmS2 = WHEEL_BASE_MM * 3.1415926 * absFloat(accelDegS2) / 360.0;
  float wheelJerkMmS3 = WHEEL_BASE_MM * 3.1415926 * absFloat(jerkDegS3) / 360.0;
  int turnDirection = angleDeg > 0.0 ? 1 : -1;

  moveTankMm(
    turnDirection * wheelDistanceMm,
    -turnDirection * wheelDistanceMm,
    wheelSpeedMmS,
    wheelAccelMmS2,
    wheelJerkMmS3
  );
}

void moveTankMm(float leftDistanceMm, float rightDistanceMm, float maxSpeedMmS, float accelMmS2, float jerkMmS3) {
  float leftTargetMm = absFloat(leftDistanceMm);
  float rightTargetMm = absFloat(rightDistanceMm);
  float targetMm = maxFloat(leftTargetMm, rightTargetMm);

  if (targetMm <= 0.0) {
    return;
  }

  int leftDirection = leftDistanceMm >= 0.0 ? 1 : -1;
  int rightDirection = rightDistanceMm >= 0.0 ? 1 : -1;
  maxSpeedMmS = maxFloat(maxSpeedMmS, 1.0);
  accelMmS2 = maxFloat(accelMmS2, 1.0);
  jerkMmS3 = maxFloat(jerkMmS3, 1.0);

  MiniR4.M1.resetCounter();
  MiniR4.M2.resetCounter();
  delay(50);

  unsigned long startTime = millis();
  unsigned long lastMs = startTime;
  long lastLeftDeg = absLong(MiniR4.M1.getDegrees());
  long lastRightDeg = absLong(MiniR4.M2.getDegrees());
  float targetSpeed = 0.0;
  float targetAccel = 0.0;
  float leftPower = 0.0;
  float rightPower = 0.0;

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
      break;
    }

    float leftSpeedMmS = degreesToMm(absLong(leftDeg - lastLeftDeg)) / dtS;
    float rightSpeedMmS = degreesToMm(absLong(rightDeg - lastRightDeg)) / dtS;
    float speedLimit = speedLimitByRemainingDistance(remainingMm, targetAccel, maxSpeedMmS, accelMmS2, jerkMmS3);
    float desiredAccel = constrain((speedLimit - targetSpeed) / dtS, -accelMmS2, accelMmS2);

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

    float syncErrorMm = leftMm - rightMm;
    float syncCorrection = syncErrorMm * DRIVE_SYNC_KP;

    leftPower = updateMotorPower(leftPower, targetSpeed, leftSpeedMmS, maxSpeedMmS, dtS);
    rightPower = updateMotorPower(rightPower, targetSpeed, rightSpeedMmS, maxSpeedMmS, dtS);

    setDriveSpeed(
      leftDirection * powerCommand(leftPower - syncCorrection),
      rightDirection * powerCommand(rightPower + syncCorrection)
    );

    lastLeftDeg = leftDeg;
    lastRightDeg = rightDeg;
    lastMs = now;
    delay(DRIVE.controlPeriodMs);
  }

  smartStopDrive();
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

float speedLimitByRemainingDistance(float remainingMm, float currentAccelMmS2, float maxSpeedMmS, float accelMmS2, float jerkMmS3) {
  if (remainingMm <= 0.0) {
    return 0.0;
  }

  float lowSpeed = 0.0;
  float highSpeed = maxSpeedMmS;

  for (int i = 0; i < 20; i++) {
    float midSpeed = (lowSpeed + highSpeed) / 2.0;
    float stopDistance = sCurveStopDistance(midSpeed, currentAccelMmS2, accelMmS2, jerkMmS3);

    if (stopDistance <= remainingMm) {
      lowSpeed = midSpeed;
    } else {
      highSpeed = midSpeed;
    }
  }

  return lowSpeed;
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

  while (millis() - startTime < DRIVE.stopMaxWaitMs) {
    delay(DRIVE.controlPeriodMs);

    long leftDeg = MiniR4.M1.getDegrees();
    long rightDeg = MiniR4.M2.getDegrees();
    long leftDelta = absLong(leftDeg - lastLeftDeg);
    long rightDelta = absLong(rightDeg - lastRightDeg);

    lastLeftDeg = leftDeg;
    lastRightDeg = rightDeg;

    if (leftDelta == 0 && rightDelta == 0) {
      if (millis() - stableStart >= DRIVE.stopStableMs) {
        break;
      }
    } else {
      stableStart = millis();
    }
  }

  stopDrive(true);
}

float maxFloat(float a, float b) {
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
