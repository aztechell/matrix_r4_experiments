#include <MatrixMiniR4.h>

const uint8_t BATTERY_CELLS = 2;
const float WHEEL_DIAMETER_MM = 65.0;
const float WHEEL_BASE_MM = 142.0;
const bool LEFT_MOTOR_REVERSED = false;
const bool RIGHT_MOTOR_REVERSED = true;

const int DRIVE_MIN_CMD = 12;
const float DEFAULT_DRIVE_RAMP_MM = 120.0;
const float DEFAULT_TURN_RAMP_MM = 60.0;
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
  driveMm(500, 40);
  turnDeg(90, 40);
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

void driveMm(long distanceMm, int maxCmd) {
  driveMm(distanceMm, maxCmd, DEFAULT_DRIVE_RAMP_MM);
}

void driveMm(long distanceMm, int maxCmd, float rampMm) {
  if (distanceMm == 0) {
    return;
  }

  moveTankMm((float)distanceMm, (float)distanceMm, absInt(maxCmd), rampMm);
}

void turnDeg(float angleDeg, int maxCmd) {
  turnDeg(angleDeg, maxCmd, DEFAULT_TURN_RAMP_MM);
}

void turnDeg(float angleDeg, int maxCmd, float rampMm) {
  if (angleDeg == 0.0) {
    return;
  }

  float wheelDistanceMm = WHEEL_BASE_MM * 3.1415926 * absFloat(angleDeg) / 360.0;
  int turnDirection = angleDeg > 0.0 ? 1 : -1;

  moveTankMm(
    turnDirection * wheelDistanceMm,
    -turnDirection * wheelDistanceMm,
    absInt(maxCmd),
    rampMm
  );
}

void moveTankMm(float leftDistanceMm, float rightDistanceMm, int maxCmd, float rampMm) {
  float leftTargetMm = absFloat(leftDistanceMm);
  float rightTargetMm = absFloat(rightDistanceMm);
  float targetMm = maxFloat(leftTargetMm, rightTargetMm);

  if (targetMm <= 0.0) {
    return;
  }

  int leftDirection = leftDistanceMm >= 0.0 ? 1 : -1;
  int rightDirection = rightDistanceMm >= 0.0 ? 1 : -1;
  maxCmd = constrain(maxCmd, 1, 100);
  rampMm = maxFloat(rampMm, 1.0);

  MiniR4.M1.resetCounter();
  MiniR4.M2.resetCounter();
  delay(50);

  unsigned long startTime = millis();

  while (millis() - startTime < driveTimeoutMsByMm(targetMm, maxCmd)) {
    long leftDeg = absLong(MiniR4.M1.getDegrees());
    long rightDeg = absLong(MiniR4.M2.getDegrees());
    float leftMm = degreesToMm(leftDeg);
    float rightMm = degreesToMm(rightDeg);
    float averageMm = (leftMm + rightMm) / 2.0;
    float remainingMm = targetMm - averageMm;

    if (remainingMm <= DRIVE_STOP_TOLERANCE_MM) {
      break;
    }

    float baseCmd = smoothstepCommand(averageMm, remainingMm, maxCmd, rampMm);
    float syncErrorMm = leftMm - rightMm;
    float syncCorrection = syncErrorMm * DRIVE_SYNC_KP;

    setDriveSpeed(
      leftDirection * powerCommand(baseCmd - syncCorrection),
      rightDirection * powerCommand(baseCmd + syncCorrection)
    );

    delay(DRIVE.controlPeriodMs);
  }

  smartStopDrive();
}

unsigned long driveTimeoutMsByMm(float distanceMm, int maxCmd) {
  float commandScale = maxFloat((float)maxCmd / 40.0, 0.25);
  unsigned long estimatedTime = (unsigned long)(3000.0 + distanceMm * 20.0 / commandScale);
  return constrain(estimatedTime, 3000, 20000);
}

float smoothstepCommand(float traveledMm, float remainingMm, int maxCmd, float rampMm) {
  float minCmd = minFloat((float)DRIVE_MIN_CMD, (float)maxCmd);
  float accelT = constrain(traveledMm / rampMm, 0.0, 1.0);
  float decelT = constrain(remainingMm / rampMm, 0.0, 1.0);
  float shape = minFloat(smoothstep(accelT), smoothstep(decelT));

  return minCmd + ((float)maxCmd - minCmd) * shape;
}

float smoothstep(float t) {
  return t * t * (3.0 - 2.0 * t);
}

float degreesToMm(long degrees) {
  float wheelCircumferenceMm = WHEEL_DIAMETER_MM * 3.1415926;
  return (float)degrees * wheelCircumferenceMm / 360.0;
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

float minFloat(float a, float b) {
  return a < b ? a : b;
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
