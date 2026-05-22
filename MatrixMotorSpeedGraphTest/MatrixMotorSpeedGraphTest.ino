#include <MatrixMiniR4.h>

const bool LEFT_MOTOR_REVERSED = false;
const bool RIGHT_MOTOR_REVERSED = true;
const uint8_t BATTERY_CELLS = 2;

const int SERIAL_BAUD = 115200;

const int POWER_START = 0;
const int POWER_END = 100;
const int POWER_STEP = 5;

const unsigned long SETTLE_MS = 1000;
const unsigned long SAMPLE_MS = 1500;

struct SpeedSample {
  float leftDegPerSec;
  float rightDegPerSec;
};

void setup() {
  Serial.begin(SERIAL_BAUD);

  MiniR4.begin();
  MiniR4.PWR.setBattCell(BATTERY_CELLS);

  MiniR4.M1.setReverse(LEFT_MOTOR_REVERSED);
  MiniR4.M2.setReverse(RIGHT_MOTOR_REVERSED);

  stopDrive(true);
  waitStartButtonWithVoltage();
  runPowerSpeedTest();
  stopDrive(true);
  showDone();
}

void loop() {
}

void runPowerSpeedTest() {
  Serial.println("power,left_deg_s,right_deg_s,avg_deg_s,battery_v");

  for (int power = POWER_START; power <= POWER_END; power += POWER_STEP) {
    showNumber(power);

    SpeedSample sample = measureSpeedAtPower(power);
    float averageDegPerSec = (sample.leftDegPerSec + sample.rightDegPerSec) / 2.0;
    float batteryVoltage = MiniR4.PWR.getBattVoltage();

    Serial.print(power);
    Serial.print(",");
    Serial.print(sample.leftDegPerSec, 1);
    Serial.print(",");
    Serial.print(sample.rightDegPerSec, 1);
    Serial.print(",");
    Serial.print(averageDegPerSec, 1);
    Serial.print(",");
    Serial.println(batteryVoltage, 2);
  }
}

SpeedSample measureSpeedAtPower(int power) {
  power = constrain(power, 0, 100);

  setDriveSpeed(power, power);
  delay(SETTLE_MS);

  MiniR4.M1.resetCounter();
  MiniR4.M2.resetCounter();
  delay(SAMPLE_MS);

  long leftDeg = absLong(MiniR4.M1.getDegrees());
  long rightDeg = absLong(MiniR4.M2.getDegrees());

  SpeedSample sample;
  sample.leftDegPerSec = (float)leftDeg * 1000.0 / (float)SAMPLE_MS;
  sample.rightDegPerSec = (float)rightDeg * 1000.0 / (float)SAMPLE_MS;

  return sample;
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

void showNumber(int value) {
  MiniR4.OLED.clearDisplay();
  MiniR4.OLED.setTextColor(SSD1306_WHITE);
  drawCenteredText(String(value), 3);
  MiniR4.OLED.display();
}

void showDone() {
  MiniR4.OLED.clearDisplay();
  MiniR4.OLED.setTextColor(SSD1306_WHITE);
  drawCenteredText("0", 3);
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

long absLong(long value) {
  return value < 0 ? -value : value;
}
