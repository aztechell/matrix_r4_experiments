#include <MatrixMiniR4.h>

const uint8_t BATTERY_CELLS = 2;

const bool LEFT_MOTOR_REVERSED = false;
const bool RIGHT_MOTOR_REVERSED = true;
const int STEERING_SIGN = 1;

const int BASE_SPEED = 30;
const int MAX_SPEED = 55;

const float KP = 7.0;
const float KI = 0.0;
const float KD = 18.0;

const float LINE_THRESHOLD = 30.0;
const float INTEGRAL_LIMIT = 60.0;
const unsigned long CONTROL_DT_MS = 20;

const uint8_t SENSOR_COUNT = 10;
const float SENSOR_WEIGHTS[SENSOR_COUNT] = {
  -4.5, -3.5, -2.5, -1.5, -0.5,
   0.5,  1.5,  2.5,  3.5,  4.5
};

uint8_t sensors[SENSOR_COUNT];
float lastError = 0.0;
float integral = 0.0;
bool hadLine = false;
bool running = false;
unsigned long lastControlMs = 0;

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
  if (!running) {
    stopDrive(true);
    waitStartButton();
    resetPid();
    running = true;
  }

  if (isButtonPressed()) {
    stopDrive(true);
    showStopped();
    waitButtonRelease();
    running = false;
    return;
  }

  unsigned long now = millis();
  if (now - lastControlMs < CONTROL_DT_MS) {
    return;
  }
  lastControlMs = now;

  LineState line = readLine();
  if (!followLine(line)) {
    stopDrive(true);
    showLostLine();
    delay(400);
    running = false;
  }
}

void waitStartButton() {
  while (!isButtonPressed()) {
    showReady();
    delay(200);
  }

  delay(150);

  while (isButtonPressed()) {
    showReady();
    delay(30);
  }

  MiniR4.OLED.clearDisplay();
  MiniR4.OLED.setTextColor(SSD1306_WHITE);
  MiniR4.OLED.setTextSize(1);
  MiniR4.OLED.setCursor(0, 0);
  MiniR4.OLED.print("RUN");
  MiniR4.OLED.display();
}

void waitButtonRelease() {
  while (isButtonPressed()) {
    delay(30);
  }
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

bool followLine(LineState line) {
  if (!line.online) {
    integral = 0.0;
    hadLine = false;
    return false;
  }

  float derivative = hadLine ? (line.error - lastError) : 0.0;
  integral += line.error;
  integral = constrain(integral, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);

  float correction = STEERING_SIGN * (KP * line.error + KI * integral + KD * derivative);

  int leftSpeed = round(BASE_SPEED + correction);
  int rightSpeed = round(BASE_SPEED - correction);

  setDriveSpeed(leftSpeed, rightSpeed);

  lastError = line.error;
  hadLine = true;
  return true;
}

void resetPid() {
  lastError = 0.0;
  integral = 0.0;
  hadLine = false;
  lastControlMs = millis();
}

void setDriveSpeed(int leftSpeed, int rightSpeed) {
  leftSpeed = constrain(leftSpeed, -MAX_SPEED, MAX_SPEED);
  rightSpeed = constrain(rightSpeed, -MAX_SPEED, MAX_SPEED);

  MiniR4.M1.setSpeed(leftSpeed);
  MiniR4.M2.setSpeed(rightSpeed);
}

void stopDrive(bool brake) {
  MiniR4.M1.setSpeed(0);
  MiniR4.M2.setSpeed(0);
  MiniR4.M1.setBrake(brake);
  MiniR4.M2.setBrake(brake);
}

bool isButtonPressed() {
  return MiniR4.BTN_UP.getState() || MiniR4.BTN_DOWN.getState();
}

void showReady() {
  float voltage = MiniR4.PWR.getBattVoltage();

  MiniR4.OLED.clearDisplay();
  MiniR4.OLED.setTextColor(SSD1306_WHITE);
  MiniR4.OLED.setTextSize(1);
  MiniR4.OLED.setCursor(0, 0);
  MiniR4.OLED.print("LINE PID");
  MiniR4.OLED.setCursor(0, 12);
  MiniR4.OLED.print(voltage, 1);
  MiniR4.OLED.print("V");
  MiniR4.OLED.setCursor(58, 12);
  MiniR4.OLED.print("BTN GO");
  MiniR4.OLED.display();
}

void showLostLine() {
  MiniR4.OLED.clearDisplay();
  MiniR4.OLED.setTextColor(SSD1306_WHITE);
  MiniR4.OLED.setTextSize(1);
  MiniR4.OLED.setCursor(0, 0);
  MiniR4.OLED.print("LINE LOST");
  MiniR4.OLED.setCursor(0, 12);
  MiniR4.OLED.print("BTN RESTART");
  MiniR4.OLED.display();
}

void showStopped() {
  MiniR4.OLED.clearDisplay();
  MiniR4.OLED.setTextColor(SSD1306_WHITE);
  MiniR4.OLED.setTextSize(1);
  MiniR4.OLED.setCursor(0, 0);
  MiniR4.OLED.print("STOP");
  MiniR4.OLED.display();
}
