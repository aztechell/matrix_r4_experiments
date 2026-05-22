#include <MatrixMiniR4.h>

const uint8_t SENSOR_COUNT = 10;
const unsigned long UPDATE_MS = 100;

uint8_t sensors[SENSOR_COUNT];

void setup() {
  MiniR4.begin();
  MiniR4.PWR.setBattCell(2);
  MiniR4.I2C0.MXLineTracer.begin();  // MS-018 works on I2C0: port A3.

  showBoot();
  delay(500);
}

void loop() {
  if (!MiniR4.I2C0.MXLineTracer.getAllSensors(sensors)) {
    showNoSensor();
    delay(250);
    return;
  }

  float error = calcLineError();
  uint8_t width = MiniR4.I2C0.MXLineTracer.getLineWidth();
  uint8_t last = MiniR4.I2C0.MXLineTracer.getLastSensor();
  uint8_t junction = MiniR4.I2C0.MXLineTracer.getJunctionType();

  showSensorData(error, width, last, junction);
  delay(UPDATE_MS);
}

float calcLineError() {
  const float weights[SENSOR_COUNT] = {
    -4.5, -3.5, -2.5, -1.5, -0.5,
     0.5,  1.5,  2.5,  3.5,  4.5
  };

  float weightedSum = 0.0;
  float total = 0.0;

  for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
    float dark = 100.0 - sensors[i];
    if (dark > 30.0) {
      weightedSum += dark * weights[i];
      total += dark;
    }
  }

  if (total <= 0.0) {
    return 0.0;
  }

  return weightedSum / total;
}

void showBoot() {
  MiniR4.OLED.clearDisplay();
  MiniR4.OLED.setTextColor(SSD1306_WHITE);
  MiniR4.OLED.setTextSize(1);
  MiniR4.OLED.setCursor(0, 0);
  MiniR4.OLED.print("MS018");
  MiniR4.OLED.setCursor(0, 12);
  MiniR4.OLED.print("A3 I2C0");
  MiniR4.OLED.display();
}

void showNoSensor() {
  MiniR4.OLED.clearDisplay();
  MiniR4.OLED.setTextColor(SSD1306_WHITE);
  MiniR4.OLED.setTextSize(1);
  MiniR4.OLED.setCursor(0, 0);
  MiniR4.OLED.print("NO MS018");
  MiniR4.OLED.setCursor(0, 12);
  MiniR4.OLED.print("USE A3 I2C0");
  MiniR4.OLED.display();
}

void showSensorData(float error, uint8_t width, uint8_t last, uint8_t junction) {
  MiniR4.OLED.clearDisplay();
  MiniR4.OLED.setTextColor(SSD1306_WHITE);
  MiniR4.OLED.setTextSize(1);

  MiniR4.OLED.setCursor(0, 0);
  MiniR4.OLED.print("E ");
  MiniR4.OLED.print(error, 1);
  MiniR4.OLED.print(" W ");
  MiniR4.OLED.print(width);

  MiniR4.OLED.setCursor(82, 0);
  MiniR4.OLED.print("L");
  MiniR4.OLED.print(last);
  MiniR4.OLED.print(" J");
  MiniR4.OLED.print(junction);

  drawSensorBars();
  MiniR4.OLED.display();
}

void drawSensorBars() {
  const uint8_t barWidth = 10;
  const uint8_t gap = 2;
  const uint8_t baseY = 31;
  const uint8_t maxHeight = 18;

  for (uint8_t i = 0; i < SENSOR_COUNT; i++) {
    int dark = constrain(100 - sensors[i], 0, 100);
    uint8_t height = map(dark, 0, 100, 1, maxHeight);
    uint8_t x = i * (barWidth + gap);
    uint8_t y = baseY - height + 1;

    MiniR4.OLED.drawRect(x, 13, barWidth, maxHeight + 1, SSD1306_WHITE);
    MiniR4.OLED.fillRect(x + 1, y, barWidth - 2, height, SSD1306_WHITE);
  }
}
