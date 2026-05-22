#include <MatrixMiniR4.h>
#include <WiFiS3.h>

const char WIFI_SSID[] = "YOUR_WIFI_SSID";
const char WIFI_PASS[] = "YOUR_WIFI_PASSWORD";

const uint8_t BATTERY_CELLS = 2;
const float WHEEL_DIAMETER_MM = 65.0;
const bool LEFT_MOTOR_REVERSED = false;
const bool RIGHT_MOTOR_REVERSED = true;
const int SPEED_RANGE_MAX = 1000;
const unsigned long COMMAND_TIMEOUT_MS = 1500;
const unsigned long SYNC_CONTROL_MS = 20;
const unsigned long SPEED_SAMPLE_MS = 100;
const float TURN_SYNC_KP = 0.03;

WiFiServer server(80);

int currentPower = 0;
int leftCommandPower = 0;
int rightCommandPower = 0;
unsigned long lastDisplayMs = 0;
unsigned long lastCommandMs = 0;
unsigned long lastSyncMs = 0;
unsigned long lastSpeedMs = 0;
long lastLeftDeg = 0;
long lastRightDeg = 0;
float lastYawDeg = 0.0;
float leftDegPerSec = 0.0;
float rightDegPerSec = 0.0;
float leftMmPerSec = 0.0;
float rightMmPerSec = 0.0;
float yawDegPerSec = 0.0;

void setup() {
  MiniR4.begin();
  MiniR4.PWR.setBattCell(BATTERY_CELLS);
  MiniR4.M1.setReverse(LEFT_MOTOR_REVERSED);
  MiniR4.M2.setReverse(RIGHT_MOTOR_REVERSED);
  mmL.SetDCMotorSpeedRange(1, 0, SPEED_RANGE_MAX);
  mmL.SetDCMotorSpeedRange(2, 0, SPEED_RANGE_MAX);
  stopMotors();

  MiniR4.Motion.resetIMUValues();
  showText("JOIN", 2);

  if (WiFi.status() == WL_NO_MODULE) {
    showText("NO WIFI", 2);
    while (true) {
      stopMotors();
      delay(100);
    }
  }

  int status = WL_IDLE_STATUS;
  for (int attempt = 0; attempt < 30 && status != WL_CONNECTED; attempt++) {
    status = WiFi.begin(WIFI_SSID, WIFI_PASS);
    delay(1000);
  }

  if (WiFi.status() != WL_CONNECTED) {
    showText("NO NET", 2);
    while (true) {
      stopMotors();
      delay(100);
    }
  }

  server.begin();
  showIpAndPower();
}

void loop() {
  if (MiniR4.BTN_UP.getState() || MiniR4.BTN_DOWN.getState()) {
    stopMotors();
  }

  WiFiClient client = server.available();
  if (client) {
    handleClient(client);
  }

  if (currentPower != 0 && millis() - lastCommandMs > COMMAND_TIMEOUT_MS) {
    stopMotors();
  }

  updateTurnSync();
  updateMeasuredSpeed();

  if (millis() - lastDisplayMs >= 250) {
    showIpAndPower();
    lastDisplayMs = millis();
  }
}

void handleClient(WiFiClient& client) {
  String request = client.readStringUntil('\r');
  drainRequest(client);

  if (request.startsWith("GET /set?")) {
    int power = getRequestInt(request, "p", currentPower);
    setTurnPower(power);
    lastCommandMs = millis();
    sendStatus(client);
  } else if (request.startsWith("GET /step?")) {
    int delta = getRequestInt(request, "d", 0);
    setTurnPower(currentPower + delta);
    lastCommandMs = millis();
    sendStatus(client);
  } else if (request.startsWith("GET /stop")) {
    stopMotors();
    lastCommandMs = millis();
    sendStatus(client);
  } else if (request.startsWith("GET /status")) {
    lastCommandMs = millis();
    sendStatus(client);
  } else {
    sendPage(client);
  }

  delay(1);
  client.stop();
}

void drainRequest(WiFiClient& client) {
  while (client.connected()) {
    String line = client.readStringUntil('\n');
    if (line == "\r" || line.length() == 0) {
      break;
    }
  }
}

int getRequestInt(String request, String key, int fallback) {
  String marker = key + "=";
  int start = request.indexOf(marker);
  if (start < 0) {
    return fallback;
  }

  start += marker.length();
  int end = request.indexOf('&', start);
  if (end < 0) {
    end = request.indexOf(' ', start);
  }
  if (end < 0) {
    end = request.length();
  }

  return request.substring(start, end).toInt();
}

void setTurnPower(int power) {
  currentPower = constrain(power, -SPEED_RANGE_MAX, SPEED_RANGE_MAX);

  if (currentPower == 0) {
    stopMotors();
    return;
  }

  MiniR4.M1.setBrake(false);
  MiniR4.M2.setBrake(false);
  MiniR4.M1.resetCounter();
  MiniR4.M2.resetCounter();
  resetSpeedMeasure();
  lastSyncMs = 0;
  updateTurnSync();
}

void updateTurnSync() {
  if (currentPower == 0) {
    return;
  }

  unsigned long now = millis();
  if (lastSyncMs != 0 && now - lastSyncMs < SYNC_CONTROL_MS) {
    return;
  }
  lastSyncMs = now;

  int direction = currentPower >= 0 ? 1 : -1;
  int basePower = absInt(currentPower);
  float leftDeg = absLong(MiniR4.M1.getDegrees());
  float rightDeg = absLong(MiniR4.M2.getDegrees());
  float correction = (leftDeg - rightDeg) * TURN_SYNC_KP;

  int leftPower = constrain((int)(basePower - correction + 0.5), 0, SPEED_RANGE_MAX);
  int rightPower = constrain((int)(basePower + correction + 0.5), 0, SPEED_RANGE_MAX);

  leftCommandPower = direction * leftPower;
  rightCommandPower = -direction * rightPower;

  MiniR4.M1.setSpeed(leftCommandPower);
  MiniR4.M2.setSpeed(rightCommandPower);
}

void updateMeasuredSpeed() {
  unsigned long now = millis();
  if (lastSpeedMs == 0 || now - lastSpeedMs < SPEED_SAMPLE_MS) {
    return;
  }

  float dtS = (float)(now - lastSpeedMs) / 1000.0;
  long leftDeg = MiniR4.M1.getDegrees();
  long rightDeg = MiniR4.M2.getDegrees();
  float yawDeg = (float)MiniR4.Motion.getEuler(MiniR4Motion::AxisType::Yaw);

  leftDegPerSec = (float)(leftDeg - lastLeftDeg) / dtS;
  rightDegPerSec = (float)(rightDeg - lastRightDeg) / dtS;
  leftMmPerSec = degreesToMm(leftDeg - lastLeftDeg) / dtS;
  rightMmPerSec = degreesToMm(rightDeg - lastRightDeg) / dtS;
  yawDegPerSec = normalizeAngle(yawDeg - lastYawDeg) / dtS;

  lastLeftDeg = leftDeg;
  lastRightDeg = rightDeg;
  lastYawDeg = yawDeg;
  lastSpeedMs = now;
}

void resetSpeedMeasure() {
  lastLeftDeg = MiniR4.M1.getDegrees();
  lastRightDeg = MiniR4.M2.getDegrees();
  lastYawDeg = (float)MiniR4.Motion.getEuler(MiniR4Motion::AxisType::Yaw);
  leftDegPerSec = 0.0;
  rightDegPerSec = 0.0;
  leftMmPerSec = 0.0;
  rightMmPerSec = 0.0;
  yawDegPerSec = 0.0;
  lastSpeedMs = millis();
}

void stopMotors() {
  currentPower = 0;
  leftCommandPower = 0;
  rightCommandPower = 0;
  resetSpeedMeasure();
  MiniR4.M1.setSpeed(0);
  MiniR4.M2.setSpeed(0);
  MiniR4.M1.setBrake(true);
  MiniR4.M2.setBrake(true);
}

void sendPage(WiFiClient& client) {
  client.println("HTTP/1.1 200 OK");
  client.println("Content-Type: text/html");
  client.println("Connection: close");
  client.println();
  client.println("<!doctype html><html><head><meta name='viewport' content='width=device-width,initial-scale=1'>");
  client.println("<style>body{font-family:Arial;margin:20px;max-width:560px}button,input{font-size:24px;margin:6px;padding:12px}#p{font-size:42px;font-weight:700}pre{font-size:16px;line-height:1.35}</style>");
  client.println("</head><body>");
  client.println("<h2>MATRIX Wi-Fi turn test</h2>");
  client.println("<div>turn speed command</div><div id='p'>0</div>");
  client.println("<button onclick='step(-50)'>-50</button><button onclick='step(-10)'>-10</button><button onclick='step(-1)'>-1</button><button onclick='stopRobot()'>STOP</button><button onclick='step(1)'>+1</button><button onclick='step(10)'>+10</button><button onclick='step(50)'>+50</button>");
  client.println("<p><input id='v' type='number' min='-1000' max='1000' value='0'><button onclick='setp()'>set</button></p>");
  client.println("<pre id='s'></pre>");
  client.println("<script>");
  client.println("function q(u){fetch(u).then(r=>r.json()).then(show)}");
  client.println("function setp(){q('/set?p='+document.getElementById('v').value)}");
  client.println("function step(d){q('/step?d='+d)}");
  client.println("function stopRobot(){q('/stop')}");
  client.println("function show(x){p.textContent=x.power;v.value=x.power;s.textContent='yaw: '+x.yaw+'\\nyaw/s: '+x.yaws+'\\nm1: '+x.m1+'\\nm2: '+x.m2+'\\nL deg/s: '+x.lds+'\\nR deg/s: '+x.rds+'\\nL mm/s: '+x.lms+'\\nR mm/s: '+x.rms+'\\ncmdL: '+x.left+'\\ncmdR: '+x.right+'\\nbat: '+x.battery+'V'}");
  client.println("setInterval(()=>q('/status'),500);q('/status');");
  client.println("</script></body></html>");
}

void sendStatus(WiFiClient& client) {
  client.println("HTTP/1.1 200 OK");
  client.println("Content-Type: application/json");
  client.println("Connection: close");
  client.println();
  client.print("{\"power\":");
  client.print(currentPower);
  client.print(",\"yaw\":");
  client.print((float)MiniR4.Motion.getEuler(MiniR4Motion::AxisType::Yaw), 1);
  client.print(",\"m1\":");
  client.print(MiniR4.M1.getDegrees());
  client.print(",\"m2\":");
  client.print(MiniR4.M2.getDegrees());
  client.print(",\"left\":");
  client.print(leftCommandPower);
  client.print(",\"right\":");
  client.print(rightCommandPower);
  client.print(",\"lds\":");
  client.print(leftDegPerSec, 1);
  client.print(",\"rds\":");
  client.print(rightDegPerSec, 1);
  client.print(",\"lms\":");
  client.print(leftMmPerSec, 1);
  client.print(",\"rms\":");
  client.print(rightMmPerSec, 1);
  client.print(",\"yaws\":");
  client.print(yawDegPerSec, 1);
  client.print(",\"battery\":");
  client.print(MiniR4.PWR.getBattVoltage(), 1);
  client.println("}");
}

void showIpAndPower() {
  IPAddress ip = WiFi.localIP();

  MiniR4.OLED.clearDisplay();
  MiniR4.OLED.setTextColor(SSD1306_WHITE);
  MiniR4.OLED.setTextSize(1);
  MiniR4.OLED.setCursor(0, 0);
  MiniR4.OLED.print("IP");
  MiniR4.OLED.setCursor(18, 0);
  MiniR4.OLED.print(ip);
  MiniR4.OLED.setCursor(0, 12);
  MiniR4.OLED.print("CMD ");
  MiniR4.OLED.print(currentPower);
  MiniR4.OLED.setCursor(0, 24);
  MiniR4.OLED.print(MiniR4.PWR.getBattVoltage(), 1);
  MiniR4.OLED.print("V");
  MiniR4.OLED.display();
}

void showText(String text, int textSize) {
  MiniR4.OLED.clearDisplay();
  MiniR4.OLED.setTextColor(SSD1306_WHITE);
  MiniR4.OLED.setTextSize(textSize);
  MiniR4.OLED.setCursor(0, textSize >= 2 ? 8 : 12);
  MiniR4.OLED.print(text);
  MiniR4.OLED.display();
}

int absInt(int value) {
  return value < 0 ? -value : value;
}

long absLong(long value) {
  return value < 0 ? -value : value;
}

float degreesToMm(long degrees) {
  return (float)degrees * WHEEL_DIAMETER_MM * 3.1415926 / 360.0;
}

float normalizeAngle(float angleDeg) {
  while (angleDeg > 180.0) {
    angleDeg -= 360.0;
  }

  while (angleDeg <= -180.0) {
    angleDeg += 360.0;
  }

  return angleDeg;
}
