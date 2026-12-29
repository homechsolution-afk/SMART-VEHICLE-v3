
#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <DHT.h>
#include <math.h>

// =====================================================
// SMART VEHICLE v3.0
// ESP32 + L298N + 3 IR + HC-SR04 + DHT11 + OLED + WiFi
// Independent left/right motor speed calibration
// =====================================================

// ---------------- WIFI ----------------
const char* AP_SSID = "VehicleESP32";
const char* AP_PASS = "Vehicle123";

WebServer server(80);

// ---------------- MOTOR PINS ----------------
#define ENA 23
#define IN1 26
#define IN2 27

#define ENB 14
#define IN3 18
#define IN4 19

// ---------------- IR SENSORS ----------------
#define IR_LEFT   34
#define IR_CENTER 35
#define IR_RIGHT  39

#define LINE_ACTIVE LOW

// ---------------- ULTRASONIC ----------------
#define TRIG_PIN 16
#define ECHO_PIN 17

// ---------------- DHT11 ----------------
#define DHT_PIN 13
#define DHT_TYPE DHT11

DHT dht(DHT_PIN, DHT_TYPE);

// ---------------- OLED ----------------
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1

Adafruit_SSD1306 display(
  SCREEN_WIDTH,
  SCREEN_HEIGHT,
  &Wire,
  OLED_RESET
);

// ---------------- OTHER PINS ----------------
#define BATTERY_PIN 36
#define BUTTON_PIN 4

#define GREEN_LED 32
#define RED_LED 33

// =====================================================
// SETTINGS
// =====================================================

// LEFT MOTOR - ENA GPIO25
const int LEFT_SPEED = 240;

// RIGHT MOTOR - ENB GPIO14
const int RIGHT_SPEED = 180;

// Turning speeds
const int LEFT_TURN_SPEED = 140;
const int RIGHT_TURN_SPEED = 120;

// Obstacle distance
const float OBSTACLE_LIMIT = 20.0;

// Communication timeouts
const unsigned long MANUAL_TIMEOUT = 700;
const unsigned long WIFI_TIMEOUT = 5000;

// Automatic obstacle avoidance timing
const unsigned long REVERSE_TIME = 500;
const unsigned long TURN_TIME = 700;

// =====================================================
// STATES
// =====================================================

enum DriveMode {
  MODE_MANUAL,
  MODE_AUTO
};

enum AutoState {
  FOLLOW_LINE,
  REVERSE,
  TURN_RIGHT,
  CHECK_PATH,
  OBSTACLE_ERROR
};

DriveMode driveMode = MODE_MANUAL;
AutoState autoState = FOLLOW_LINE;

bool armed = false;
bool moving = false;
bool oledAvailable = false;

float distanceCm = -1;
float temperature = NAN;
float humidity = NAN;
float batteryVoltage = 0;

bool irLeft = false;
bool irCenter = false;
bool irRight = false;

unsigned long lastManualCommand = 0;
unsigned long lastWebContact = 0;
unsigned long stateStartTime = 0;

unsigned long lastDistanceRead = 0;
unsigned long lastDHTRead = 0;
unsigned long lastBatteryRead = 0;
unsigned long lastOLEDUpdate = 0;

bool lastButtonReading = HIGH;
bool stableButtonState = HIGH;
unsigned long lastDebounceTime = 0;

bool manualCommandActive = false;

// =====================================================
// MOTOR CONTROL
// =====================================================

void stopMotors() {
  ledcWrite(ENA, 0);
  ledcWrite(ENB, 0);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);

  moving = false;
}

void forward() {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);

  ledcWrite(ENA, LEFT_SPEED);
  ledcWrite(ENB, RIGHT_SPEED);

  moving = true;
}

void backward() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);

  ledcWrite(ENA, LEFT_SPEED);
  ledcWrite(ENB, RIGHT_SPEED);

  moving = true;
}

void turnLeft() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);

  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);

  ledcWrite(ENA, LEFT_TURN_SPEED);
  ledcWrite(ENB, RIGHT_TURN_SPEED);

  moving = true;
}

void turnRight() {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);

  ledcWrite(ENA, LEFT_TURN_SPEED);
  ledcWrite(ENB, RIGHT_TURN_SPEED);

  moving = true;
}

// =====================================================
// SAFETY / MODE CONTROL
// =====================================================

void enterSafe() {
  armed = false;
  manualCommandActive = false;
  stopMotors();
}

void changeMode(DriveMode newMode) {
  stopMotors();
  manualCommandActive = false;

  driveMode = newMode;
  autoState = FOLLOW_LINE;
  stateStartTime = millis();
}

void armVehicle() {
  stopMotors();

  if (autoState == OBSTACLE_ERROR) {
    autoState = FOLLOW_LINE;
  }

  armed = true;
  lastWebContact = millis();
  lastManualCommand = millis();
}

void updatePhysicalButton() {
  bool reading = digitalRead(BUTTON_PIN);

  if (reading != lastButtonReading) {
    lastDebounceTime = millis();
    lastButtonReading = reading;
  }

  if ((millis() - lastDebounceTime) > 50) {
    if (reading != stableButtonState) {
      stableButtonState = reading;

      if (stableButtonState == LOW) {
        if (armed) {
          enterSafe();
        } else {
          armVehicle();
        }
      }
    }
  }
}

// =====================================================
// IR SENSOR READING
// =====================================================

void readIRSensors() {
  irLeft = (digitalRead(IR_LEFT) == LINE_ACTIVE);
  irCenter = (digitalRead(IR_CENTER) == LINE_ACTIVE);
  irRight = (digitalRead(IR_RIGHT) == LINE_ACTIVE);
}

// =====================================================
// ULTRASONIC SENSOR
// =====================================================

float readDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);

  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration = pulseIn(ECHO_PIN, HIGH, 25000);

  if (duration == 0) {
    return -1;
  }

  return duration * 0.0343 / 2.0;
}

void updateDistance() {
  if (millis() - lastDistanceRead >= 120) {
    lastDistanceRead = millis();
    distanceCm = readDistance();
  }
}

// =====================================================
// LINE FOLLOWING
// =====================================================

void lineFollowing() {
  readIRSensors();

  if (!irLeft && irCenter && !irRight) {
    forward();
  }

  else if (irLeft && !irRight) {
    turnLeft();
  }

  else if (irRight && !irLeft) {
    turnRight();
  }

  else if (irLeft && irCenter && irRight) {
    forward();
  }

  else {
    stopMotors();
  }
}

// =====================================================
// OBSTACLE AVOIDANCE
// =====================================================

void changeAutoState(AutoState newState) {
  autoState = newState;
  stateStartTime = millis();
  stopMotors();
}

void automaticDriving() {

  if (autoState == OBSTACLE_ERROR) {
    stopMotors();
    return;
  }

  if (distanceCm < 0 && autoState == FOLLOW_LINE) {
    stopMotors();
    return;
  }

  if (autoState == FOLLOW_LINE &&
      distanceCm > 0 &&
      distanceCm < OBSTACLE_LIMIT) {

    changeAutoState(REVERSE);
  }

  switch (autoState) {

    case FOLLOW_LINE:
      lineFollowing();
      break;

    case REVERSE:
      backward();

      if (millis() - stateStartTime >= REVERSE_TIME) {
        changeAutoState(TURN_RIGHT);
      }
      break;

    case TURN_RIGHT:
      turnRight();

      if (millis() - stateStartTime >= TURN_TIME) {
        changeAutoState(CHECK_PATH);
      }
      break;

    case CHECK_PATH:

      if (distanceCm < 0) {
        stopMotors();
        break;
      }

      if (distanceCm >= OBSTACLE_LIMIT) {
        changeAutoState(FOLLOW_LINE);
      }
      else {
        changeAutoState(OBSTACLE_ERROR);
      }
      break;

    case OBSTACLE_ERROR:
      stopMotors();
      break;
  }
}

// =====================================================
// DHT11
// =====================================================

void updateDHT() {
  if (millis() - lastDHTRead >= 2000) {
    lastDHTRead = millis();

    float t = dht.readTemperature();
    float h = dht.readHumidity();

    if (!isnan(t)) temperature = t;
    if (!isnan(h)) humidity = h;
  }
}

// =====================================================
// BATTERY MONITOR
// Battery divider: R1 = 33kΩ (battery to ADC), R2 = 10kΩ (ADC to GND)
// Divider factor = (33kΩ + 10kΩ) / 10kΩ = 4.3
// Calibrate against a multimeter for accurate battery voltage readings.
// =====================================================

void updateBattery() {
  if (millis() - lastBatteryRead >= 1000) {
    lastBatteryRead = millis();

    uint32_t millivolts = analogReadMilliVolts(BATTERY_PIN);

    batteryVoltage = (millivolts * 4.3) / 1000.0;
  }
}

// =====================================================
// LED INDICATORS
// =====================================================

void updateLEDs() {

  if (!armed) {
    ledcWrite(GREEN_LED, 0);
  }
  else {
    unsigned long phase = millis() % 2000;

    int brightness;

    if (phase < 1000) {
      brightness = map(phase, 0, 1000, 0, 180);
    } else {
      brightness = map(phase, 1000, 2000, 180, 0);
    }

    ledcWrite(GREEN_LED, brightness);
  }

  if (autoState == OBSTACLE_ERROR) {
    digitalWrite(RED_LED, (millis() / 125) % 2);
  } else {
    digitalWrite(RED_LED, LOW);
  }
}

// =====================================================
// OLED DISPLAY
// =====================================================

const char* modeName() {
  return driveMode == MODE_AUTO ? "AUTO" : "MANUAL";
}

const char* stateName() {

  if (!armed) return "SAFE";

  switch (autoState) {
    case FOLLOW_LINE: return "FOLLOW LINE";
    case REVERSE: return "REVERSE";
    case TURN_RIGHT: return "TURN RIGHT";
    case CHECK_PATH: return "CHECK PATH";
    case OBSTACLE_ERROR: return "OBSTACLE ERROR";
  }

  return "UNKNOWN";
}

void updateOLED() {

  if (!oledAvailable) return;

  if (millis() - lastOLEDUpdate < 500) return;
  lastOLEDUpdate = millis();

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);

  display.setCursor(0, 0);
  display.println("SMART VEHICLE v3.0");

  display.drawLine(0, 10, 127, 10, SSD1306_WHITE);

  display.setCursor(0, 14);
  display.print("MODE: ");
  display.println(modeName());

  display.setCursor(0, 25);
  display.print("STATE: ");
  display.println(armed ? stateName() : "SAFE");

  display.setCursor(0, 36);
  display.print("DIST: ");

  if (distanceCm < 0) {
    display.println("--");
  } else {
    display.print(distanceCm, 1);
    display.println(" cm");
  }

  display.setCursor(0, 47);
  display.print("IR:");
  display.print(irLeft);
  display.print(irCenter);
  display.print(irRight);

  display.print(" T:");
  if (isnan(temperature)) {
    display.print("--");
  } else {
    display.print(temperature, 0);
  }

  display.setCursor(0, 57);
  display.print("H:");

  if (isnan(humidity)) {
    display.print("--");
  } else {
    display.print(humidity, 0);
    display.print("%");
  }

  display.print(" BAT:");
  display.print(batteryVoltage, 1);
  display.print("V");

  display.display();
}

// =====================================================
// WEB INTERFACE
// =====================================================

const char webpage[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>SMART VEHICLE</title>

<style>
body {
  font-family: Arial, sans-serif;
  text-align: center;
  background: #202832;
  color: white;
  margin: 0;
  padding: 15px;
}

h2 { margin: 15px 0; }

button {
  font-size: 20px;
  padding: 16px;
  margin: 5px;
  border: none;
  border-radius: 12px;
  color: white;
  width: 105px;
  touch-action: none;
}

.arm { background: #218838; width: 140px; }
.safe { background: #d32f2f; width: 140px; }
.mode { background: #2878d0; width: 140px; }
.move { background: #2878d0; }
.stop { background: #d32f2f; }

.panel {
  background: #303b48;
  border-radius: 12px;
  padding: 12px;
  margin-top: 15px;
}

#status {
  font-size: 20px;
  margin: 15px;
}
</style>
</head>

<body>

<h2>SMART VEHICLE v3.0</h2>

<div id="status">SAFE</div>

<button class="arm" onclick="armVehicle()">ARM</button>
<button class="safe" onclick="safeVehicle()">SAFE</button>

<div class="panel">
  <h3>DRIVE MODE</h3>
  <button class="mode" onclick="selectMode('manual')">MANUAL</button>
  <button class="mode" onclick="selectMode('auto')">AUTO</button>
</div>

<div class="panel">
  <h3>MANUAL CONTROL</h3>

  <div>
    <button class="move" id="forward">▲</button>
  </div>

  <div>
    <button class="move" id="left">◀</button>
    <button class="stop" onclick="stopVehicle()">STOP</button>
    <button class="move" id="right">▶</button>
  </div>

  <div>
    <button class="move" id="backward">▼</button>
  </div>
</div>

<div class="panel">
  <h3>TELEMETRY</h3>
  <div id="telemetry">Connecting...</div>
</div>

<script>

let repeatTimer = null;

function sendMove(direction) {
  fetch('/move?dir=' + direction).catch(() => {});
}

function stopVehicle() {
  if (repeatTimer) {
    clearInterval(repeatTimer);
    repeatTimer = null;
  }

  sendMove('stop');
}

function startMove(direction) {
  stopVehicle();

  sendMove(direction);

  repeatTimer = setInterval(() => {
    sendMove(direction);
  }, 200);
}

function armVehicle() {
  fetch('/arm').then(() => updateStatus());
}

function safeVehicle() {
  stopVehicle();
  fetch('/safe').then(() => updateStatus());
}

function selectMode(mode) {
  stopVehicle();

  fetch('/mode?value=' + mode)
    .then(r => r.text())
    .then(t => {
      document.getElementById('status').innerText = t;
    });
}

function setupButton(id, direction) {
  const b = document.getElementById(id);

  b.addEventListener('pointerdown', e => {
    e.preventDefault();
    b.setPointerCapture(e.pointerId);
    startMove(direction);
  });

  b.addEventListener('pointerup', e => {
    e.preventDefault();
    stopVehicle();
  });

  b.addEventListener('pointercancel', stopVehicle);
  b.addEventListener('lostpointercapture', stopVehicle);
}

setupButton('forward', 'forward');
setupButton('backward', 'backward');
setupButton('left', 'left');
setupButton('right', 'right');

function updateStatus() {
  fetch('/status')
    .then(r => r.text())
    .then(t => document.getElementById('status').innerText = t)
    .catch(() => {});
}

function updateTelemetry() {
  fetch('/telemetry')
    .then(r => r.text())
    .then(t => document.getElementById('telemetry').innerHTML = t)
    .catch(() => {});
}

setInterval(() => {
  fetch('/heartbeat').catch(() => {});
}, 1000);

setInterval(updateStatus, 1000);
setInterval(updateTelemetry, 2000);

updateStatus();
updateTelemetry();

</script>
</body>
</html>
)rawliteral";

// =====================================================
// WEB HANDLERS
// =====================================================

void handleRoot() {
  server.send_P(200, "text/html; charset=UTF-8", webpage);
}

void handleArm() {
  armVehicle();
  server.send(200, "text/plain", "ARMED");
}

void handleSafe() {
  enterSafe();
  server.send(200, "text/plain", "SAFE");
}

void handleStatus() {
  String result;

  if (!armed) {
    result = "SAFE";
  } else {
    result = "ARMED - ";
    result += modeName();
  }

  if (moving) result += " - MOVING";

  server.send(200, "text/plain", result);
}

void handleHeartbeat() {
  lastWebContact = millis();
  server.send(200, "text/plain", "OK");
}

void handleMode() {

  if (!armed) {
    server.send(403, "text/plain", "ARM FIRST");
    return;
  }

  if (moving) {
    server.send(409, "text/plain", "STOP FIRST");
    return;
  }

  String value = server.arg("value");

  if (value == "auto") {
    changeMode(MODE_AUTO);
    server.send(200, "text/plain", "ARMED - AUTO");
  }
  else if (value == "manual") {
    changeMode(MODE_MANUAL);
    server.send(200, "text/plain", "ARMED - MANUAL");
  }
  else {
    server.send(400, "text/plain", "INVALID MODE");
  }
}

void handleMove() {

  if (!armed) {
    stopMotors();
    server.send(403, "text/plain", "SAFE");
    return;
  }

  if (driveMode != MODE_MANUAL) {
    stopMotors();
    server.send(403, "text/plain", "SELECT MANUAL");
    return;
  }

  String direction = server.arg("dir");

  if (direction == "stop") {
    stopMotors();
    manualCommandActive = false;
  }
  else if (direction == "forward") {
    forward();
    manualCommandActive = true;
  }
  else if (direction == "backward") {
    backward();
    manualCommandActive = true;
  }
  else if (direction == "left") {
    turnLeft();
    manualCommandActive = true;
  }
  else if (direction == "right") {
    turnRight();
    manualCommandActive = true;
  }
  else {
    stopMotors();
    manualCommandActive = false;
    server.send(400, "text/plain", "INVALID COMMAND");
    return;
  }

  lastManualCommand = millis();
  lastWebContact = millis();

  server.send(200, "text/plain", "OK");
}

void handleTelemetry() {

  String result = "DIST: ";

  if (distanceCm < 0) result += "--";
  else result += String(distanceCm, 1) + " cm";

  result += "<br>TEMP: ";

  if (isnan(temperature)) result += "--";
  else result += String(temperature, 1) + " C";

  result += "<br>HUMIDITY: ";

  if (isnan(humidity)) result += "--";
  else result += String(humidity, 0) + "%";

  result += "<br>BATTERY: ";
  result += String(batteryVoltage, 2) + " V";

  result += "<br>IR: ";
  result += String(irLeft);
  result += String(irCenter);
  result += String(irRight);

  server.send(200, "text/html", result);
}

// =====================================================
// SETUP
// =====================================================

void setup() {

  Serial.begin(115200);

  // Motor pins
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  ledcAttach(ENA, 1000, 8);
  ledcAttach(ENB, 1000, 8);

  stopMotors();

  // IR sensors
  pinMode(IR_LEFT, INPUT);
  pinMode(IR_CENTER, INPUT);
  pinMode(IR_RIGHT, INPUT);

  // Ultrasonic
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  // Physical ARM/SAFE
  pinMode(BUTTON_PIN, INPUT_PULLUP);

  // LEDs
  pinMode(RED_LED, OUTPUT);
  digitalWrite(RED_LED, LOW);

  ledcAttach(GREEN_LED, 5000, 8);
  ledcWrite(GREEN_LED, 0);

  // ADC
  analogReadResolution(12);
  analogSetPinAttenuation(BATTERY_PIN, ADC_11db);

  // DHT11
  dht.begin();

  // OLED
  Wire.begin(21, 22);

  oledAvailable = display.begin(
    SSD1306_SWITCHCAPVCC,
    0x3C
  );

  if (oledAvailable) {
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(0, 0);
    display.println("SMART VEHICLE v3.0");
    display.println();
    display.println("Starting...");
    display.display();
  }

  // WiFi Access Point
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);

  Serial.println();
  Serial.println("SMART VEHICLE v3.0");
  Serial.print("WiFi: ");
  Serial.println(AP_SSID);
  Serial.print("IP: ");
  Serial.println(WiFi.softAPIP());

  // Web server
  server.on("/", handleRoot);
  server.on("/arm", handleArm);
  server.on("/safe", handleSafe);
  server.on("/status", handleStatus);
  server.on("/heartbeat", handleHeartbeat);
  server.on("/mode", handleMode);
  server.on("/move", handleMove);
  server.on("/telemetry", handleTelemetry);

  server.begin();

  armed = false;
  driveMode = MODE_MANUAL;
  autoState = FOLLOW_LINE;

  lastWebContact = millis();

  Serial.println("Web server ready");
  Serial.println("Vehicle starts in SAFE");
}

// =====================================================
// MAIN LOOP
// =====================================================

void loop() {

  server.handleClient();

  updatePhysicalButton();

  updateDistance();
  updateDHT();
  updateBattery();

  readIRSensors();

  // WiFi communication watchdog
  if (armed &&
      millis() - lastWebContact > WIFI_TIMEOUT) {

    enterSafe();
  }

  // Manual command watchdog
  if (armed &&
      driveMode == MODE_MANUAL &&
      manualCommandActive &&
      millis() - lastManualCommand > MANUAL_TIMEOUT) {

    stopMotors();
    manualCommandActive = false;
  }

  // Automatic driving
  if (armed && driveMode == MODE_AUTO) {
    automaticDriving();
  }

  updateLEDs();
  updateOLED();
}
