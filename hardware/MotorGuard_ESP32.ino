
#include <Wire.h>
#include <Adafruit_INA219.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <OneWire.h>
#include <DallasTemperature.h>

// MOTORGUARD - ESP32

// Pin configuration
#define TEMP_PIN 4
#define IR_PIN 32
#define VIB_PIN 26
#define RELAY_PIN 25

// OLED configuration
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1

Adafruit_SSD1306 display(
  SCREEN_WIDTH, SCREEN_HEIGHT,
  &Wire, OLED_RESET
);

// Sensors
Adafruit_INA219 ina219;
OneWire oneWire(TEMP_PIN);
DallasTemperature tempSensor(&oneWire);

// Settings
const float TEMP_LIMIT = 45.0;
const float CURRENT_LIMIT = 2.0;
const float MOTOR_THRESHOLD = 0.15;

// Set true for an active-LOW relay module
const bool RELAY_ACTIVE_LOW = true;

// RPM calculation
volatile unsigned long pulseCount = 0;
unsigned long lastRPMTime = 0;
float rpm = 0;

// Runtime
unsigned long motorStartTime = 0;
unsigned long totalRuntime = 0;
unsigned long lastRuntimeUpdate = 0;

// Sensor values
float temperature = 0;
float voltage = 0;
float current = 0;

bool motorOn = false;
bool coolingOn = false;
bool vibrationDetected = false;

unsigned long vibrationCount = 0;
int previousVibrationState = LOW;
unsigned long lastVibrationTime = 0;

// IR sensor interrupt
void IRAM_ATTR countPulse() {
  pulseCount++;
}

// Relay control
void controlFan(bool state) {
  coolingOn = state;

  if (RELAY_ACTIVE_LOW) {
    digitalWrite(RELAY_PIN, state ? LOW : HIGH);
  } else {
    digitalWrite(RELAY_PIN, state ? HIGH : LOW);
  }
}

void setup() {
  Serial.begin(115200);

  pinMode(IR_PIN, INPUT_PULLUP);
  pinMode(VIB_PIN, INPUT);
  pinMode(RELAY_PIN, OUTPUT);

  controlFan(false);

  attachInterrupt(
    digitalPinToInterrupt(IR_PIN),
    countPulse,
    FALLING
  );

  Wire.begin(21, 22);

  // Initialize INA219
  if (!ina219.begin()) {
    Serial.println("INA219 not detected!");
  }

  // Initialize temperature sensor
  tempSensor.begin();

  // Initialize OLED
  if (!display.begin(
    SSD1306_SWITCHCAPVCC, 0x3C
  )) {
    Serial.println("OLED not detected!");
  } else {
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(2);
    display.setCursor(10, 20);
    display.println("MOTORGUARD");
    display.display();
    delay(1500);
  }

  lastRPMTime = millis();
  lastRuntimeUpdate = millis();

  Serial.println("MotorGuard Started!");
}

void loop() {

  unsigned long now = millis();

  // 1. Temperature reading
  tempSensor.requestTemperatures();
  float newTemp = tempSensor.getTempCByIndex(0);

  if (newTemp != DEVICE_DISCONNECTED_C &&
      newTemp >= -55 && newTemp <= 125) {
    temperature = newTemp;
  }

  // 2. INA219 readings
  voltage = ina219.getBusVoltage_V();
  current = ina219.getCurrent_mA() / 1000.0;

  // 3. Motor ON/OFF detection
  motorOn = current > MOTOR_THRESHOLD;

  // 4. Runtime calculation
  if (motorOn) {
    totalRuntime += now - lastRuntimeUpdate;
  }

  lastRuntimeUpdate = now;

  // 5. RPM calculation (one pulse per revolution)
  if (now - lastRPMTime >= 1000) {

    noInterrupts();
    unsigned long pulses = pulseCount;
    pulseCount = 0;
    interrupts();

    rpm = pulses * 60.0;
    lastRPMTime = now;
  }

  // 6. Vibration detection
  int vibrationState = digitalRead(VIB_PIN);

  vibrationDetected = false;

  if (vibrationState == HIGH &&
      previousVibrationState == LOW &&
      now - lastVibrationTime > 200) {

    vibrationCount++;
    vibrationDetected = true;
    lastVibrationTime = now;
  }

  previousVibrationState = vibrationState;

  // 7. Automatic cooling control
  if (temperature >= TEMP_LIMIT) {
    controlFan(true);
  }
  else if (temperature <= TEMP_LIMIT - 3) {
    controlFan(false);
  }

  // 8. OLED dashboard
  display.clearDisplay();

  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println("MOTORGUARD MONITOR");

  display.drawLine(0, 11, 128, 11, SSD1306_WHITE);

  display.setCursor(0, 16);
  display.print("Temp: ");
  display.print(temperature, 1);
  display.println(" C");

  display.setCursor(0, 27);
  display.print("RPM: ");
  display.println(rpm, 0);

  display.setCursor(0, 38);
  display.print("Voltage: ");
  display.print(voltage, 2);
  display.println(" V");

  display.setCursor(0, 49);
  display.print("Current: ");
  display.print(current, 2);
  display.println(" A");

  display.display();

  // 9. Serial monitoring
  Serial.println("----- MOTORGUARD -----");

  Serial.print("Temperature: ");
  Serial.println(temperature);

  Serial.print("RPM: ");
  Serial.println(rpm);

  Serial.print("Voltage: ");
  Serial.println(voltage);

  Serial.print("Current: ");
  Serial.println(current);

  Serial.print("Motor: ");
  Serial.println(motorOn ? "ON" : "OFF");

  Serial.print("Cooling: ");
  Serial.println(coolingOn ? "ON" : "OFF");

  Serial.print("Vibration events: ");
  Serial.println(vibrationCount);

  Serial.print("Runtime (seconds): ");
  Serial.println(totalRuntime / 1000);

  if (temperature >= TEMP_LIMIT) {
    Serial.println("WARNING: HIGH TEMPERATURE!");
  }

  if (current > CURRENT_LIMIT) {
    Serial.println("WARNING: HIGH CURRENT!");
  }

  if (vibrationDetected) {
    Serial.println("WARNING: VIBRATION DETECTED!");
  }

  delay(500);
}
