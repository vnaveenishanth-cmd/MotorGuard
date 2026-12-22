/*
  MOTOR GUARD - ESP32 firmware (BLE)
  Libraries: "Adafruit INA219" (Library Manager). BLE comes with the ESP32 core.

  Wiring (change pins below if needed)
    INA219  SDA=21  SCL=22  VCC=3.3V   (VIN+ / VIN- in series with motor + supply)
    LM35    OUT=GPIO34 (ADC1)          VCC=5V (from buck converter)
    TCRT5000 DO=GPIO27  (reflective mark on motor shaft -> 1 pulse per rev)
    SW420   DO=GPIO25
    Motor driver (MOSFET/relay module) IN=GPIO26 (HIGH = motor ON)
    Common GND for everything!
*/
#include <Wire.h>
#include <Adafruit_INA219.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// ---------- Pins ----------
#define PIN_LM35 34
#define PIN_IR 27
#define PIN_VIB 25
#define PIN_MOTOR 26
#define MOTOR_ON_LEVEL HIGH  // set LOW for active-low relay boards

// ---------- Settings (tune for your motor) ----------
#define PULSES_PER_REV 1
#define TEMP_WARN_C 50.0
#define TEMP_DANGER_C 65.0
#define CURR_WARN_MA 1200
#define CURR_DANGER_MA 2000  // stall / overload
#define VIB_WARN 25          // SW420 edges per second
#define VIB_DANGER 60
#define STALL_RPM 30    // motor ON but below this = stalled
#define GRACE_MS 2500   // ignore startup inrush / spin-up
#define TRIP_SAMPLES 3  // consecutive bad samples before trip
#define SAMPLE_MS 500
#define AUTO_TRIP true  // ESP32 cuts motor itself on danger

#define SERVICE_UUID "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define TELEM_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a8"
#define CTRL_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a9"

// Flags: 1=temp 2=current 4=vibration 8=stall
struct __attribute__((packed)) Packet {
  uint16_t rpm;
  int16_t tempX10;
  uint16_t current_mA;
  uint16_t busmV;
  uint16_t vib;
  uint8_t status;  // 0 OK, 1 WARNING, 2 DANGER
  uint8_t motorOn;
  uint8_t flags;
};

Adafruit_INA219 ina;
BLECharacteristic *telemChar;
bool connected = false, motorOn = false, latched = false;
uint32_t motorStartMs = 0, lastSample = 0;
uint8_t badCount = 0;
volatile uint32_t irCount = 0, vibCount = 0;

void IRAM_ATTR onIr() {
  static uint32_t last;
  uint32_t n = micros();
  if (n - last > 800) {
    irCount++;
    last = n;
  }
}
void IRAM_ATTR onVib() {
  vibCount++;
}

void setMotor(bool on) {
  if (on && latched) return;  // must reset the alarm first
  motorOn = on;
  digitalWrite(PIN_MOTOR, on ? MOTOR_ON_LEVEL : !MOTOR_ON_LEVEL);
  if (on) {
    motorStartMs = millis();
    badCount = 0;
  }
}

class ServerCb : public BLEServerCallbacks {
  void onConnect(BLEServer *s) {
    connected = true;
  }
  void onDisconnect(BLEServer *s) {
    connected = false;
    BLEDevice::startAdvertising();
  }
};

class CtrlCb : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) {
    if (c->getLength() < 1) return;
    uint8_t cmd = c->getData()[0];
    if (cmd == 1) setMotor(true);
    else if (cmd == 0) setMotor(false);
    else if (cmd == 2) {
      latched = false;
      badCount = 0;
    }  // reset alarm
  }
};

float readTempC() {
  uint32_t sum = 0;
  for (int i = 0; i < 32; i++) sum += analogReadMilliVolts(PIN_LM35);
  return (sum / 32.0) / 10.0;  // LM35 = 10 mV per deg C
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_MOTOR, OUTPUT);
  digitalWrite(PIN_MOTOR, !MOTOR_ON_LEVEL);
  pinMode(PIN_IR, INPUT);
  pinMode(PIN_VIB, INPUT);
  analogSetPinAttenuation(PIN_LM35, ADC_11db);
  attachInterrupt(PIN_IR, onIr, FALLING);
  attachInterrupt(PIN_VIB, onVib, CHANGE);

  Wire.begin(21, 22);
  if (!ina.begin()) Serial.println("INA219 not found!");
  ina.setCalibration_32V_2A();

  BLEDevice::init("MotorGuard");
  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(new ServerCb());
  BLEService *svc = server->createService(SERVICE_UUID);
  telemChar = svc->createCharacteristic(TELEM_UUID, BLECharacteristic::PROPERTY_NOTIFY | BLECharacteristic::PROPERTY_READ);
  telemChar->addDescriptor(new BLE2902());
  BLECharacteristic *ctrl = svc->createCharacteristic(CTRL_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  ctrl->setCallbacks(new CtrlCb());
  svc->start();
  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SERVICE_UUID);
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();
  Serial.println("MotorGuard ready");
}

void loop() {
  if (millis() - lastSample < SAMPLE_MS) return;
  uint32_t dt = millis() - lastSample;
  lastSample = millis();

  noInterrupts();
  uint32_t ir = irCount, vb = vibCount;
  irCount = 0;
  vibCount = 0;
  interrupts();

  float rpm = ir * (60000.0 / dt) / PULSES_PER_REV;
  float vibS = vb * (1000.0 / dt);
  float temp = readTempC();
  float cur = fabs(ina.getCurrent_mA());
  float busV = ina.getBusVoltage_V();

  bool grace = motorOn && (millis() - motorStartMs < GRACE_MS);
  uint8_t warn = 0, danger = 0;

  if (temp >= TEMP_DANGER_C) danger |= 1;
  else if (temp >= TEMP_WARN_C) warn |= 1;
  if (!grace) {
    if (cur >= CURR_DANGER_MA) danger |= 2;
    else if (cur >= CURR_WARN_MA) warn |= 2;
    if (motorOn && rpm < STALL_RPM && cur > 300) danger |= 8;
  }
  if (motorOn && !grace) {
    if (vibS >= VIB_DANGER) danger |= 4;
    else if (vibS >= VIB_WARN) warn |= 4;
  }

  badCount = danger ? badCount + 1 : 0;
  if (AUTO_TRIP && badCount >= TRIP_SAMPLES) {
    setMotor(false);
    latched = true;
  }

  Packet p;
  p.rpm = (uint16_t)rpm;
  p.tempX10 = (int16_t)(temp * 10);
  p.current_mA = (uint16_t)cur;
  p.busmV = (uint16_t)(busV * 1000);
  p.vib = (uint16_t)vibS;
  p.status = (danger || latched) ? 2 : (warn ? 1 : 0);
  p.motorOn = motorOn;
  p.flags = danger | warn | (latched ? 0x80 : 0);  // 0x80 = latched trip

  telemChar->setValue((uint8_t *)&p, sizeof(p));
  if (connected) telemChar->notify();
  Serial.printf("rpm=%.0f T=%.1fC I=%.0fmA V=%.2f vib=%.0f st=%u\n", rpm, temp, cur, busV, vibS, p.status);
}
