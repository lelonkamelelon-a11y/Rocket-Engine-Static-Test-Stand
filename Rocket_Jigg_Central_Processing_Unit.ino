#include <ESP32Servo.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// BLE UUIDs (Must match the Arduino GIGA script)
#define SERVICE_UUID        "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define CHARACTERISTIC_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a8"

Servo myServo;
const int servoPin = 22;

const int btnLeftPin = 18;   // Button to GND: 90° Left
const int btnRightPin = 19;  // Button to GND: 90° Right

const int STOP_VALUE = 90;     // Adjust (88–92) if the servo creeps when stopped
const float Kp = 1.2;          // Proportional gain (tune for speed vs. overshoot)
const float deadband = 2.0;    // Stop when within ±2 degrees of target
const int minSpeedOffset = 5;  // Minimum push above/below 90 to overcome friction

float targetAngle = 0.0;       // Current setpoint (0.0 to 359.9)

// Button debounce / state tracking
bool lastLeftState = HIGH;
bool lastRightState = HIGH;
unsigned long lastDebounceTime = 0;
const unsigned long debounceDelay = 50; // ms

// BLE state tracking
bool deviceConnected = false;
String pendingBLECommand = "";

// Replace this with your actual encoder read (must return 0.0 to 359.99)
float readEncoderAngle() {
  // Example for AS5600 over I2C: return (rawAngle * 360.0) / 4096.0;
  return 0.0;
}

// Wrap any angle into [0, 360)
float wrap360(float angle) {
  angle = fmod(angle, 360.0);
  if (angle < 0) angle += 360.0;
  return angle;
}

// Shortest signed error between target and current (-180 to +180)
float shortestError(float target, float current) {
  float err = target - current;
  if (err > 180.0) err -= 360.0;
  if (err < -180.0) err += 360.0;
  return err;
}

void processCommand(String input) {
  input.trim();
  if (input.length() >= 2) {
    char dir = tolower(input.charAt(0));
    float amount = input.substring(1).toFloat();

    if (dir == 'l') {
      targetAngle = wrap360(targetAngle - amount);
    } else if (dir == 'r') {
      targetAngle = wrap360(targetAngle + amount);
    } else {
      Serial.println("Invalid command. Use L or R + number (e.g., L20).");
      return;
    }

    Serial.print("Target angle: ");
    Serial.println(targetAngle, 1);
  }
}

class MyServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* pServer) {
    deviceConnected = true;
    Serial.println("BLE Controller Connected!");
  }
  void onDisconnect(BLEServer* pServer) {
    deviceConnected = false;
    Serial.println("BLE Controller Disconnected. Restarting advertising...");
    BLEDevice::startAdvertising();
  }
};

class MyCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *pCharacteristic) {
    String rxValue = pCharacteristic->getValue().c_str();
    if (rxValue.length() > 0) {
      pendingBLECommand = rxValue; // Queue to process safely in loop()
    }
  }
};

void setup() {
  Serial.begin(115200);

  pinMode(btnLeftPin, INPUT_PULLUP);
  pinMode(btnRightPin, INPUT_PULLUP);

  myServo.setPeriodHertz(50);
  myServo.attach(servoPin, 500, 2400);
  myServo.write(STOP_VALUE);

  targetAngle = readEncoderAngle(); // Lock onto starting position

  // Initialize BLE
  BLEDevice::init("ESP32-Servo");
  BLEServer *pServer = BLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks());

  BLEService *pService = pServer->createService(SERVICE_UUID);
  BLECharacteristic *pCharacteristic = pService->createCharacteristic(
                                         CHARACTERISTIC_UUID,
                                         BLECharacteristic::PROPERTY_READ |
                                         BLECharacteristic::PROPERTY_WRITE
                                       );
  pCharacteristic->setCallbacks(new MyCallbacks());
  pService->start();

  BLEAdvertising *pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);
  pAdvertising->setScanResponse(true);
  pAdvertising->setMinPreferred(0x06);
  pAdvertising->setMinPreferred(0x12);
  BLEDevice::startAdvertising();

  Serial.println("Ready! BLE advertising as 'ESP32-Servo'.");
}

void loop() {
  // 1. Check buttons (active LOW because of INPUT_PULLUP)
  bool currentLeft = digitalRead(btnLeftPin);
  bool currentRight = digitalRead(btnRightPin);

  if (millis() - lastDebounceTime > debounceDelay) {
    if (currentLeft == LOW && lastLeftState == HIGH) {
      targetAngle = wrap360(targetAngle - 90.0);
      Serial.print("Button L90 -> Target: ");
      Serial.println(targetAngle, 1);
      lastDebounceTime = millis();
    } else if (currentRight == LOW && lastRightState == HIGH) {
      targetAngle = wrap360(targetAngle + 90.0);
      Serial.print("Button R90 -> Target: ");
      Serial.println(targetAngle, 1);
      lastDebounceTime = millis();
    }
  }
  lastLeftState = currentLeft;
  lastRightState = currentRight;

  // 2. Check for new BLE commands
  if (pendingBLECommand.length() > 0) {
    Serial.print("BLE Rx: ");
    Serial.println(pendingBLECommand);
    processCommand(pendingBLECommand);
    pendingBLECommand = "";
  }

  // 3. Check for new serial commands
  if (Serial.available() > 0) {
    String input = Serial.readStringUntil('\n');
    processCommand(input);
  }

  // 4. Closed-loop control
  float currentAngle = readEncoderAngle();
  float error = shortestError(targetAngle, currentAngle);

  if (abs(error) <= deadband) {
    myServo.write(STOP_VALUE);
  } else {
    // Flip the sign of (error * Kp) if the servo runs away from the target
    int output = error * Kp;

    // Ensure enough torque near the target to avoid stalling just outside deadband
    if (output > 0 && output < minSpeedOffset) output = minSpeedOffset;
    if (output < 0 && output > -minSpeedOffset) output = -minSpeedOffset;

    int servoCmd = constrain(STOP_VALUE + output, 0, 180);
    myServo.write(servoCmd);
  }
}