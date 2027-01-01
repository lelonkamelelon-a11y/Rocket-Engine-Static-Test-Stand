#include <ArduinoBLE.h>
#include "Arduino_GigaDisplay_GFX.h"
#include "Arduino_GigaDisplayTouch.h"

// Must match ESP32 UUIDs
#define SERVICE_UUID        "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define CHARACTERISTIC_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a8"

GigaDisplay_GFX display;
Arduino_GigaDisplayTouch touch;

BLEDevice peripheral;
BLECharacteristic cmdChar;

// Colors
#define BLACK 0x0000
#define WHITE 0xFFFF
#define GREEN 0x07E0
#define RED   0xF800
#define BLUE  0x001F
#define GRAY  0x8410

struct Button {
  int x, y, w, h;
  const char* label;
  const char* cmd;
  uint16_t color;
};

// 6 touch buttons arranged in 2 rows (800x480 landscape)
Button buttons[] = {
  { 40, 120, 220, 130, "L 90", "L90", BLUE },
  {290, 120, 220, 130, "L 45", "L45", BLUE },
  {540, 120, 220, 130, "L 15", "L15", BLUE },
  { 40, 280, 220, 130, "R 90", "R90", GRAY },
  {290, 280, 220, 130, "R 45", "R45", GRAY },
  {540, 280, 220, 130, "R 15", "R15", GRAY }
};
const int numButtons = 6;

unsigned long lastTouchTime = 0;
const unsigned long touchCooldown = 250; // Prevent double taps
bool isConnected = false;

void drawStatus(const char* text, uint16_t color) {
  display.fillRect(0, 0, 800, 80, BLACK);
  display.setTextSize(3);
  display.setTextColor(color);
  display.setCursor(40, 30);
  display.print(text);
}

void drawUI() {
  display.fillScreen(BLACK);
  drawStatus(isConnected ? "Status: Connected" : "Status: Scanning...", isConnected ? GREEN : RED);

  for (int i = 0; i < numButtons; i++) {
    display.fillRoundRect(buttons[i].x, buttons[i].y, buttons[i].w, buttons[i].h, 15, buttons[i].color);
    display.drawRoundRect(buttons[i].x, buttons[i].y, buttons[i].w, buttons[i].h, 15, WHITE);
    display.setTextSize(4);
    display.setTextColor(WHITE);
    display.setCursor(buttons[i].x + 55, buttons[i].y + 50);
    display.print(buttons[i].label);
  }
}

void connectToESP32() {
  BLE.scanForUuid(SERVICE_UUID);
  peripheral = BLE.available();

  if (peripheral) {
    BLE.stopScan();
    drawStatus("Connecting...", WHITE);

    if (peripheral.connect()) {
      if (peripheral.discoverAttributes()) {
        cmdChar = peripheral.characteristic(CHARACTERISTIC_UUID);
        if (cmdChar) {
          isConnected = true;
          drawStatus("Status: Connected (ESP32-Servo)", GREEN);
          return;
        }
      }
      peripheral.disconnect();
    }
    drawStatus("Failed. Retrying...", RED);
  }
}

void sendCommand(const char* cmd) {
  if (peripheral && peripheral.connected() && cmdChar) {
    cmdChar.writeValue((const uint8_t*)cmd, strlen(cmd));
    String msg = "Sent: " + String(cmd);
    drawStatus(msg.c_str(), GREEN);
  }
}

void setup() {
  Serial.begin(115200);

  display.begin();
  display.setRotation(1); // Landscape 800x480
  touch.begin();

  if (!BLE.begin()) {
    drawStatus("BLE Init Failed!", RED);
    while (1);
  }

  drawUI();
}

void loop() {
  // Handle BLE connection state
  if (!isConnected) {
    connectToESP32();
  } else if (!peripheral.connected()) {
    isConnected = false;
    drawStatus("Disconnected! Scanning...", RED);
  }

  // Handle Touch input
  uint8_t contacts;
  GDTpoint_t points[5];
  contacts = touch.getTouchPoints(points);

  if (contacts > 0 && (millis() - lastTouchTime > touchCooldown)) {
    // Rotate touch coordinates to match display.setRotation(1)
    int tx = points[0].y;
    int ty = 480 - points[0].x;

    for (int i = 0; i < numButtons; i++) {
      if (tx >= buttons[i].x && tx <= buttons[i].x + buttons[i].w &&
          ty >= buttons[i].y && ty <= buttons[i].y + buttons[i].h) {
        if (isConnected) {
          sendCommand(buttons[i].cmd);
        } else {
          drawStatus("Not connected yet!", RED);
        }
        lastTouchTime = millis();
        break;
      }
    }
  }
}