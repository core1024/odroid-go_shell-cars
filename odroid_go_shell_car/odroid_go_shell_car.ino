/*
 * ODROID-GO remote for Shell Bluetooth LE cars
 *
 * Board:   "ODROID ESP32"
 * Library: NimBLE-Arduino 1.4.3 (h2zero)
 * Core:    esp32 1.0.6 (matches the ESP-IDF 3.3 bootloader)
 *
 * Supports both known car families:
 *   SL-*    Shell Racing Legends: 8 byte plain frames
 *   QCAR-*  older BrandBase cars: 16 byte AES-128-ECB frames
 *
 * D-pad left/right = steer      A = forward      B = backward
 * START = turbo on              SELECT = turbo off
 * MENU  = lights on             VOLUME = lights off
 */
#include <NimBLEDevice.h>
#include "mbedtls/aes.h"

// ---------- ODROID-GO pins ----------
const int PIN_LED    = 2;    // blue LED
const int PIN_TFT_BL = 14;   // LCD backlight
const int PIN_JOY_X  = 34;   // analog D-pad, left/right
const int PIN_A      = 32;
const int PIN_B      = 33;
const int PIN_MENU   = 13;
const int PIN_SELECT = 27;
const int PIN_START  = 39;   // input only, has external pull-up
const int PIN_VOLUME = 0;    // the "sound" button

// ---------- tuning ----------
const uint32_t SEND_MS      = 20;    // control frame period
const uint32_t BLINK_MS     = 250;
const uint8_t  SPEED_NORMAL = 0x50;  // QCAR only
const uint8_t  SPEED_TURBO  = 0x64;  // QCAR only

const uint8_t QCAR_KEY[16] = {
  0x34, 0x52, 0x2a, 0x5b, 0x7a, 0x6e, 0x49, 0x2c,
  0x08, 0x09, 0x0a, 0x9d, 0x8d, 0x2a, 0x23, 0xf8
};

const char* SERVICE_UUID = "fff0";
const char* SL_CHAR_UUID = "fff1";
const char* QCAR_CHAR_UUID = "d44bc439-abfd-45a2-b575-925416129600";

enum CarType { CAR_SL, CAR_QCAR };

NimBLEClient* client = nullptr;
NimBLERemoteCharacteristic* control = nullptr;
CarType carType;
NimBLEAddress foundAddress("");
volatile bool carFound = false;

bool turbo = false;
bool lights = false;

mbedtls_aes_context aes;

// ---------- scanning ----------
class ScanCallbacks : public NimBLEAdvertisedDeviceCallbacks {
  void onResult(NimBLEAdvertisedDevice* dev) override {
    if (carFound) return;                       // keep the first one only
    String name = dev->getName().c_str();
    if (name.startsWith("SL-") || name.startsWith("QCAR-")) {
      foundAddress = dev->getAddress();
      carFound = true;
      NimBLEDevice::getScan()->stop();
      Serial.printf("Found %s\n", name.c_str());
    }
  }
} scanCallbacks;

void startScan() {
  carFound = false;
  NimBLEDevice::getScan()->clearResults();
  NimBLEDevice::getScan()->start(0, nullptr, false);  // 0 = until stopped
}

bool connectToCar() {
  if (!client) {
    client = NimBLEDevice::createClient();
    client->setConnectTimeout(5);   // seconds
  }
  if (!client->connect(foundAddress)) return false;

  NimBLERemoteService* service = client->getService(SERVICE_UUID);
  if (service) {
    if ((control = service->getCharacteristic(QCAR_CHAR_UUID))) {
      carType = CAR_QCAR;
      return true;
    }
    if ((control = service->getCharacteristic(SL_CHAR_UUID))) {
      carType = CAR_SL;
      return true;
    }
  }
  client->disconnect();
  return false;
}

// ---------- input ----------
bool pressed(int pin) { return digitalRead(pin) == LOW; }

// GPIO39 can read false LOW pulses on the ESP32 while the ADC is in use,
// so START has to stay down for a few cycles before it counts.
bool startPressed() {
  static uint8_t count = 0;
  if (!pressed(PIN_START)) count = 0;
  else if (count < 3) count++;
  return count >= 3;
}

// ---------- control frames ----------
void sendControl() {
  // D-pad: about 3.3 V = left, about 1.65 V = right, 0 V = released
  int x = analogRead(PIN_JOY_X);
  bool left  = x > 3000;
  bool right = x > 1000 && x <= 3000;

  bool a = pressed(PIN_A);
  bool b = pressed(PIN_B);
  bool forward  = a && !b;
  bool backward = b && !a;

  if (startPressed())      turbo = true;
  if (pressed(PIN_SELECT)) turbo = false;
  if (pressed(PIN_MENU))   lights = true;
  if (pressed(PIN_VOLUME)) lights = false;

  if (carType == CAR_SL) {
    uint8_t frame[8] = { 0x01, forward, backward, left, right,
                         lights, turbo, 0x00 };
    control->writeValue(frame, sizeof(frame), !control->canWriteNoResponse());
  } else {
    uint8_t plain[16] = { 0x00, 'C', 'T', 'L', forward, backward, left, right,
                          (uint8_t)!lights,      // 0 = lights on
                          turbo ? SPEED_TURBO : SPEED_NORMAL };
    uint8_t encrypted[16];
    mbedtls_aes_crypt_ecb(&aes, MBEDTLS_AES_ENCRYPT, plain, encrypted);
    // Must be an acknowledged write: some QCAR firmware silently ignores
    // unacknowledged ones.
    control->writeValue(encrypted, sizeof(encrypted), true);
  }
}

// ---------- main ----------
void setup() {
  pinMode(PIN_TFT_BL, OUTPUT);
  digitalWrite(PIN_TFT_BL, LOW);      // backlight off; LCD is never initialised

  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_A, INPUT_PULLUP);
  pinMode(PIN_B, INPUT_PULLUP);
  pinMode(PIN_MENU, INPUT_PULLUP);
  pinMode(PIN_SELECT, INPUT_PULLUP);
  pinMode(PIN_VOLUME, INPUT_PULLUP);
  pinMode(PIN_START, INPUT);

  Serial.begin(115200);

  mbedtls_aes_init(&aes);
  mbedtls_aes_setkey_enc(&aes, QCAR_KEY, 128);

  NimBLEDevice::init("");
  NimBLEScan* scan = NimBLEDevice::getScan();
  scan->setAdvertisedDeviceCallbacks(&scanCallbacks, false);
  scan->setActiveScan(true);          // needed to get device names
  scan->setInterval(100);
  scan->setWindow(80);
  scan->setMaxResults(0);             // use the callback only
  startScan();
}

void loop() {
  static bool connected = false;
  static uint32_t lastSend = 0;

  if (connected) {
    if (!client->isConnected()) {     // car lost: blink and search again
      connected = false;
      control = nullptr;
      turbo = false;
      lights = false;
      startScan();
    } else if (millis() - lastSend >= SEND_MS) {
      lastSend = millis();
      sendControl();
    }
  } else {
    digitalWrite(PIN_LED, (millis() / BLINK_MS) % 2);
    if (carFound) {
      connected = connectToCar();
      if (connected) {
        digitalWrite(PIN_LED, HIGH);  // solid = connected
      } else {
        startScan();
      }
    }
  }
  delay(1);
}
