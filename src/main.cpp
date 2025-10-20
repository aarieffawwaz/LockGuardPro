#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>  // MQTT library (not used here, but kept)
#include <TinyGPSPlus.h>
#include <HardwareSerial.h>
#include "FS.h"
#include <SPI.h>
#include <TFT_eSPI.h>      // Hardware-specific library
#include <Firebase_ESP_Client.h>

// =================== Firebase credentials ===================
#define API_KEY "AIzaSyC8lbjO3zdKs3V86m3v62McqjXymdg1OlY"
#define DATABASE_URL "https://lockguardv2-default-rtdb.asia-southeast1.firebasedatabase.app/"

// =================== WiFi credentials ======================
#define WIFI_SSID "OPPO A3 Pro 5G"
#define WIFI_PASSWORD "aaaaaaa1"

// =================== Firebase objects ======================
FirebaseData fbdo;
FirebaseAuth auth;
FirebaseConfig config;

// =================== GPS (UART2) ===========================
TinyGPSPlus gps;
HardwareSerial SerialGPS(2);  // RX=16, TX=17

// =================== Relay ================================
const int relayPin = 27;  // Relay pin for solenoid lock

// =================== State/Timing =========================
unsigned long sendDataPrevMillis = 0;
bool doorLocked = true;     // Initial door state is locked
bool invalidattempt = false;
int count = 0;
bool signupOK = false;

// =================== Globals ==============================
float currentLat = 0.0;
float currentLon = 0.0;
char timeString[9] = "00:00:00";  // HH:MM:SS

// =================== TFT setup =============================
TFT_eSPI tft = TFT_eSPI();
#define DISP_X 1
#define DISP_Y 30
#define DISP_W 238
#define DISP_H 50
#define DISP_TCOLOR TFT_WHITE

#define NUM_LEN 12
char numberBuffer[NUM_LEN + 1] = "";
uint8_t numberIndex = 0;
uint16_t threshold = 100;
#define PASSWORD "1234"  // <<-- your PIN

// =================== Keypad config =========================
#define KEY_X 48 // Centre of key
#define KEY_Y 105
#define KEY_W 72 // Width and height
#define KEY_H 40
#define KEY_SPACING_X 1 // X and Y gap
#define KEY_SPACING_Y 1
#define KEY_TEXTSIZE 1   // Font size multiplier

char keyLabel[12][5] = {"1", "2", "3", "4", "5", "6", "7", "8", "9", "X", "0", "OK"};
uint16_t keyColor[12] = {
  TFT_DARKGREY, TFT_DARKGREY, TFT_DARKGREY,
  TFT_DARKGREY, TFT_DARKGREY, TFT_DARKGREY,
  TFT_DARKGREY, TFT_DARKGREY, TFT_DARKGREY,
  TFT_RED, TFT_DARKGREY, TFT_DARKGREEN
};
TFT_eSPI_Button key[12];

// =================== Prototypes (original) =================
void updateStatus(String status);
void updateDoorStatus();
void drawKeypad();
void touch_calibrate();
void connectToWiFi();
bool sendToFirebaseFloat(const String &path, float value);
bool sendToFirebaseString(const String &path, const char* value);

// =================== NEW: ESP32-CAM UART & AI paths =======
HardwareSerial SerialCam(1);            // UART1 untuk CAM
const int CAM_RX = 32;                  // ESP32 RX  (terima dari CAM TX/U0T GPIO1)
const int CAM_TX = 33;                  // ESP32 TX  (kirim ke CAM RX/U0R GPIO3)

// RTDB paths untuk koordinasi capture & hasil AI
const char* PATH_FACE_REQ   = "/capture/face/request";
const char* PATH_FACE_URL   = "/capture/face/url";
const char* PATH_FACE_DONE  = "/capture/face/done";
const char* PATH_QR_REQ     = "/capture/qr/request";
const char* PATH_QR_URL     = "/capture/qr/url";
const char* PATH_QR_DONE    = "/capture/qr/done";

const char* PATH_AI_FACE_RES = "/ai/face_result";   // "valid"/"invalid"/"pending"
const char* PATH_AI_QR_RES   = "/ai/qr_result";     // "valid"/"invalid"/"pending"

// =================== NEW: Helpers for CAM & AI ============
bool requestCamCapture(const char* mode) {
  // mode: "FACE" atau "QR"
  String cmd = (String)"CAPTURE_" + mode + "\n";
  SerialCam.print(cmd);

  if (strcmp(mode, "FACE") == 0) {
    Firebase.RTDB.setString(&fbdo, PATH_FACE_REQ, "requested");
    Firebase.RTDB.setString(&fbdo, PATH_FACE_URL, "");
    Firebase.RTDB.setBool(&fbdo, PATH_FACE_DONE, false);
  } else {
    Firebase.RTDB.setString(&fbdo, PATH_QR_REQ, "requested");
    Firebase.RTDB.setString(&fbdo, PATH_QR_URL, "");
    Firebase.RTDB.setBool(&fbdo, PATH_QR_DONE, false);
  }
  return true;
}

bool waitCamUploadDone(const char* donePath, const char* urlPath, uint32_t timeoutMs = 15000) {
  uint32_t t0 = millis();
  while (millis() - t0 < timeoutMs) {
    bool done = false;
    if (Firebase.RTDB.getBool(&fbdo, donePath)) done = fbdo.boolData();

    String url = "";
    if (Firebase.RTDB.getString(&fbdo, urlPath)) url = fbdo.stringData();

    if (done && url.length() > 0) return true;
    delay(200);
  }
  return false; // timeout
}

bool waitAIResult(const char* resPath, uint32_t timeoutMs = 20000) {
  uint32_t t0 = millis();
  while (millis() - t0 < timeoutMs) {
    if (Firebase.RTDB.getString(&fbdo, resPath)) {
      String res = fbdo.stringData();
      if (res == "valid")   return true;
      if (res == "invalid") return false;
    }
    delay(250);
  }
  return false; // timeout dianggap gagal
}

// Jalankan alur Face lalu QR; return true kalau dua-duanya valid
bool runFaceThenQR() {
  // 1) FACE
  updateStatus("Face Recognition");
  sendToFirebaseString("/gps/lock", "Face Recognition");
  requestCamCapture("FACE");
  if (!waitCamUploadDone(PATH_FACE_DONE, PATH_FACE_URL, 15000)) {
    updateStatus("Face upload timeout");
    sendToFirebaseString("/gps/lock", "Face upload timeout");
    return false;
  }
  if (!waitAIResult(PATH_AI_FACE_RES, 20000)) {
    updateStatus("Invalid (Face)");
    sendToFirebaseString("/gps/lock", "Failed Attempt (Face)");
    return false;
  }

  // 2) QR
  updateStatus("QR Code");
  sendToFirebaseString("/gps/lock", "QR Code");
  requestCamCapture("QR");
  if (!waitCamUploadDone(PATH_QR_DONE, PATH_QR_URL, 15000)) {
    updateStatus("QR upload timeout");
    sendToFirebaseString("/gps/lock", "QR upload timeout");
    return false;
  }
  if (!waitAIResult(PATH_AI_QR_RES, 20000)) {
    updateStatus("Invalid (QR)");
    sendToFirebaseString("/gps/lock", "Failed Attempt (QR)");
    return false;
  }

  return true; // dua-duanya valid
}

// =================== SETUP ================================
void setup() {
  Serial.begin(115200);
  while (!Serial);

  connectToWiFi();

  // GPS (UART2)
  SerialGPS.begin(9600, SERIAL_8N1, 16, 17); // RX=16, TX=17

  // Relay
  pinMode(relayPin, OUTPUT);
  digitalWrite(relayPin, HIGH); // lock (solenoid OFF)

  // Firebase
  config.api_key = API_KEY;
  config.database_url = DATABASE_URL;

  if (Firebase.signUp(&config, &auth, "", "")) {
    Serial.println("Firebase sign-up successful");
    signupOK = true;
  } else {
    Serial.printf("%s\n", config.signer.signupError.message.c_str());
  }
  Firebase.begin(&config, &auth);
  Firebase.reconnectWiFi(true);

  // NEW: UART1 for ESP32-CAM
  SerialCam.begin(115200, SERIAL_8N1, CAM_RX, CAM_TX);

  // TFT init
  tft.init();
  tft.setRotation(0);
  touch_calibrate();
  tft.fillScreen(TFT_BLACK);
  tft.fillRect(0, 0, 240, 320, TFT_LIGHTGREY);
  tft.fillRect(DISP_X, DISP_Y, DISP_W, DISP_H, TFT_BLACK);
  tft.drawRect(DISP_X, DISP_Y, DISP_W, DISP_H, TFT_WHITE);
  tft.setFreeFont(&FreeSansBold12pt7b);
  tft.setTextColor(TFT_BLACK);
  tft.drawString("LockGuard", 60, 5);

  updateDoorStatus();
  drawKeypad();
}

// =================== LOOP ================================
void loop() {
  if (millis() - sendDataPrevMillis > 15000 || sendDataPrevMillis == 0 || doorLocked == false || invalidattempt == true) {
    sendDataPrevMillis = millis();

    // Read GPS stream
    while (SerialGPS.available() > 0) {
      char gpsData = SerialGPS.read();
      gps.encode(gpsData);
    }

    if (gps.location.isUpdated() || gps.time.isValid()) {
      float currentLat = gps.location.lat();
      float currentLon = gps.location.lng();

      int hour = gps.time.hour();
      int minute = gps.time.minute();
      int second = gps.time.second();
      hour += 7; if (hour >= 24) hour -= 24;

      char timeString[9];
      snprintf(timeString, sizeof(timeString), "%02d:%02d:%02d", hour, minute, second);

      sendToFirebaseFloat("/gps/latitude", currentLat);
      sendToFirebaseFloat("/gps/longitude", currentLon);
      sendToFirebaseString("/gps/time", timeString);

      if (doorLocked) sendToFirebaseString("/gps/lock", "Locked");
      else            sendToFirebaseString("/gps/lock", "Unlocked");
      if (invalidattempt) sendToFirebaseString("/gps/lock", "Failed Attempt to Unlock");

      Serial.print("Latitude: ");  Serial.print(currentLat, 6);
      Serial.print(", Longitude: "); Serial.print(currentLon, 6);
      String googleMapsLink = "https://www.google.com/maps?q=" + String(currentLat, 6) + "," + String(currentLon, 6);
      Serial.print(", Google Maps: "); Serial.println(googleMapsLink);

    } else {
      Serial.println("No GPS location data available yet.");
      sendToFirebaseFloat("/gps/latitude", 0);
      sendToFirebaseFloat("/gps/longitude", 0);
      sendToFirebaseString("/gps/time", "Cannot get GPS Time Data");

      if (doorLocked) sendToFirebaseString("/gps/lock", "Locked");
      else            sendToFirebaseString("/gps/lock", "Unlocked");
      if (invalidattempt) sendToFirebaseString("/gps/lock", "Failed Attempt to Unlock");
    }
  }

  // Touch handling
  uint16_t t_x = 0, t_y = 0;
  bool pressed = tft.getTouch(&t_x, &t_y, threshold);

  for (uint8_t b = 0; b < 12; b++) {
    if (pressed && key[b].contains(t_x, t_y)) key[b].press(true);
    else                                      key[b].press(false);

    if (b == 9 || b == 11) tft.setFreeFont(&FreeMono12pt7b);
    else                   tft.setFreeFont(&FreeMonoBold12pt7b);

    if (key[b].justReleased()) key[b].drawButton();

    if (key[b].justPressed()) {
      key[b].drawButton(true);

      // OK pressed
      if (b == 11) {
        if (doorLocked) {
          if (strcmp(numberBuffer, PASSWORD) == 0) {
            updateStatus("Valid Password");
            delay(600);

            // === NEW: run Face then QR using ESP32-CAM & Firebase AI result ===
            bool ok = runFaceThenQR();

            if (ok) {
              // unlock sequence
              doorLocked = false;
              updateStatus("Unlocked");
              sendToFirebaseString("/gps/lock", "Unlocked");
              updateDoorStatus();

              digitalWrite(relayPin, LOW);   // open
              delay(5000);
              digitalWrite(relayPin, HIGH);  // close

              doorLocked = true;
              updateStatus("Locked");
              sendToFirebaseString("/gps/lock", "Locked");
              updateDoorStatus();
            } else {
              // failed AI (face/QR/timeout)
              updateStatus("Invalid");
              invalidattempt = true;
              sendToFirebaseString("/gps/lock", "Failed Attempt to Unlock");
              delay(2000);
              updateStatus("");
              updateDoorStatus();
              invalidattempt = false;
            }
          } else {
            // wrong PIN (original behavior)
            updateStatus("Invalid Password");
            invalidattempt = true;
            sendToFirebaseString("/gps/lock", "Failed Attempt to Unlock");
            delay(5000);
            updateStatus("");
            updateDoorStatus();
            invalidattempt = false;
          }
        }

        // reset input buffer (original)
        numberIndex = 0;
        delay(2000);
        numberIndex = 0;
        numberBuffer[numberIndex] = 0;
        tft.fillRect(DISP_X, DISP_Y, DISP_W, DISP_H, TFT_BLACK);
        tft.drawRect(DISP_X, DISP_Y, DISP_W, DISP_H, TFT_WHITE);
        Serial.println(numberBuffer);
      }

      // number keys
      if (b < 9 || b == 10) {
        if (numberIndex < NUM_LEN) {
          numberBuffer[numberIndex] = keyLabel[b][0];
          numberIndex++;
          numberBuffer[numberIndex] = 0;
        }
        updateStatus("");
      }

      // delete key (X)
      if (b == 9) {
        numberBuffer[numberIndex] = 0;
        if (numberIndex > 0) {
          numberIndex--;
          numberBuffer[numberIndex] = 0;
        }
        updateStatus("");
      }

      // update display
      tft.setTextDatum(TL_DATUM);
      tft.setFreeFont(&FreeMono18pt7b);
      tft.setTextColor(DISP_TCOLOR);
      int xwidth = tft.drawString(numberBuffer, DISP_X + 4, DISP_Y + 12);
      tft.fillRect(DISP_X + 4 + xwidth, DISP_Y + 1, DISP_W - xwidth - 5, DISP_H - 2, TFT_BLACK);
      tft.drawRect(DISP_X, DISP_Y, DISP_W, DISP_H, TFT_WHITE);
      delay(50);
    }
  }
}

// =================== UI helpers (original) =================
void updateDoorStatus() {
  tft.fillRect(1, 260, 250, 20, TFT_LIGHTGREY);
  tft.drawRect(1, 260, 250, 20, TFT_LIGHTGREY);
  tft.setTextColor(TFT_BLACK);
  tft.setFreeFont(&FreeMono9pt7b);
  tft.drawString(doorLocked ? "Door: Locked" : "Door: Unlocked", 1, 260);
}

void updateStatus(String status) {
  tft.fillRect(DISP_X, DISP_Y, DISP_W, DISP_H, TFT_BLACK);
  tft.drawRect(DISP_X, DISP_Y, DISP_W, DISP_H, TFT_WHITE);
  tft.setTextPadding(DISP_W - 8);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setFreeFont(&FreeMono12pt7b);
  tft.setTextDatum(TL_DATUM);
  tft.setTextSize(1);
  tft.drawString(status, DISP_X + 4, DISP_Y + 12);
}

void drawKeypad() {
  for (uint8_t row = 0; row < 4; row++) {
    for (uint8_t col = 0; col < 3; col++) {
      uint8_t b = col + row * 3;

      if (b == 9 || b == 11) tft.setFreeFont(&FreeMono12pt7b);
      else tft.setFreeFont(&FreeMonoBold12pt7b);

      key[b].initButton(&tft, KEY_X + col * (KEY_W + KEY_SPACING_X),
                        KEY_Y + row * (KEY_H + KEY_SPACING_Y),
                        KEY_W, KEY_H, TFT_WHITE, keyColor[b], TFT_WHITE,
                        keyLabel[b], KEY_TEXTSIZE);
      key[b].drawButton();
    }
  }
}

void touch_calibrate() {
  uint16_t calData[5];
  uint8_t calDataOK = 0;

  if (SPIFFS.begin()) {
    if (SPIFFS.exists("/TouchCalData")) {
      File f = SPIFFS.open("/TouchCalData", "r");
      if (f.readBytes((char *)calData, 14) == 14) {
        calDataOK = 1;
      }
      f.close();
    }
  }

  if (calDataOK) {
    tft.setTouch(calData);
    Serial.println("Touch screen calibrated");
  } else {
    Serial.println("Calibrating touch screen...");
    tft.calibrateTouch(calData, TFT_WHITE, TFT_RED, 15);
    Serial.println("Calibration complete");

    if (SPIFFS.begin()) {
      File f = SPIFFS.open("/TouchCalData", "w");
      f.write((const unsigned char *)calData, 14);
      f.close();
    }
  }
}

void connectToWiFi() {
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting to Wi-Fi");
  while (WiFi.status() != WL_CONNECTED) {
    Serial.print(".");
    delay(300);
  }
  Serial.println();
  Serial.print("Connected with IP: ");
  Serial.println(WiFi.localIP());
}

// =================== Firebase send helpers (original) =====
bool sendToFirebaseFloat(const String &path, float value) {
  bool success = false;
  int retryCount = 3;
  while (retryCount > 0 && !success) {
    if (Firebase.RTDB.setFloat(&fbdo, path.c_str(), value)) {
      Serial.println(path + " sent successfully at " + String(timeString));
      success = true;
    } else {
      Serial.println("Failed to send " + path + " at " + String(timeString));
      Serial.println(fbdo.errorReason());
      retryCount--;
      delay(1000);
    }
  }
  return success;
}

bool sendToFirebaseString(const String &path, const char* value) {
  bool success = false;
  int retryCount = 3;
  while (retryCount > 0 && !success) {
    if (Firebase.RTDB.setString(&fbdo, path.c_str(), value)) {
      Serial.println(path + " sent successfully at " + String(timeString));
      success = true;
    } else {
      Serial.println("Failed to send " + path + " at " + String(timeString));
      Serial.println(fbdo.errorReason());
      retryCount--;
      delay(1000);
    }
  }
  return success;
}
