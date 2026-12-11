/*
 * ============================================================================
 * Physical Remote Control — ESP32-C3 SuperMini ESP-NOW Transmitter
 * Author : Muhammad Zeeshan Jamil
 * Board  : ESP32C3 Dev Module (Enable "USB CDC On Boot" in Arduino IDE Tools!)
 * Power  : 1S 3.7V (>=1200 mAh) LiPo -> TP4056 Type-C Protected OUT+ -> Switch -> 5V Pin
 * ============================================================================
 *
 * Pinout (ESP32-C3 SuperMini, USB-C facing UP, Ceramic Antenna facing DOWN):
 *   - 5V    (Right Pin 1) : Switched Battery + (3.5V - 4.2V into onboard 3.3V LDO)
 *   - GND   (Right Pin 2) : Common System Ground (TP4056 OUT-)
 *   - 3V3   (Right Pin 3) : Powers KY-023 Joystick "+5V" pin (keeps ADC <= 3.3V!)
 *   - GPIO1 (Right Pin 7) : Joystick VRx (ADC1_CH1 — works alongside Wi-Fi/ESP-NOW)
 *   - GPIO0 (Right Pin 8) : Joystick VRy (ADC1_CH0 — works alongside Wi-Fi/ESP-NOW)
 *   - GPIO6 (Left  Pin 2) : Joystick SW  (Pushbutton, active LOW with INPUT_PULLUP)
 *   - GPIO8 (Onboard LED) : SuperMini blue SMD status LED (active LOW)
 */

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "secrets.h"

// ── 1. PIN DEFINITIONS (Change here if your perfboard uses different GPIOs) ──
constexpr int PIN_JOY1_VRX   = 1;   // ADC1_CH1 (Right header, 7th pin from top)
constexpr int PIN_JOY1_VRY   = 0;   // ADC1_CH0 (Right header, 8th/bottom pin)
constexpr int PIN_JOY1_SW    = 6;   // Digital  (Left header,  2nd pin from top)
constexpr int PIN_STATUS_LED = 8;   // Onboard SuperMini Blue LED (active LOW)

// ── 2. PACKET FORMAT SELECTION ───────────────────────────────────────────────
// true  = Sends ASCII string "X2048,Y2048,B1" (100% compatible with your existing
//         espNow_protocol_testcode receiverDevice.ino!)
// false = Sends compact binary ControlPacket struct (raw + mapped -100..+100 + seq)
#define SEND_STRING_PACKET true

// ── 3. TIMING, FILTERING & RF TUNING (Optimized for Capacitor-Free Build!) ──
constexpr unsigned long SEND_INTERVAL_MS   = 25;    // 40 Hz smooth low-latency updates
constexpr unsigned long SERIAL_PRINT_MS    = 200;   // 5 Hz readable Serial debug log
constexpr unsigned long DEBOUNCE_MS        = 25;    // Pushbutton debounce window
constexpr int           ADC_SAMPLES        = 8;     // 8x oversampling replaces C3 cap!
constexpr int           ADC_DEADZONE       = 65;    // Ignore tiny stick drift near center

// SuperMini RF tip: 11dBm - 15dBm keeps battery peak spikes gentle (great when
// running without external bulk capacitor C1) and prevents SuperMini antenna
// self-interference. Lower to WIFI_POWER_8_5dBm if packets fail at close range.
constexpr wifi_power_t  SUPERMINI_TX_POWER = WIFI_POWER_15dBm;

// ── Binary Packet Structure (used when SEND_STRING_PACKET == false) ──────────
typedef struct __attribute__((packed)) {
  uint16_t rawX;        // 0 .. 4095 (filtered)
  uint16_t rawY;        // 0 .. 4095 (filtered)
  int8_t   normX;       // -100 .. 0 .. +100 (calibrated & deadzoned)
  int8_t   normY;       // -100 .. 0 .. +100 (calibrated & deadzoned)
  uint8_t  buttonState; // 0 = PRESSED, 1 = RELEASED
  uint16_t seq;         // Rolling packet counter
} ControlPacket;

// ── Runtime State ────────────────────────────────────────────────────────────
static int           centerX          = 2048;
static int           centerY          = 2048;
static float         emaX             = 2048.0f;
static float         emaY             = 2048.0f;
static bool          emaInitialized   = false;

static int           rawBtnLast       = HIGH;
static int           stableBtnState   = HIGH;   // HIGH (1) = released, LOW (0) = pressed
static unsigned long lastDebounceTime = 0;

static unsigned long lastSendTime     = 0;
static unsigned long lastPrintTime    = 0;
static uint16_t      packetSeq        = 0;
static volatile bool lastDeliveryOk   = false;

// ── Helper: Software Multi-Sampled + Exponentially Smoothed ADC Read ─────────
int readFilteredAdc(int pin, float &emaState) {
  long sum = 0;
  for (int i = 0; i < ADC_SAMPLES; i++) {
    sum += analogRead(pin);
  }
  int avg = static_cast<int>(sum / ADC_SAMPLES);
  if (!emaInitialized) {
    emaState = static_cast<float>(avg);
  } else {
    emaState = 0.65f * static_cast<float>(avg) + 0.35f * emaState;
  }
  return static_cast<int>(emaState + 0.5f);
}

// ── Helper: Map Raw 0..4095 with Calibrated Center & Deadzone to -100..+100 ──
int8_t mapWithCenterDeadzone(int val, int center) {
  int diff = val - center;
  if (abs(diff) <= ADC_DEADZONE) {
    return 0;
  }
  if (diff > 0) {
    int span = max(1, 4095 - (center + ADC_DEADZONE));
    int pct  = ((diff - ADC_DEADZONE) * 100) / span;
    return static_cast<int8_t>(constrain(pct, 0, 100));
  } else {
    int span = max(1, (center - ADC_DEADZONE));
    int pct  = ((diff + ADC_DEADZONE) * 100) / span;
    return static_cast<int8_t>(constrain(pct, -100, 0));
  }
}

// ── Helper: Auto-Calibrate Joystick Resting Center on Boot ───────────────────
void calibrateJoystickCenter() {
  Serial.println("Calibrating joystick center (keep thumb off stick for 300 ms)...");
  long sumX = 0;
  long sumY = 0;
  constexpr int CAL_SAMPLES = 32;
  for (int i = 0; i < CAL_SAMPLES; i++) {
    sumX += analogRead(PIN_JOY1_VRX);
    sumY += analogRead(PIN_JOY1_VRY);
    delay(10);
  }
  int cx = static_cast<int>(sumX / CAL_SAMPLES);
  int cy = static_cast<int>(sumY / CAL_SAMPLES);

  // Sanity-check: only adopt auto-center if stick wasn't pushed to an extreme edge
  if (cx > 1200 && cx < 2900) centerX = cx;
  if (cy > 1200 && cy < 2900) centerY = cy;

  emaX = static_cast<float>(centerX);
  emaY = static_cast<float>(centerY);
  emaInitialized = true;

  Serial.printf("Calibrated Center -> X: %d | Y: %d\n", centerX, centerY);
}

// ── ESP-NOW Send Callback (Compatible with Arduino-ESP32 v3.x AND v2.x) ──────
#if defined(ESP_ARDUINO_VERSION) && (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
void OnDataSent(const wifi_tx_info_t *tx_info, esp_now_send_status_t status) {
  (void)tx_info;
  lastDeliveryOk = (status == ESP_NOW_SEND_SUCCESS);
  // Active-LOW onboard blue LED: ON when link is delivering packets, OFF if peer missing
  digitalWrite(PIN_STATUS_LED, lastDeliveryOk ? LOW : HIGH);
}
#else
void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
  (void)mac_addr;
  lastDeliveryOk = (status == ESP_NOW_SEND_SUCCESS);
  digitalWrite(PIN_STATUS_LED, lastDeliveryOk ? LOW : HIGH);
}
#endif

void setup() {
  Serial.begin(115200);
  delay(600);

  Serial.println("\n====================================================");
  Serial.println("  Physical Remote Control — ESP32-C3 SuperMini TX");
  Serial.println("====================================================");

  // Configure pins & 12-bit ADC attenuation (0V - 3.3V full scale)
  pinMode(PIN_JOY1_SW, INPUT_PULLUP);
  pinMode(PIN_STATUS_LED, OUTPUT);
  digitalWrite(PIN_STATUS_LED, HIGH); // LED off initially (active LOW)

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  // Calibrate resting center before radio starts
  calibrateJoystickCenter();

  // Initialize Wi-Fi in Station mode for ESP-NOW
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(50);

  Serial.print("Factory Hardware MAC : ");
  Serial.println(WiFi.macAddress());

#if USE_CUSTOM_MAC
  esp_err_t macErr = esp_wifi_set_mac(WIFI_IF_STA, REMOTE_CUSTOM_MAC);
  if (macErr == ESP_OK) {
    Serial.print("Active Custom MAC    : ");
    Serial.println(WiFi.macAddress());
  } else {
    Serial.printf("WARN: esp_wifi_set_mac failed (0x%X), using factory MAC\n", macErr);
  }
#endif

  // Gentle TX power prevents SuperMini antenna reflection & battery voltage droop
  WiFi.setTxPower(SUPERMINI_TX_POWER);

  // Initialize ESP-NOW
  if (esp_now_init() != ESP_OK) {
    Serial.println("FATAL: Error initializing ESP-NOW! Halting.");
    while (true) {
      digitalWrite(PIN_STATUS_LED, !digitalRead(PIN_STATUS_LED));
      delay(200);
    }
  }

  esp_now_register_send_cb(OnDataSent);

  // Register Receiver Peer
  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, RECEIVER_MAC, 6);
  peerInfo.channel = ESPNOW_WIFI_CHANNEL;
  peerInfo.encrypt = false;

  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("FATAL: Failed to register ESP-NOW receiver peer!");
  } else {
    Serial.printf("Target Receiver MAC  : %02X:%02X:%02X:%02X:%02X:%02X\n",
                  RECEIVER_MAC[0], RECEIVER_MAC[1], RECEIVER_MAC[2],
                  RECEIVER_MAC[3], RECEIVER_MAC[4], RECEIVER_MAC[5]);
    Serial.println("ESP-NOW Transmitter Ready! Streaming at 40 Hz...\n");
  }
}

void loop() {
  unsigned long now = millis();

  // 1. Read & debounce joystick pushbutton (active LOW: 0 = PRESSED, 1 = RELEASED)
  int rawBtn = digitalRead(PIN_JOY1_SW);
  if (rawBtn != rawBtnLast) {
    lastDebounceTime = now;
    rawBtnLast = rawBtn;
  }
  if ((now - lastDebounceTime) >= DEBOUNCE_MS) {
    stableBtnState = rawBtn;
  }

  // 2. Transmit joystick state at smooth 40 Hz (every 25 ms, non-blocking!)
  if (now - lastSendTime >= SEND_INTERVAL_MS) {
    lastSendTime = now;

    int    xRaw  = readFilteredAdc(PIN_JOY1_VRX, emaX);
    int    yRaw  = readFilteredAdc(PIN_JOY1_VRY, emaY);
    int8_t xNorm = mapWithCenterDeadzone(xRaw, centerX);
    int8_t yNorm = mapWithCenterDeadzone(yRaw, centerY);

    // Optional snap-to-2048 inside deadzone so string receivers also see rock-steady 2048 at rest!
    int xOut = (xNorm == 0) ? 2048 : xRaw;
    int yOut = (yNorm == 0) ? 2048 : yRaw;

#if SEND_STRING_PACKET
    char msg[32];
    snprintf(msg, sizeof(msg), "X%d,Y%d,B%d", xOut, yOut, stableBtnState);
    esp_err_t res = esp_now_send(RECEIVER_MAC, reinterpret_cast<const uint8_t *>(msg), strlen(msg) + 1);
#else
    ControlPacket pkt;
    pkt.rawX        = static_cast<uint16_t>(xOut);
    pkt.rawY        = static_cast<uint16_t>(yOut);
    pkt.normX       = xNorm;
    pkt.normY       = yNorm;
    pkt.buttonState = static_cast<uint8_t>(stableBtnState);
    pkt.seq         = packetSeq;
    esp_err_t res   = esp_now_send(RECEIVER_MAC, reinterpret_cast<const uint8_t *>(&pkt), sizeof(pkt));
#endif
    packetSeq++;

    // 3. Throttled Serial debug printout (every 200 ms so USB Serial never slows ESP-NOW)
    if (now - lastPrintTime >= SERIAL_PRINT_MS) {
      lastPrintTime = now;
      Serial.printf("Raw(%4d,%4d) | Norm(%+4d%%,%+4d%%) | Btn:%s | Link:%s\n",
                    xRaw, yRaw, xNorm, yNorm,
                    (stableBtnState == LOW) ? "PRESSED " : "released",
                    (res == ESP_OK && lastDeliveryOk) ? "OK" : "WAIT/FAIL");
    }
  }
}
