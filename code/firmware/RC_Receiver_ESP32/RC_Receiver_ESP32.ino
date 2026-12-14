/*
 * ============================================================================
 * Physical Remote Control — Simple RC Receiver (Forward / Backward / Left / Right)
 * Author : Muhammad Zeeshan Jamil
 * Board  : Any ESP32 (ESP32 Dev Module, ESP32-C3, ESP32-S3, etc.)
 * Pair   : Works directly with Remote_Transmitter_ESP32C3.ino
 * ============================================================================
 *
 * What this sketch does:
 *   1. Receives joystick packets ("X2048,Y2048,B1" or binary ControlPacket)
 *      over ESP-NOW from the physical remote.
 *   2. Converts the joystick X/Y values into 5 clear RC commands:
 *        FORWARD, BACKWARD, LEFT, RIGHT, STOP
 *   3. Drives a standard 2-motor H-bridge driver (L298N, TB6612FNG, MX1508, L293D)
 *      and prints live commands to Serial Monitor.
 *   4. Includes a 400 ms safety failsafe: if the remote turns OFF or loses signal,
 *      all motors automatically STOP.
 */

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "secrets.h"

// ── 1. MOTOR DRIVER PIN DEFINITIONS (Adjust to match your ESP32 & motor driver) ──
// Default pins below are safe GPIOs on standard 30/38-pin ESP32 DevKit boards.
// (If using an ESP32-C3 SuperMini as receiver, change to free GPIOs like 0,1,2,3 / 4,5.)
constexpr int PIN_LEFT_IN1   = 26;  // Left motor forward pin
constexpr int PIN_LEFT_IN2   = 27;  // Left motor backward pin
constexpr int PIN_RIGHT_IN3  = 14;  // Right motor forward pin
constexpr int PIN_RIGHT_IN4  = 12;  // Right motor backward pin

// Optional PWM speed control pins (connect to L298N ENA/ENB, or set -1 if ENA/ENB jumpers are installed)
constexpr int PIN_LEFT_ENA   = -1;  // e.g., 25 (or -1 to skip PWM)
constexpr int PIN_RIGHT_ENB  = -1;  // e.g., 13 (or -1 to skip PWM)
constexpr uint8_t MOTOR_SPEED = 220; // 0..255 speed when ENA/ENB pins are used

// Status LED (GPIO 2 on classic ESP32 DevKit; change to 8 if using ESP32-C3 SuperMini)
constexpr int PIN_STATUS_LED = 2;

// ── 2. JOYSTICK DIRECTION TUNING ─────────────────────────────────────────────
// Raw ESP32 ADC runs 0..4095 with ~2048 at center.
// Thresholds below create a comfortable center deadzone (1200..2800 = STOP).
constexpr int JOY_CENTER         = 2048;
constexpr int CMD_HIGH_THRESHOLD = 2800;
constexpr int CMD_LOW_THRESHOLD  = 1200;

// Flip these if your joystick module is mounted rotated on the remote:
constexpr bool INVERT_X_AXIS = false;
constexpr bool INVERT_Y_AXIS = false;
constexpr bool SWAP_XY_AXES  = false; // Set true if Forward/Back and Left/Right are swapped

// Safety timeout: stop motors if no packet arrives within this window
constexpr unsigned long FAILSAFE_TIMEOUT_MS = 400;
constexpr unsigned long SERIAL_PRINT_MS     = 250;

// ── Binary Packet Structure (for compatibility if transmitter uses binary mode) ──
typedef struct __attribute__((packed)) {
  uint16_t rawX;
  uint16_t rawY;
  int8_t   normX;
  int8_t   normY;
  uint8_t  buttonState;
  uint16_t seq;
} ControlPacket;

enum class DriveCommand {
  STOP,
  FORWARD,
  BACKWARD,
  LEFT,
  RIGHT
};

// ── Shared State Updated From ESP-NOW Receive Callback ───────────────────────
static volatile int           latestX          = JOY_CENTER;
static volatile int           latestY          = JOY_CENTER;
static volatile int           latestBtn        = 1;     // 1 = released, 0 = pressed
static volatile unsigned long lastPacketMillis = 0;
static volatile bool          hasReceivedAny   = false;
static volatile bool          newPacketFlag    = false;

static DriveCommand  activeCmd        = DriveCommand::STOP;
static unsigned long lastSerialPrint  = 0;
static bool          failsafeActive   = true;

const char* commandToString(DriveCommand cmd) {
  switch (cmd) {
    case DriveCommand::FORWARD:  return "FORWARD";
    case DriveCommand::BACKWARD: return "BACKWARD";
    case DriveCommand::LEFT:     return "LEFT";
    case DriveCommand::RIGHT:    return "RIGHT";
    default:                     return "STOP";
  }
}

// ── Motor Output Helper (2-Motor Tank / Differential Drive) ──────────────────
void setMotors(bool l1, bool l2, bool r1, bool r2) {
  digitalWrite(PIN_LEFT_IN1,  l1 ? HIGH : LOW);
  digitalWrite(PIN_LEFT_IN2,  l2 ? HIGH : LOW);
  digitalWrite(PIN_RIGHT_IN3, r1 ? HIGH : LOW);
  digitalWrite(PIN_RIGHT_IN4, r2 ? HIGH : LOW);

  uint8_t pwm = (l1 || l2 || r1 || r2) ? MOTOR_SPEED : 0;
  if (PIN_LEFT_ENA >= 0)  analogWrite(PIN_LEFT_ENA, pwm);
  if (PIN_RIGHT_ENB >= 0) analogWrite(PIN_RIGHT_ENB, pwm);
}

void applyDriveCommand(DriveCommand cmd) {
  switch (cmd) {
    case DriveCommand::FORWARD:
      setMotors(true, false, true, false);
      break;
    case DriveCommand::BACKWARD:
      setMotors(false, true, false, true);
      break;
    case DriveCommand::LEFT:
      setMotors(false, true, true, false);
      break;
    case DriveCommand::RIGHT:
      setMotors(true, false, false, true);
      break;
    case DriveCommand::STOP:
    default:
      setMotors(false, false, false, false);
      break;
  }
}

// ── Convert Joystick (X, Y) into Dominant Direction (F / B / L / R / STOP) ──
DriveCommand decodeJoystickDirection(int rawX, int rawY) {
  int x = SWAP_XY_AXES ? rawY : rawX;
  int y = SWAP_XY_AXES ? rawX : rawY;

  if (INVERT_X_AXIS) x = 4095 - x;
  if (INVERT_Y_AXIS) y = 4095 - y;

  int dx = x - JOY_CENTER;
  int dy = y - JOY_CENTER;

  bool xActive = (x > CMD_HIGH_THRESHOLD) || (x < CMD_LOW_THRESHOLD);
  bool yActive = (y > CMD_HIGH_THRESHOLD) || (y < CMD_LOW_THRESHOLD);

  if (!xActive && !yActive) {
    return DriveCommand::STOP;
  }

  // Pick whichever axis is pushed further from center so diagonal movement stays clean
  if (abs(dy) >= abs(dx)) {
    return (dy > 0) ? DriveCommand::FORWARD : DriveCommand::BACKWARD;
  } else {
    return (dx > 0) ? DriveCommand::RIGHT : DriveCommand::LEFT;
  }
}

// ── Shared Packet Parser (Supports BOTH "X...,Y...,B..." String & Binary) ────
void handleIncomingPacket(const uint8_t *data, int len) {
  if (len == sizeof(ControlPacket) && data[0] != 'X') {
    ControlPacket pkt;
    memcpy(&pkt, data, sizeof(pkt));
    latestX   = constrain(static_cast<int>(pkt.rawX), 0, 4095);
    latestY   = constrain(static_cast<int>(pkt.rawY), 0, 4095);
    latestBtn = pkt.buttonState ? 1 : 0;
  } else {
    char msg[48];
    int copyLen = (len < static_cast<int>(sizeof(msg) - 1)) ? len : static_cast<int>(sizeof(msg) - 1);
    memcpy(msg, data, copyLen);
    msg[copyLen] = '\0';

    int x = JOY_CENTER, y = JOY_CENTER, btn = 1;
    if (sscanf(msg, "X%d,Y%d,B%d", &x, &y, &btn) >= 2) {
      latestX   = constrain(x, 0, 4095);
      latestY   = constrain(y, 0, 4095);
      latestBtn = (btn == 0) ? 0 : 1;
    } else {
      return;
    }
  }

  lastPacketMillis = millis();
  hasReceivedAny   = true;
  newPacketFlag    = true;
}

// ── ESP-NOW Receive Callback (Compatible with Arduino-ESP32 v3.x AND v2.x) ───
#if defined(ESP_ARDUINO_VERSION) && (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0))
void OnDataRecv(const esp_now_recv_info_t *info, const uint8_t *incomingData, int len) {
  (void)info;
  handleIncomingPacket(incomingData, len);
}
#else
void OnDataRecv(const uint8_t *mac_addr, const uint8_t *incomingData, int len) {
  (void)mac_addr;
  handleIncomingPacket(incomingData, len);
}
#endif

void setup() {
  Serial.begin(115200);
  delay(500);

  Serial.println("\n====================================================");
  Serial.println("  Physical Remote Control — Simple RC Receiver");
  Serial.println("====================================================");

  pinMode(PIN_LEFT_IN1,  OUTPUT);
  pinMode(PIN_LEFT_IN2,  OUTPUT);
  pinMode(PIN_RIGHT_IN3, OUTPUT);
  pinMode(PIN_RIGHT_IN4, OUTPUT);
  if (PIN_LEFT_ENA >= 0)  pinMode(PIN_LEFT_ENA, OUTPUT);
  if (PIN_RIGHT_ENB >= 0) pinMode(PIN_RIGHT_ENB, OUTPUT);
  pinMode(PIN_STATUS_LED, OUTPUT);

  applyDriveCommand(DriveCommand::STOP);
  digitalWrite(PIN_STATUS_LED, LOW);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(50);

  Serial.print("Factory Hardware MAC : ");
  Serial.println(WiFi.macAddress());

#if USE_CUSTOM_MAC
  if (esp_wifi_set_mac(WIFI_IF_STA, RECEIVER_CUSTOM_MAC) == ESP_OK) {
    Serial.print("Active Custom MAC    : ");
    Serial.println(WiFi.macAddress());
  } else {
    Serial.println("WARN: Failed to set custom MAC, using factory MAC");
  }
#endif

  if (esp_now_init() != ESP_OK) {
    Serial.println("FATAL: Error initializing ESP-NOW!");
    while (true) {
      digitalWrite(PIN_STATUS_LED, !digitalRead(PIN_STATUS_LED));
      delay(200);
    }
  }

  esp_now_register_recv_cb(OnDataRecv);

  // Optional peer registration (helpful if you later add two-way telemetry)
  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, SENDER_MAC, 6);
  peerInfo.channel = ESPNOW_WIFI_CHANNEL;
  peerInfo.encrypt = false;
  esp_now_add_peer(&peerInfo);

  Serial.println("RC Receiver Ready! Waiting for Forward/Backward/Left/Right commands...\n");
}

void loop() {
  unsigned long now = millis();

  // Check link health & failsafe timeout
  bool signalLost = !hasReceivedAny || ((now - lastPacketMillis) > FAILSAFE_TIMEOUT_MS);

  if (signalLost) {
    if (!failsafeActive) {
      failsafeActive = true;
      activeCmd = DriveCommand::STOP;
      applyDriveCommand(activeCmd);
      digitalWrite(PIN_STATUS_LED, LOW);
      Serial.println("[FAILSAFE] Remote signal lost — Motors STOPPED");
    }
    return;
  }

  if (failsafeActive) {
    failsafeActive = false;
    Serial.println("[LINK] Remote connected!");
  }

  digitalWrite(PIN_STATUS_LED, HIGH);

  // Read snapshot from volatile fields
  int x   = latestX;
  int y   = latestY;
  int btn = latestBtn;

  DriveCommand nextCmd = decodeJoystickDirection(x, y);
  bool cmdChanged = (nextCmd != activeCmd);

  if (cmdChanged) {
    activeCmd = nextCmd;
    applyDriveCommand(activeCmd);
  }

  // Print immediately on command change or periodically while active
  if (cmdChanged || (newPacketFlag && (now - lastSerialPrint >= SERIAL_PRINT_MS))) {
    newPacketFlag   = false;
    lastSerialPrint = now;
    Serial.printf("CMD: %-8s | Joy(%4d, %4d) | Btn: %s\n",
                  commandToString(activeCmd),
                  x, y,
                  (btn == 0) ? "PRESSED" : "released");
  }
}
