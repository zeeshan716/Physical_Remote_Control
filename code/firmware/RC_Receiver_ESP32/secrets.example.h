#pragma once
#include <stdint.h>

// ============================================================================
// ESP-NOW RECEIVER MAC ADDRESS & CHANNEL CONFIGURATION (TEMPLATE)
// Copy this file to "secrets.h" in the same folder before compiling.
// ("secrets.h" is excluded from Git via .gitignore)
// ============================================================================

// Must match the transmitter's USE_CUSTOM_MAC setting:
// - true  : Sets this Receiver to RECEIVER_CUSTOM_MAC so both boards talk out-of-the-box.
// - false : Uses this board's real factory MAC (copy WiFi.macAddress() into the
//           Transmitter's secrets.h -> RECEIVER_MAC).
#define USE_CUSTOM_MAC true

// Locally-administered unicast custom MAC for THIS Receiver (Robot / RC Car):
static const uint8_t RECEIVER_CUSTOM_MAC[6] = {0xAA, 0xEE, 0xDD, 0xCC, 0xBB, 0x02};

// Optional peer MAC of the Remote Transmitter:
static const uint8_t SENDER_MAC[6]          = {0xAA, 0xEE, 0xDD, 0xCC, 0xBB, 0x01};

// Must match transmitter channel (0 = current default channel):
#define ESPNOW_WIFI_CHANNEL 0
