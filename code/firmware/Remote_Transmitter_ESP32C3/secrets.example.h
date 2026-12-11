#pragma once
#include <stdint.h>

// ============================================================================
// ESP-NOW MAC ADDRESS & CHANNEL CONFIGURATION (TEMPLATE)
// Copy this file to "secrets.h" in the same folder and set your MAC addresses.
// ("secrets.h" is protected by .gitignore so personal device MACs aren't pushed)
// ============================================================================

// Set to true if both your Remote and Receiver use esp_wifi_set_mac() custom MACs.
// Set to false if you want to keep the Remote's factory MAC and send to your
// Receiver ESP32's real factory MAC address (printed by WiFi.macAddress()).
#define USE_CUSTOM_MAC true

// Locally-administered unicast custom MAC for THIS Remote (Sender):
static const uint8_t REMOTE_CUSTOM_MAC[6] = {0xAA, 0xEE, 0xDD, 0xCC, 0xBB, 0x01};

// Target MAC address of your Robot / Receiver ESP32:
static const uint8_t RECEIVER_MAC[6]      = {0xAA, 0xEE, 0xDD, 0xCC, 0xBB, 0x02};

// ESP-NOW Wi-Fi Channel (0 = use current default channel, typically Channel 1):
#define ESPNOW_WIFI_CHANNEL 0
