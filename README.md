# Physical Remote Control (ESP32-C3 SuperMini + ESP-NOW)

> **Author:** Muhammad Zeeshan Jamil  
> **MCU:** ESP32-C3 SuperMini (`ESP-NOW` 2.4 GHz low-latency wireless protocol)  
> **Power Architecture:** `1S` (`3.7 V`, `≥ 1200 mAh` LiPo pouch battery) + `TP4056` Type-C Charger & Protection (`DW01A` + `8205A`)

---

## Overview

A compact handheld physical wireless remote control built around the **ESP32-C3 SuperMini** using **ESP-NOW** for fast, connectionless robot / vehicle control.

The power stage uses a **single `3.7 V` (`≥ 1200 mAh`) flat LiPo battery** wired permanently to a **Type-C `TP4056` charger + protection module (`B+` / `B-`)**, with a **2-way SPDT slide switch** on the protected `OUT+` rail feeding the SuperMini's `5V` LDO input pin (`ME6211C33` ultra-low-dropout `3.3 V` regulator) and a Red Power-ON indicator LED. This architecture gives:
- **Zero OFF-state battery leakage** (physical switch air-gap on `OUT+`, and internal MOSFET reverse-blocking inside `TP4056` so no charge LED glows when unplugged).
- **Full-time over-discharge, over-charge, and short-circuit protection** (`DW01A` + `8205A` on `OUT-`), plus USB-C charging anytime (including C-to-C cables).
- **Safe `0–3.3 V` analog joystick range** by powering the `KY-023` joystick from the SuperMini's regulated `3V3` pin into Wi-Fi-safe `ADC1` channels (`GPIO1` and `GPIO0`).

![Visual Component Wiring Diagram](hardware/Remote_Visual_Wiring_Diagram.png)

### Physical Prototype Build Photos

| Front Side (Components) | Back Side (Point-to-Point Wiring) |
| :---: | :---: |
| ![Front Side](media/frontSide.jpeg) | ![Back Side](media/backSide.jpeg) |

---

## Hardware Requirements

### Working Physical Perfboard Build (`v1.0`)

| Component | Quantity | Notes |
|-----------|----------|-------|
| **ESP32-C3 SuperMini** | 1 | Main MCU & 2.4 GHz ESP-NOW transmitter (mounted on two 8-pin female headers) |
| **3.7 V Flat LiPo Battery (`≥ 1200 mAh`)** | 1 | `1S` rechargeable pouch cell (`3.7 V` nominal, `4.2 V` full) |
| **TP4056 Type-C Charger + Protection Board** | 1 | 6-pad module (`IN+/IN-`, `B+/B-`, `OUT+/OUT-`) with `DW01A` + `8205A` |
| **KY-023 Dual-Axis Analog Joystick** | 1 | 5-pin thumbstick (`GND`, `+5V` fed from `3V3`, `VRx`, `VRy`, `SW`) |
| **2-Way SPDT Mini Slide Switch** | 1 | Power `ON / OFF` switch on `TP4056 OUT+` |
| **5 mm Red LED + `1 kΩ` Resistor** | 1 + 1 | Power-ON indicator on switched battery rail |

*(Note: The physical perfboard prototype runs cleanly without external smoothing capacitors; the custom KiCad PCB layouts in `hardware/kicad_designs/` optionally include footprints for `C1 = 100 µF` + `C2 = 100 nF` at `5V_IN` and `C3 = 100 nF` at the joystick `3V3` rail for extra RF/ADC noise filtering.)*

---

## Pin Mapping (ESP32-C3 SuperMini)

With the SuperMini's **USB-C port facing UP** and **red ceramic antenna facing DOWN**:

| Module / Signal | ESP32-C3 SuperMini Pin | Side & Position | Notes |
|-----------------|------------------------|-----------------|-------|
| Switched Battery `+` (`3.5–4.2 V`) | **`5V`** | Right row, Pin 1 (top) | Feeds onboard `ME6211C33` `3.3 V` LDO |
| Common System Ground (`TP4056 OUT-`) | **`GND`** | Right row, Pin 2 | Common return path |
| Joystick `+5V` (VCC) | **`3V3`** | Right row, Pin 3 | **Must use `3V3` (not `5V`)** so ADC stays `≤ 3.3 V` |
| Joystick `VRx` (X-Axis) | **`GPIO1`** (`ADC1_CH1`) | Right row, Pin 7 | `ADC1` works simultaneously with ESP-NOW / Wi-Fi |
| Joystick `VRy` (Y-Axis) | **`GPIO0`** (`ADC1_CH0`) | Right row, Pin 8 (bottom) | `ADC1` works simultaneously with ESP-NOW / Wi-Fi |
| Joystick `SW` (Pushbutton) | **`GPIO6`** | Left row, Pin 2 | Digital input with internal `INPUT_PULLUP` (active `LOW`) |
| Onboard Status LED | **`GPIO8`** | Onboard SMD Blue LED | Active `LOW`; flashes on ESP-NOW send status |

*(Pins `GPIO3`, `GPIO4`, `GPIO7`, and `GPIO2` are kept free for a future second joystick and battery-level voltage divider — see [`future_additions.txt`](future_additions.txt).)*

---

## Firmware Setup & Upload (`Arduino IDE` / `Arduino CLI`)

### 1. Transmitter (`ESP32-C3 SuperMini` Remote)
1. Go to [`code/firmware/Remote_Transmitter_ESP32C3/`](code/firmware/Remote_Transmitter_ESP32C3/).
2. Copy `secrets.example.h` to `secrets.h` (kept out of Git via `.gitignore`):
   ```cpp
   #pragma once
   #include <stdint.h>

   #define USE_CUSTOM_MAC true
   static const uint8_t REMOTE_CUSTOM_MAC[6] = {0xAA, 0xEE, 0xDD, 0xCC, 0xBB, 0x01};
   static const uint8_t RECEIVER_MAC[6]      = {0xAA, 0xEE, 0xDD, 0xCC, 0xBB, 0x02};
   #define ESPNOW_WIFI_CHANNEL 0
   ```
3. Set `RECEIVER_MAC` to your robot/receiver ESP32's MAC address (or keep `USE_CUSTOM_MAC true` if using the matching RC receiver sketch below).

### 2. Simple RC Receiver (`Forward / Backward / Left / Right / Stop`)
1. Go to [`code/firmware/RC_Receiver_ESP32/`](code/firmware/RC_Receiver_ESP32/).
2. Copy `secrets.example.h` to `secrets.h` (matching the transmitter's custom MAC pair `{0xAA, 0xEE, 0xDD, 0xCC, 0xBB, 0x02}` out of the box).
3. Wire your 2-motor H-bridge (`L298N` / `TB6612FNG` / `MX1508`) to the default ESP32 pins (`IN1 = GPIO26`, `IN2 = GPIO27`, `IN3 = GPIO14`, `IN4 = GPIO12`, plus optional PWM `ENA/ENB`) and upload `RC_Receiver_ESP32.ino` to any ESP32 board.
   - Includes a **`400 ms` safety failsafe** (automatically stops motors if the remote switches off or loses signal) and axis invert/swap flags (`INVERT_X_AXIS`, `INVERT_Y_AXIS`, `SWAP_XY_AXES`).

### 3. Arduino IDE Board Settings (Transmitter)
| Setting | Value |
|---------|-------|
| **Board** | `ESP32C3 Dev Module` |
| **USB CDC On Boot** | **`Enabled`** *(Required for `Serial.print` over SuperMini USB-C!)* |
| **Flash Size** | `4MB (32Mb)` |
| **Upload Speed** | `921600` |

> **Tip if SuperMini doesn't appear as a COM port on first upload:** Hold the **`BOOT`** button, tap **`RST`**, release **`BOOT`**, and click **Upload**.

---

## Custom KiCad 10 Schematics & Dual PCB Designs

> **Untested Hardware Notice:** While both KiCad 10 designs pass automated ERC and DRC checks (`0` errors, `0` warnings), **I have not fabricated, printed, or physically tested these PCBs yet.** They are shared as an initial starting point and may still contain layout, footprint, or ergonomic flaws that I plan to verify and improve in future revisions. Always inspect footprints against your physical modules (especially the `TP4056` pad spacing) before ordering.

Two DRC/ERC-clean (`0` errors, `0` warnings) 2-layer KiCad 10 designs + production Gerbers, BOMs, PDFs, and 3D renders are included under [`hardware/kicad_designs/`](hardware/kicad_designs/):
1. **[`compact_handheld/`](hardware/kicad_designs/compact_handheld/):** Compact `88 × 56 mm` single-stick handheld carrier PCB.
2. **[`wide_gamepad/`](hardware/kicad_designs/wide_gamepad/):** Ergonomic `120 × 60 mm` two-hand gamepad carrier PCB with room reserved on the right side for V2 expansion.

---

## Project Structure

```text
Physical_Remote_Control/
├── code/
│   └── firmware/
│       ├── Remote_Transmitter_ESP32C3/
│       │   ├── Remote_Transmitter_ESP32C3.ino   # ESP32-C3 SuperMini ESP-NOW transmitter
│       │   └── secrets.example.h                # Safe template for MAC addresses (copy to secrets.h)
│       └── RC_Receiver_ESP32/
│           ├── RC_Receiver_ESP32.ino            # Simple Forward/Backward/Left/Right RC receiver
│           └── secrets.example.h                # Safe template for MAC addresses (copy to secrets.h)
├── docs/                                        # Design notes & calculations
├── hardware/
│   ├── Remote_Visual_Wiring_Diagram.png         # Easy visual wiring reference
│   └── kicad_designs/
│       ├── compact_handheld/                    # 88x56 mm KiCad 10 project, Gerbers & 3D renders
│       └── wide_gamepad/                        # 120x60 mm KiCad 10 project, Gerbers & 3D renders
├── media/
│   ├── frontSide.jpeg                           # Physical perfboard prototype (top view)
│   └── backSide.jpeg                            # Physical perfboard prototype (bottom wiring)
├── simulation/
├── future_additions.txt                         # V2 roadmap (Joystick #2 + GPIO2 battery monitor)
├── README.md
├── TODO.md
├── LICENSE
└── .gitignore
```

---

## License

Licensed under the MIT License — see [LICENSE](LICENSE) for details.
