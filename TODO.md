# Physical Remote Control — TODO

> **Folder:** `Physical_Remote_Control`  
> **Author:** Muhammad Zeeshan Jamil  
> **Created:** 2026-12-10

---

## Development

- [x] Verify power & charging architecture (`1S 3.7 V ≥ 1200 mAh` LiPo + `TP4056` Type-C with protection + 2-way `ON/OFF` switch)
- [x] Assemble and test physical power & switching circuit on perfboard (zero OFF LED leakage verified)
- [x] Design custom KiCad 10 schematics & dual PCBs (`compact_handheld` 88×56 mm & `wide_gamepad` 120×60 mm — 0 ERC / 0 DRC violations)
- [x] Complete initial firmware (`ESP32-C3 SuperMini` + `ESP-NOW` transmitter in `code/firmware/Remote_Transmitter_ESP32C3/` and simple RC receiver in `code/firmware/RC_Receiver_ESP32/`)
- [ ] Flash ESP-NOW firmware to remote ESP32-C3 SuperMini and test live telemetry with receiver

---

## Documentation & Diagrams

- [x] Complete `README.md`
- [x] Add visual component wiring diagram (`hardware/Remote_Visual_Wiring_Diagram.png`)
- [x] Export KiCad PDFs, BOMs, Gerbers, and 3D renders
- [x] Log V2 roadmap items in `future_additions.txt`

---

## Media

- [x] Add final hardware photos (`media/frontSide.jpeg`, `media/backSide.jpeg`) & demo video to `media/`

---

## GitHub

- [x] Initialize Git repository
- [x] Make initial commits (with `secrets.h` isolated via `.gitignore`)
- [x] Push repository to GitHub (`https://github.com/zeeshan716/Physical_Remote_Control`)

---

## Future Improvements (V2)

- [ ] Add second analog joystick (`GPIO3`, `GPIO4`, `GPIO7`)
- [ ] Add 2-resistor battery percentage divider on `GPIO2` (`ADC1_CH2`)
- [ ] Fabricate compact custom PCB & 3D-printed handheld enclosure
