# ESP32_ALARM

Standalone cellular (2G GPRS/TLS) security radar & alarm hub on ESP32 (`ESP-IDF v6.1`).

- `radar_hub/` — Main ESP32 firmware (`HLK-LD2450`, `SIM800C` SMS/Call + raw-TCP Mbed TLS Bale bot, actuators, raw flash A/B config + ring log).
- `cam_node/` — `AI-Thinker ESP32-CAM` (`OV2640`) SPI slave snapshot node.
- `tools/` — Single-USB `ESP32-CAM` flasher over `radar_hub`.

Before building `radar_hub`, copy `radar_hub/main/secrets.h.example` to `radar_hub/main/secrets.h` and fill in your credentials.
