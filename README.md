# esp-even-cam

Minimal ESP-IDF project for ESP32-CAM + Even G1 BLE text UI.

## Features
- BLE client connection/auth flow reused from `even-watch` (`main/g1_glasses.*`)
- Continuous reconnect attempts if glasses disconnect
- Serial controls:
  - `1` = select/back
  - `2` = next
  - `prompt <text>` = update extra ChatGPT instruction
- Home page options:
  - `Chat`
  - `State: Disconnected/Connected/Running`
  - `Last Answer`
- Chat flow:
  - Displays 3-second countdown
  - Captures ESP32-CAM photo
  - Sends image + instruction to OpenAI Responses API
  - Returns to home and updates status
- Stores answer history in RAM with oldest-first eviction under memory budget

## Configure
1. Set API key in `main/secrets.hpp`:
   - `kOpenAiApiKey = "sk-..."`
2. Build/flash:
   - `idf.py build`
   - `idf.py -p <PORT> flash monitor`

Wi-Fi target is hardcoded to:
- SSID: `Dennys iPhone`
- Password: `denny123`
