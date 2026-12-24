# ESP32 firmware (master)

`esp32.ino` is the whole sketch. It owns the Wi-Fi access point, the HTTP server, the WebSocket server, the UART to the Uno, the motor driver and every safety rule.

## Build

- Board: **ESP32 Dev Module** (30-pin board), 240 MHz, 4 MB flash, default partition scheme.
- Library: **WebSockets** by Markus Sattler, for `WebSocketsServer.h`. `WiFi`, `WebServer` and `LittleFS` come with the ESP32 Arduino core.
- The sketch calls `analogWrite()` on the six motor pins, which the 2.x core provides directly; on the 3.x core it still works through the LEDC wrapper.
- Flash the sketch, then upload `data/` to LittleFS with the **arduino-littlefs-upload** plugin (or the older ESP32 data-upload plugin). Without that step the ESP32 answers with a placeholder page telling you to do it.

```
firmware/esp32/
├── esp32.ino
└── data/                 <- upload this folder to LittleFS
    ├── index.html
    ├── app.js
    ├── map3d.js
    ├── style.css
    ├── ai/navigator.js
    ├── ai/uci_model.json
    └── vendor/three.min.js.gz
```

## What it does

| Block | Detail |
|---|---|
| Wi-Fi | `softAP("AI-Rover-3D", "rover1234")`. Set `STA_SSID`/`STA_PASS` to also join a router; empty by default, so the rover stays offline |
| HTTP :80 | serves LittleFS, with transparent `.gz` support so the 600 KB Three.js build ships as a 152 KB file |
| WebSocket :81 | broadcasts telemetry, receives drive commands |
| UART2 | 9600 8N1 on GPIO16 (RX) and GPIO19 (TX), line-buffered, parsed with `sscanf` |
| Motors | L298N on GPIO14/27/26 and GPIO32/33/25, PWM limited to 180 of 255, ramped at 35 per 12 ms |
| Safety | floor IR, front and rear range guards, a 2.5 s command watchdog, and an 80 ms dynamic brake. See the README's safety table |

## Tunables

| Constant | Default | Why you would change it |
|---|---|---|
| `AP_SSID` / `AP_PASS` | `AI-Rover-3D` / `rover1234` | anything you like; the app's default URL does not depend on it |
| `VIRTUAL_POT_MAX` | 180 | the speed ceiling. Lower it for a first run on a smooth floor |
| `ESTOP_OBSTACLE_CM` | 15.0 | the front and rear stop distance |
| `MOVE_WATCHDOG_MS` | 2500 | how long a drive command stays valid with no refresh. The app refreshes every 600 ms |
| `RAMP_STEP_PWM` / `RAMP_INTERVAL_MS` | 35 / 12 | acceleration. Full scale takes about 72 ms |
| `ACTIVE_BRAKE_MS` | 80 | how long both windings are shorted after an emergency stop |
| `LEFT_MOTOR_TRIM` / `RIGHT_MOTOR_TRIM` | 1.00 | per-side trim for a rover that pulls to one side |
| `INVERT_LEFT_MOTORS` / `INVERT_RIGHT_MOTORS` | false | flip a side whose wiring is backwards |

## Notes

- `serveFs()` pumps `readArduinoUART()`, `ws.loop()` and `updateMotorsLoop()` while it streams a gzipped file, so a slow client does not stall telemetry or the motors. The uncompressed path uses `streamFile()`, which does not get that treatment.
- The telemetry packet is 192 bytes on the stack, formatted with `snprintf`, and skipped entirely when no WebSocket client is connected.
- `"phi"` is hard-coded to 0 because the tilt axis is not wired in this build.
