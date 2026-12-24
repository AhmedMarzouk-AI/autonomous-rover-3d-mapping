# Arduino Uno firmware (slave)

`arduino.ino` is the whole sketch. It reads the sensors, aims the pan servo and prints one line per measurement to the ESP32. It never drives the motors and never touches the network.

## Build

- Board: **Arduino Uno**
- Libraries: none. `SoftwareSerial` ships with the IDE.
- Upload over USB. The ESP32 link lives on D10/D11, not on the hardware UART, so there is nothing to disconnect before flashing.

## What it does

| Block | Detail |
|---|---|
| Servo | Timer1, fast PWM with `ICR1 = 39999` and a /8 prescaler: 50 Hz, 0.625 to 2.375 ms. `OCR1A` is the angle |
| Ultrasonic | three pings per reading, median of three, with two 8 ms gaps; readings outside 4 to 160 cm, or three pings that disagree by more than 15 cm on every pair, become `CLEAR_CM` (300) |
| Floor IR | polled in the main loop, inside every servo wait, and once between the two ultrasonic reads; a change is sent immediately as `I:` |
| Sweep | 13 sectors at 15° spacing, one sector per `SWEEP_MS` (140 ms), ping-ponging between 0° and 180° |
| Full scan | on `S`: park at 0°, measure all 13 sectors at 110 ms spacing, park at 90°, send `DONE` |

Timing consequences of those constants are worked out in the top-level README, section "The scan cycle, and what it costs the control loop".

## Tunables

| Constant | Default | Why you would change it |
|---|---|---|
| `SWEEP_MS` | 140 | lower is a faster sweep and a shorter blind window, at the cost of letting the servo settle |
| `PAN_SECTORS` | 13 | the sweep step is hard-coded as `idx * 15`, so change both together |
| `IR_HAZARD_STATE` | `HIGH` | flip to `LOW` if your IR modules pull low on detection |
| `SERVO_INVERT_DIR` | `false` | set true if the turret sweeps the wrong way |
| `MIN_VALID_CM` / `MAX_VALID_CM` | 4 / 160 | narrow the window if your room has soft furnishings that give short false echoes |
| `FRONT_OFFSET_CM` / `REAR_OFFSET_CM` | 0 / 0 | mechanical offset from the pivot to the sensor face |

## Notes

- `espSerial` is a `SoftwareSerial`, so it cannot receive while `pulseIn` is blocking for up to 12 ms per ping. The ESP32 only sends single command bytes, and a missed one is harmless: the app re-sends.
- The sketch drains the serial buffer at the end of a full scan, so a command sent during a 3 second scan is discarded rather than acted on late.
