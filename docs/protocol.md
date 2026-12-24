# Protocol reference

Every message that crosses a wire in this project, read out of the two firmware files and the web app. Nothing here is aspirational: if it is listed, the code sends or accepts it.

## 1. Arduino Uno to ESP32, UART at 9600 8N1

One line per message, terminated by `\n`. Field separators are commas. The Uno uses `SoftwareSerial` on D10/D11, so the link is independent of the USB port.

### Distance sample

```
D:<theta>,<r_front>,<r_rear>,<ir_l>,<ir_r>
D:105,87,300,0,1
```

| Field | Type | Meaning |
|---|---|---|
| `theta` | int, 0 to 180 | pan angle in degrees at the moment of measurement |
| `r_front` | int cm | front range, 4 to 160, or `300` for "clear or invalid" |
| `r_rear` | int cm | rear range, same encoding |
| `ir_l`, `ir_r` | 0 or 1 | floor IR, 1 means hazard (the module pulls `HIGH`) |

`300` is the firmware's `CLEAR_CM` constant. It is produced by a `pulseIn` timeout, by a reading outside 4 to 160 cm, or by a three-ping median that disagrees by more than 15 cm between all pairs.

### IR change

```
I:<ir_l>,<ir_r>
I:1,0
```

Sent whenever either IR state changes, from the main loop and from inside the servo settle waits. It exists so a floor edge is reported without waiting for the next distance sample.

### Scan complete

```
DONE
```

Sent once at the end of a full 13-sector scan, after the turret parks at 90°.

### Commands from the ESP32 to the Uno

| Byte | Effect |
|---|---|
| `S` | run one full scan: park at 0°, measure all 13 sectors at 110 ms spacing, park at 90°, send `DONE` |
| `H` | park the turret at 90° and reset the sweep direction |

Only single characters are read; the ESP32 writes one byte per command.

## 2. Browser to ESP32, WebSocket on port 81

JSON objects, one per frame. The ESP32 parses them with hand-rolled string helpers, not a JSON library, so keep the shape exactly as below: a top-level `"cmd"` string, values without nested objects.

| Command | Fields | Effect |
|---|---|---|
| `PING` | `ts` (number) | replies `{"type":"pong","ts":<echo>}` so the app can show round-trip time |
| `STOP` | none | zero both motors immediately |
| `MOVE` | `dir` (`F`/`B`/`L`/`R`), `spd` (0 to 255), `dur` (ms, 0 = until the next command) | differential drive; `spd` is clamped to 180 by the firmware |
| `DIFF` | `l_spd`, `r_spd` (-255 to 255), `dur` | independent wheel speeds; this is what the joystick and the planner use |
| `SAFETY` | `enabled` (bool) | enables or disables the onboard E-stop rules |
| `SCAN_3D` | none | stop the motors and send `S` to the Uno |
| `HOME_TURRET` | none | send `H` to the Uno |

Example:

```json
{"cmd":"DIFF","l_spd":-140,"r_spd":140,"dur":0}
```

Any command that arrives while the rover is moving also resets the 2500 ms watchdog.

## 3. ESP32 to browser, WebSocket on port 81

| Packet | Fields | When |
|---|---|---|
| `scan` | `theta`, `phi`, `r_front`, `r_rear`, `ir_l`, `ir_r`, `v_max`, `estop` | on every `D:` and `I:` line from the Uno, roughly 7 times a second while sweeping |
| `scan_complete` | none | when the Uno finishes a full scan |
| `pong` | `ts` | reply to `PING` |

```json
{"type":"scan","theta":90,"phi":0,"r_front":45.2,"r_rear":110.0,"ir_l":0,"ir_r":0,"v_max":180,"estop":0}
```

| Field | Notes |
|---|---|
| `phi` | the tilt angle. Always `0` in this build: the tilt axis is not wired |
| `v_max` | the speed cap, constant `180` (`VIRTUAL_POT_MAX`) |
| `estop` | non-zero for exactly one packet after an onboard stop: 1 left IR, 2 right IR, 3 both, 4 front obstacle, 5 rear obstacle, 6 watchdog |

The blueprint's frozen contract also lists `temp` and `vault` fields. This firmware does not send them, and the app does not read them.

## 4. HTTP on port 80

| Route | Returns |
|---|---|
| `/api/status` | `{"ap_ip","ws_port","littlefs","uart_ok","theta","r_front","r_rear","v_max"}`. `uart_ok` goes false if no line has arrived from the Uno for 2.5 s |
| anything else | the matching file from LittleFS, or `index.html` for `/`. A `.gz` file next to the requested path is served with `Content-Encoding: gzip` |
| 404 fallback | a placeholder page telling you to upload `esp32/data/` to LittleFS |

Every response carries `Access-Control-Allow-Origin: *`. `/vendor/*` is cached for a day; everything else is `no-cache`, which is what makes editing the app and refreshing work.
