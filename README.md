<p align="center"><img src="photos/rover-exhibition-bench.jpg" width="430" alt="The finished rover on the exhibition bench: two-layer acrylic chassis, pan turret with the front ultrasonic sensor, breadboard with both microcontrollers, and the laptop dashboard running behind it"></p>

# AI-Assisted 3D Mapping & Autonomous Obstacle-Avoidance 4WD Rover

A four-wheel-drive rover that builds a 3D map of a room and drives to a point you tap on a screen, with **no camera, no GPS, no internet and no cloud**. Two microcontrollers split the job: an Arduino Uno does nothing but measure distance and aim the sensor turret, and an ESP32 owns the Wi-Fi, the motors and the safety logic. Any phone or laptop browser on the rover's own access point renders the live proximity heatmap with Three.js and runs the navigation AI locally.

Built for the Robotics course, Computer and Robotics Engineering, Faculty of Engineering, Menoufia National University (2026/27), and demonstrated live at the faculty's Engineering Project Exhibition.

**Author:** Ahmed Marzouk (team coordinator) · **Teammate:** Ahmed Mohamed Abdel-Moneim Mohamed · **Supervisor:** Dr. Emad El-Sheikh · **Teaching assistant:** Eng. Amany Ibrahim

| | |
|---|---|
| **Perception** | 2 × HC-SR04 ultrasonic (front on a pan turret, rear on the bumper), 2 × floor IR |
| **Drive** | 4 DC gear motors through an L298N, PWM with a ramped setpoint |
| **Control** | ESP32 master + Arduino Uno slave, 9600 baud UART with a 1k/2k divider |
| **UI** | Three.js PWA served from the ESP32's own LittleFS, WebSocket JSON at ~7 Hz |
| **AI** | In the browser: dead reckoning, 90×90 occupancy grid, A*, potential fields, an 18-48-24-5 MLP |
| **Network** | Wi-Fi AP `AI-Rover-3D`, HTTP :80, WebSocket :81. No router, no internet |

---

## What it does

- The front ultrasonic sensor sweeps a 180° arc in 13 steps of 15°, and the Uno streams every reading up the UART as a one-line text packet.
- The ESP32 re-broadcasts each reading over WebSocket as JSON, together with the rear range and both floor IR states.
- The browser turns each reading into a cell in a 90×90 occupancy grid (9 m × 9 m at 10 cm per cell) and a voxel in a 3D heatmap, coloured by how close the obstacle is.
- Tap the floor in the 3D view, or type a distance and bearing, and the planner runs A* over the grid, then steers with potential fields, replanning every five control ticks.
- A small neural network, exported from a sonar-navigation dataset, votes on the avoidance turn when the path is blocked.
- Everything runs on the rover's own Wi-Fi. The phone or laptop is a display and a brain, nothing more.

## Photos

<p align="center">
  <img src="photos/booth-with-poster.jpg" width="300" alt="The rover's exhibition booth with the project poster behind it">
  <img src="photos/live-demo-visitors.jpg" width="420" alt="The rover being demonstrated to visitors at the exhibition">
  <img src="photos/exhibition-poster.jpg" width="420" alt="The project poster: AI-Assisted 3D Mapping and Autonomous Obstacle-Avoidance 4WD Rover">
</p>

Left: the booth, with the poster and the rover running its dashboard on the laptop. Centre: a live demonstration. Right: the poster, which lists the future-work targets that this README treats as targets, not results (see [Future work](#future-work-from-the-poster)).

---

## Architecture: three layers

![System architecture](docs/architecture.svg)

**Layer 1, hardware and motion (Arduino Uno).** The Uno is deliberately dumb. It reads two ultrasonic sensors with a three-ping median filter, watches two floor IR sensors, drives one SG90 servo with hardware Timer1 PWM, and prints one line per measurement. It never sees the network and never decides where to go.

**Layer 2, communication and routing (ESP32).** The ESP32 is the master. It hosts a Wi-Fi access point, serves the whole web app out of LittleFS on port 80, runs a WebSocket server on port 81, parses the Uno's text lines, and drives the L298N directly with PWM and direction pins. It also holds the safety supervisor: every path that can stop the motors lives here (see [Safety](#safety-every-path-that-stops-the-motors)).

**Layer 3, AI and user interface (browser).** A vanilla JavaScript PWA. `app.js` owns the WebSocket, the 10 Hz control loop and the operating modes. `map3d.js` owns the Three.js scene: rover model, sensor beam, voxel heatmap, path ribbon. `ai/navigator.js` owns the estimation and planning: pose integration, occupancy grid, A*, potential fields, and the MLP forward pass. `ai/uci_model.json` is the trained network.

The three layers talk over exactly two links: a Wi-Fi WebSocket between the browser and the ESP32, and a 9600 baud UART between the ESP32 and the Uno.

### What is in this build, and what is still on the blueprint

The two PDFs in [`docs/`](docs/) are the approved specification: a 5-page architecture document and a 16-page master engineering blueprint. The firmware here implements the sensing, driving, telemetry and navigation core of that specification, not all of it. So that nobody has to guess, this is the honest split:

| Feature | In the blueprint | In this repository |
|---|---|---|
| 4 DC motors, L298N, PWM with ramping | yes | **yes** (driven by the ESP32, not the Uno) |
| Front ultrasonic on a horizontal pan axis | yes | **yes** (SG90 on D9, 13 sectors of 15°) |
| Vertical tilt axis, 3 elevation layers (φ = 0/20/40°) | yes | **no**: the telemetry always sends `"phi":0` |
| Horizontal pan by a 28BYJ-48 stepper + ULN2003 | yes | **no**: the servo does the panning, there is no stepper code |
| Rear ultrasonic | yes | **yes** |
| Two floor IR sensors | yes | **yes** |
| LM35DZ temperature on the dashboard | yes | **no**: no ADC read, no `temp` field in the telemetry |
| Potentiometer as a hardware speed ceiling | yes | **no**: the cap is the constant `VIRTUAL_POT_MAX` = 180 |
| Delivery vault, keypad, LCD 1602, latch servo | yes | **no** |
| Wi-Fi AP, WebSocket JSON, LittleFS hosting | yes | **yes** |
| 3D heatmap, dead reckoning, sonar flow correction | yes | **yes** |
| Occupancy grid, A*, potential fields, MLP | yes | **yes** |
| Frontier exploration, return-to-home | yes | **no** |
| CSV logger for imitation-learning data | yes | **no** |

Two consequences worth knowing before you read the AI section: the overhang input of the network is a constant in this build (φ is always 0, so the overhang array never leaves its initial value), and the app has two of the three operating modes.

---

## Hardware and pin map

Everything below is read out of the firmware source, not out of the PDFs. Where the two disagree, the firmware is what the rover actually ran.

### Arduino Uno (slave)

| Pin | Connects to | Direction | Notes |
|---|---|---|---|
| D2 | Left floor IR sensor, `OUT` | in | `IR_HAZARD_STATE` is `HIGH`, i.e. this module pulls high on detection |
| D3 | Right floor IR sensor, `OUT` | in | same |
| D4 | Front HC-SR04 `TRIG` | out | front sensor sits on the pan turret |
| D5 | Front HC-SR04 `ECHO` | in | `pulseIn`, 12 ms timeout |
| D6 | Rear HC-SR04 `TRIG` | out | |
| D7 | Rear HC-SR04 `ECHO` | in | `pulseIn`, 12 ms timeout |
| D9 | SG90 pan servo, signal | out | Timer1 channel A, 50 Hz, 0.625 to 2.375 ms pulse |
| D10 | ESP32 GPIO19 (TX2) | in | SoftwareSerial RX, direct wire |
| D11 | Voltage divider, then ESP32 GPIO16 (RX2) | out | SoftwareSerial TX, **must not** be wired straight to the ESP32 |
| D13 | Onboard LED | out | lit during a full scan |
| 5V / GND | +5V Rail A / common ground | power | |

The Arduino drives no motors in this build. The motor pins in the blueprint's Uno table (D2 to D7 for the L298N) belong to an earlier revision.

### ESP32 (master)

| Pin | Connects to | Notes |
|---|---|---|
| GPIO14 | L298N `ENA` | left-side PWM, 0 to 180 of 255 |
| GPIO27 | L298N `IN1` | left direction |
| GPIO26 | L298N `IN2` | left direction |
| GPIO25 | L298N `IN3` | right direction |
| GPIO33 | L298N `IN4` | right direction |
| GPIO32 | L298N `ENB` | right-side PWM |
| GPIO16 | UART2 RX, from the divider | receives the Uno's `D:` and `I:` lines |
| GPIO19 | UART2 TX, to Arduino D10 | sends `S` (full scan) and `H` (park the turret) |
| GPIO2 | onboard LED | not used by this firmware |
| VIN / GND | +5V Rail B / common ground | |

`ENA`/`ENB` are driven in software, so both jumper caps must be removed from the L298N.

### The UART link and its voltage divider

The Uno transmits at 5 V. The ESP32's pins are 3.3 V and are not 5 V tolerant. The divider sits on the Uno's transmit line only:

```
Arduino D11 ──[ R1 1k ]──┬──> ESP32 GPIO16 (RX2)
                          │
                        [R2 1k]
                          │
                        [R3 1k]
                          │
Common GND ───────────────┴──   V = 5 V × 2k / (1k + 2k) = 3.33 V
```

The return line, ESP32 GPIO19 to Arduino D10, needs no divider: 3.3 V is a valid logic high for a 5 V ATmega.

Two things to check against the blueprint here, because both would stop the link from working:

1. **The divider has to be on D11, not D1.** The blueprint's schematic shows it on D1 (the hardware UART TX). This firmware uses `SoftwareSerial` on D10/D11 instead, so D11 is the pin that carries 5 V. Wiring the divider to D1 leaves D11 unprotected and the ESP32 receiving nothing.
2. **The baud rate is 9600, not 115200.** `SoftwareSerial` on an ATmega328P is unreliable at 115200, so 9600 was the right call; the blueprint's 115200 figure predates the switch.

A useful side effect of using D10/D11 rather than D0/D1: USB uploads to the Uno never conflict with the UART link, so the "disconnect D0/D1 before flashing" step in the blueprint does not apply.

### Wiring figures from the build

These are the project's own wiring drawings. The first one shows the divider (on D1, per the note above), the second the motor routing, the third the peripheral pinout reference, the fourth the layer-1 deck layout.

<p align="center">
  <img src="docs/wiring/uart-voltage-divider.jpg" width="300" alt="UART voltage divider between the Arduino and the ESP32">
  <img src="docs/wiring/motor-routing-l298n.jpg" width="300" alt="Motor routing from the L298N to the four wheels">
</p>
<p align="center">
  <img src="docs/wiring/pinout-cheatsheet.jpg" width="300" alt="Pinout cheat sheet for the LM35, SG90, LCD, keypad and ULN2003">
  <img src="docs/wiring/layer1-deck.jpg" width="300" alt="Layer 1 deck layout: motors, drivers, IR sensors, battery">
</p>

---

## Operating modes

The app has two modes plus a manual safety brake. The blueprint specifies a third mode that this build does not contain.

### 1. Manual driving (RC mode)

A virtual joystick, a D-pad, and WASD or arrow keys. The joystick is differential: pushing right drives the left wheels harder than the right. Speed comes from a slider, clamped to the cap the ESP32 reports. The 3D map keeps updating while you drive, which is the point: you are watching the rover's own model of the room build up under your thumb.

Before any manual command leaves the browser, `app.js` runs the same safety test the ESP32 will run again: floor IR triggered, front closer than 20 cm, or rear closer than 20 cm while reversing, and the browser sends `STOP` instead. Untick "Safety Brake" to disable both the browser check and the onboard one.

### 2. Vector goal (AI navigation)

Give a target as a distance and a bearing (`90°` is straight ahead, `135°` is forward-left), or tap the floor in the 3D view to drop a goal anywhere in the map. The rover then runs a loop every 100 ms:

1. Integrate the pose from the commanded PWM and the elapsed time, using the calibrated 100 cm time and 90° turn time, corrected by sonar flow (front and rear range deltas while driving straight).
2. Replan with A* every 5 ticks, or immediately if the next ten path points contain an obstacle cell.
3. Compute an attractive force toward the next waypoint at least 35 cm away, add repulsive forces from every sector closer than 48 cm, and convert the resultant into a differential drive command.
4. If anything is closer than 24 cm ahead: back out if both sides are also tight, otherwise turn, choosing the side by the MLP's vote when its confidence is above 0.55 and by raw clearance otherwise.
5. If something is closer than 24 cm ahead and the last full scan was more than 8 s ago, it stops and runs a 180° scan instead of taking the avoidance turn.

Status text on the panel tells you which branch fired: `A* ROUTE`, `DIRECT SEEK`, `AVOID LEFT`, `DEAD-END BACKOUT`, `IR AVOID`, `ARRIVED`.

### 3. Autonomous exploration (specified, not implemented)

The blueprint's third mode: find the widest unexplored frontier, drive to it, scan it, repeat, and return home by reversing the recorded path. There is no frontier code and no return-to-home code in `navigator.js`. What exists is the machinery a frontier planner would need: the occupancy grid tracks unknown cells (state 0), known free (1), obstacles (2) and IR hazards (3), and the trail array keeps the last 400 poses.

---

## Safety: every path that stops the motors

`fastBrakeNow()` is the hard stop: it zeroes both targets, pulls all four direction pins low and drives `ENA`/`ENB` to 255 for 80 ms, which shorts both motor windings (dynamic braking), then releases to 0. Normal moves ramp at 35 PWM every 12 ms, so 0 to full takes about 72 ms; a brake skips the ramp entirely.

| # | Trigger | Evaluated in | Condition | Code |
|---|---|---|---|---|
| 1 | Left floor IR, driving forward | ESP32, on every `I:`/`D:` line | `ir_l` and `l + r > 20` | `ESTOP_IR_LEFT` |
| 2 | Right floor IR, driving forward | same | `ir_r` and `l + r > 20` | `ESTOP_IR_RIGHT` |
| 3 | Both floor IR, driving forward | same | both high | `ESTOP_IR_BOTH` |
| 4 | Front obstacle, driving forward | same | `r_front < 15.0 cm` **and** `60° ≤ θ ≤ 120°` | `ESTOP_FRONT_OBSTACLE` |
| 5 | Rear obstacle, reversing | same | `r_rear < 15.0 cm` and `l + r < -20` | `ESTOP_REAR_OBSTACLE` |
| 6 | Command watchdog | `updateMotorsLoop()` | target non-zero and no new command for 2500 ms | `ESTOP_WATCHDOG` |
| 7 | Timed move expired | `updateMotorsLoop()` | `dur` elapsed | plain `stopMotors()` |
| 8 | Last WebSocket client gone | `onWsEvent()` | zero clients | plain `stopMotors()` |
| 9 | Browser pre-check | `app.js` `drive()` | IR high, or front/rear under 20 cm in the direction of travel | `STOP` sent instead of the command |
| 10 | E-STOP button or spacebar | `app.js` `haltAll()` | user action | `STOP`, mode back to manual |
| 11 | Safety disabled | `SAFETY` command | `safetyEnabled = false` | rows 1 to 5 are bypassed entirely |

How quickly each one can fire, using the timing measured in [the scan section](#1-the-scan-cycle-and-what-it-costs-the-control-loop):

| Path | Latency from the physical event |
|---|---|
| Floor IR (rows 1 to 3) | at most 52 ms, the length of one blocked ultrasonic read, plus about 1 ms of UART |
| Front obstacle (row 4) | at most 1.68 s. The guard only evaluates while the turret is inside ±30° of straight ahead, which is 10 of every 24 packets |
| Rear obstacle (row 5) | about 190 ms, because the rear sensor is read on every sector |
| Watchdog (row 6) | 2.5 s |

Row 4 is the important one, and it is the honest version of the collision story: between passes of the front cone, a new obstacle straight ahead is protected by the floor IR sensors only. That is a property of sweeping one sensor across the arc, and it is exactly why a measured collision rate has to come from a bench test rather than from an argument.

---

## Flash and run

### 1. Arduino Uno (sensors and turret)

Open `firmware/arduino/arduino.ino` in the Arduino IDE.

- Board: **Arduino Uno**. No external libraries: `SoftwareSerial` ships with the IDE.
- Upload over USB. D10/D11 are the link, so there is nothing to disconnect.
- Nothing in this sketch needs calibrating; the sensor offsets are `FRONT_OFFSET_CM` and `REAR_OFFSET_CM`, both 0.

### 2. ESP32 (Wi-Fi, motors, web server)

Open `firmware/esp32/esp32.ino`.

- Board: **ESP32 Dev Module** (or your 30-pin board's equivalent), 240 MHz, 4 MB flash.
- Library: **WebSockets** by Markus Sattler (`WebSocketsServer.h`). `WiFi`, `WebServer` and `LittleFS` come with the ESP32 core.
- The sketch uses `analogWrite()` directly, which is what the 2.x core provides; on the 3.x core it still compiles and works through the LEDC wrapper.
- Upload the sketch, then upload the web app: use the **arduino-littlefs-upload** plugin (or the older ESP32 data-upload plugin) and point it at `firmware/esp32/data/`. The ESP32 serves `/index.html` from LittleFS, and it serves `vendor/three.min.js` from the gzipped copy in that folder, so keep the `.gz` file.
- If LittleFS is empty the ESP32 still answers on `/api/status` and returns a "upload esp32/data/" placeholder page, which makes the mistake obvious.

### 3. Connect

1. Join the Wi-Fi network **`AI-Rover-3D`**, password **`rover1234`**.
2. Open **http://192.168.4.1** on the phone or laptop. The app is served from the rover, so it works with the router switched off.
3. Press **Connect**. The pill should go green within a second; the default URL `ws://192.168.4.1:81` is already filled in.
4. Press **Full Scan** for a complete 180° pass, or **Go to Goal** to navigate.

**Working on the app instead of on the rover.** Serve `web/` from any static server (`python3 -m http.server 8000` inside `web/`), open it, and set the WebSocket field to `ws://192.168.4.1:81`. `web/` and `firmware/esp32/data/` are the same build; the only difference is that `data/vendor/` holds the gzipped Three.js.

**Calibration before the first autonomous run.** In the "Calibration & Turret" panel, set the time to travel 100 cm and the time to turn 90° on your own floor, then save. Dead reckoning without encoders is only as good as those two numbers, and they change with battery voltage, carpet, and the speed cap.

---

## What I measured without the hardware

The exhibition poster's headline numbers are targets, not results, so this section contains only things that can be measured from the repository itself. Each one names what it does and does not prove.

Everything below is reproducible with Node 22 and Python 3, no hardware and no dependencies:

```bash
node analysis/scan_timing.mjs        # -> analysis/results/scan_timing.json
node analysis/bench_mlp.mjs 5000     # -> analysis/results/mlp_bench.json
node analysis/bench_planner.mjs      # -> analysis/results/planner_bench.json
python3 analysis/make_architecture_svg.py
```

### 1. The scan cycle, and what it costs the control loop

Derived from the constants and the blocking calls in `firmware/arduino/arduino.ino`. This is a model of the firmware's timing, not a logic-analyser trace: the numbers assume the SG90 reaches each step inside its settle window, which at 15° per step it comfortably does.

| Quantity | Value | Where it comes from |
|---|---|---|
| Sectors per sweep | 13, at 15° each, 0° to 180° | `PAN_SECTORS`, `setServoAngle(idx * 15)` |
| Sector period while sweeping | 140 ms | `SWEEP_MS` |
| Angular rate | 107 °/s | 15° / 140 ms |
| One full 0° to 180° traverse | 1.68 s | 12 steps × 140 ms |
| Revisit time for one sector | 3.36 s | 24 steps × 140 ms (the sweep ping-pongs) |
| Cost of one measurement | 66 ms at 40 cm, 87 ms at 100 cm, 124 ms when both sensors time out | 3 pings × `pulseIn` + 2 × 8 ms + a 20 ms IR window |
| Stop-and-scan, all 13 sectors | 2.85 s to 3.60 s | 300 ms home + 13 × (110 ms settle + measurement) + 260 ms park |
| Floor IR reaction window | 34 ms typical, 52 ms worst | the longest stretch with no `digitalRead` is one `readDistanceCm()` call |
| UART line | 19 bytes max, 19.8 ms on the wire at 9600 8N1, 7.1 packets/s, ~13% of the link | `"D:180,300,300,1,1"` |

**What this means.** The browser gets a new range reading every 140 ms and a fresh look at any given bearing every 3.36 s. The control loop runs at 10 Hz, so it is re-deciding three times more often than it gets new information: most ticks replan on data that has not changed. The 15 cm front guard on the ESP32 is live for 10 of every 24 packets, because it only evaluates while the turret is within ±30° of straight ahead. Anything that needs a guaranteed sub-100 ms reaction has to come from the floor IR sensors, which are polled at up to 52 ms, not from the ultrasonic sweep.

### 2. MLP inference in the browser

`ai/uci_model.json` run through the exact forward pass in `navigator.js`, 5,000 calls with fresh inputs after a 500-call warm-up, Node 22 on the development machine.

| | |
|---|---|
| File size | 34,712 bytes (33.9 KB) |
| Shape | 18 → 48 → 24 → 5, ReLU, ReLU, linear, then softmax for the confidence |
| Parameters | 2,213 (864 + 48 + 1,152 + 24 + 120 + 5) |
| Inputs | 13 sector ranges, rear range, left IR, right IR, nearest overhang, nearest front sector |
| Outputs | `F`, `L`, `R`, `B`, `S` |
| Median | **4.0 µs** |
| 95th percentile | **5.0 µs** |
| Mean | 7.2 µs, or 4.2 µs with the slowest 1% trimmed |
| 99th percentile | 41 µs |
| Throughput | about 126,000 inferences/s in that run |

**What this means.** At the firmware's 7.1 Hz telemetry rate, one inference is about 0.003% of the interval between packets. The network costs nothing, which is the right answer for a model that has to run on a phone in a room with no internet. The mean is roughly double the median because a handful of samples catch a garbage-collection pause in the harness; the 99th percentile is the number to quote for a phone, and a mid-range phone will be slower than this machine by some unknown factor. The accuracy figure in the model's own metadata (90.0% on its validation split) is reported, not re-verified: the training set is not in this repository.

One caveat that belongs here rather than in a footnote: input 17, the nearest overhang, is a constant 1.0 in this build, because the tilt axis is not wired and the ESP32 always sends `"phi":0`. The network was trained on 18 live inputs and is being fed 17.

### 3. Planner behaviour against a Dijkstra optimum

The A* in `web/ai/navigator.js`, called unmodified, on 36 synthetic occupancy grids of 90 × 90 cells (9 m × 9 m at 10 cm per cell): six families of obstacles, six random instances each, start near the bottom centre and goal near the top. Dijkstra runs on the same cells, the same 8-connected moves and the same `_cellPenalty()` cost field, so it is the true optimum for the graph the rover actually plans on.

| Obstacle family | A* reached | Path, A* | Path, Dijkstra | Detour vs optimum | A* cells expanded | Dijkstra cells expanded |
|---|---|---|---|---|---|---|
| Open field, scattered pillars | 6/6 | 735 cm | 735 cm | 0.00% | 379 | 6,072 |
| Wall with a doorway | 6/6 | 815 cm | 815 cm | 0.00% | 1,612 | 5,733 |
| U-shaped dead end | 6/6 | 802 cm | 802 cm | 0.00% | 1,064 | 6,306 |
| Cluttered room | 6/6 | 801 cm | 801 cm | 0.00% | 969 | 5,396 |
| Corridor maze | 0/6 in budget, 6/6 without the budget | n/a (partial route, mean 1,774 cm) | 2,564 cm | n/a | 4,999 (budget hit) | 4,641 |
| Two-cell gap (clearance test) | 0/6 | infeasible | infeasible | n/a | 4,999 (budget hit) | 3,344 |

- **Optimality:** on the 24 maps both planners solved, A*'s path cost equalled Dijkstra's exactly, 24/24. Geometric detour versus the optimum: 0.00%. The heuristic is admissible for this cost field, so this is the expected result, and it is now a checked one rather than an assumed one.
- **Efficiency:** across those 24 maps A* expanded 1,006 cells on average against Dijkstra's 5,877, a factor of 5.8.
- **The budget matters.** `planAStar()` stops after 5,000 expansions and returns the best partial route it found. On the corridor mazes that is what happens: the goal exists (Dijkstra finds it in every instance) but A* runs out of budget first, and the rover would drive a partial path, replanning every five ticks as it advances. With the budget lifted the same code reaches the goal in all six, at 3.5 ms per plan instead of 2.8 ms. That is a deliberate latency cap doing its job, not a bug, but it is worth knowing that a long corridor is where it bites.
- **The clearance rule dominates everything.** `_cellPenalty()` returns infinity for any cell within one cell of an obstacle, except within two cells of the start. In practice the rover refuses to plan through a gap narrower than about 30 cm, so the two-cell (20 cm) doorway is impassable to the planner even though it is wider than the chassis. The doorways in the wall map are five cells wide for that reason, and a four-cell doorway in a one-cell wall leaves only two usable cells.
- **Timing:** mean 1.9 ms per plan, maximum 6.7 ms, in Node. A phone browser will be slower; the 100 ms control tick leaves room.

**What this does not prove.** Nothing about the physical rover. The maps are synthetic, the pose is exact, the cost field is the planner's own, and no wheel turned. It measures the code, and it says the planner is optimal and cheap when it is given a correct map.

---

## Not measured yet

These need the rover on a bench, and none of them are claimed anywhere in this README.

| Quantity | Why it matters | Bench test that produces it |
|---|---|---|
| Braking distance at full speed | The 15 cm guard is only useful if the rover stops inside 15 cm | Mark a tape line, drive at the cap toward a wall, film at 120 fps, measure from the brake trigger to rest. Ten runs, report the mean and the worst |
| Obstacle-avoidance success rate | The poster's headline target | 30 runs of the vector-goal mode through the same obstacle course, count collisions and near-misses, report the rate with the confidence interval |
| Odometry drift | Dead reckoning has no encoders, so the map's accuracy decays with distance | Drive a measured 3 m straight and a measured 90° turn, repeat five times, record the pose error against the floor marks |
| Time-to-goal repeatability | The other half of the poster's target | Same goal, ten runs, report the spread in time and in final position error |
| Real scan cycle, measured | The numbers in section 1 are a model | Toggle a GPIO in `measureAndSend()` and the sector step, capture both on a logic analyser |
| Front-cone blind window | Section 1 predicts 1.68 s; it should be confirmed | Walk a target in from the side while the rover drives forward, log the packet stream and the moment the guard fires |
| MLP inference on the actual phone | The 4 µs figure is Node on a laptop | Run the same 5,000-call harness in the phone's browser console |

---

## Future work (from the poster)

The exhibition poster's future-work block lists three items. They are repeated here as targets, with the poster's own framing:

1. **Optical wheel encoders and an MPU-6050 IMU** for closed-loop odometry, and a second pan-tilt axis for the front sensor. Encoders would remove the biggest weakness in the current design: every position estimate comes from a calibrated time and a battery-voltage-dependent speed.
2. **Continuous multi-room maze navigation trials and dynamic obstacle detection** over uneven indoor surfaces.
3. **Path planning efficiency** (shortest time and distance to target) and **an emergency braking collision rate below 1%**.

Item 3 is a goal, not a measurement. Nothing in this repository demonstrates a collision rate, and no collision rate should be quoted from it until the bench test above has been run. What the code does support is the first half of that sentence: on simulated maps the planner is provably optimal for its cost field, so path length is the part of item 3 that is already answered.

Other things worth doing, in the order I would do them:

- Wire the tilt axis and send a real `phi`, which turns the 2D sweep into the 3D map the project is named after.
- Add the LM35DZ read and put temperature in the telemetry, so the packet matches the blueprint's frozen contract.
- Implement frontier exploration and return-to-home, which is what mode 3 needs.
- Raise the A* expansion budget, or make it adaptive, so long corridors do not fall back to partial paths.

---

## Repository layout

```
.
├── README.md
├── firmware/
│   ├── arduino/arduino.ino          # slave: sensors, turret, UART
│   └── esp32/
│       ├── esp32.ino                # master: Wi-Fi, WebSocket, motors, safety
│       └── data/                    # LittleFS image of the web app (three.min.js.gz)
├── web/                             # the app itself, uncompressed, for development
│   ├── index.html  app.js  map3d.js  style.css
│   ├── ai/navigator.js  ai/uci_model.json
│   └── vendor/three.min.js
├── docs/
│   ├── architecture.svg             # the diagram above, generated by analysis/
│   ├── protocol.md                  # every UART and WebSocket message
│   ├── wiring/*.jpg                 # the project's wiring drawings
│   └── *.pdf                        # the approved architecture and blueprint
├── photos/                          # exhibition photos
└── analysis/                        # the measurement scripts and their JSON output
```

---

## Changelog

This repository was assembled from the project's own working folder. The firmware and the web app are as they ran at the exhibition.

**No firmware or application code was changed.** Not a line. Everything in `firmware/` and `web/` is byte-identical to the delivered sources, which is the only honest way to publish a project whose numbers people might check.

What changed is packaging and documentation:

| Change | Detail |
|---|---|
| File layout | `code/arduino`, `code/esp32`, `code/web` became `firmware/arduino`, `firmware/esp32`, `web`. `code/esp32/data` became `firmware/esp32/data`. No file was edited in the move |
| Photos renamed | `image-967eb715.jpg` to `photos/rover-exhibition-bench.jpg`, and three others, so the repository reads without opening the files |
| Wiring drawings separated | The four technical drawings that were mixed into `photos/` moved to `docs/wiring/`, because they are documentation, not photographs |
| Added | This README, `docs/architecture.svg`, `docs/protocol.md`, `analysis/` (four scripts), `analysis/results/` (their JSON), `.gitignore` |
| Documented, not changed | The UART divider belongs on D11 in this firmware, not D1 as the blueprint shows; the baud rate is 9600, not 115200; the L298N is driven by the ESP32, not the Uno; the tilt axis, stepper, LM35, potentiometer, keypad, LCD and vault are specified but absent from this build |

The wiring drawings are the project's own and are kept unaltered, including the one that shows the divider on D1, because they document what was designed; the pin table above documents what the firmware does, and the two notes under [the UART section](#the-uart-link-and-its-voltage-divider) reconcile them.

---

## Credits

- Ahmed Marzouk: team coordinator, firmware, AI layer, integration.
- Ahmed Mohamed Abdel-Moneim Mohamed: mechanical assembly and build.
- Dr. Emad El-Sheikh, project supervisor. Eng. Amany Ibrahim, teaching assistant.
- The action-selection network is trained on the UCI SCITOS-G5 wall-following sonar dataset (Freire et al., 2009, UCI Machine Learning Repository #194), as recorded in the model's own metadata.
- Three.js, MIT licensed, vendored in `web/vendor/`.

No licence file is included yet: the project has not been published under one, and that is the author's decision to make.
