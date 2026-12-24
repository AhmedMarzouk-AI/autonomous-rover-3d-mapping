#!/usr/bin/env python3
"""Generate docs/architecture.svg.

Hand-laid but scripted, so the figure can be regenerated if a box or label
changes. Pure standard library; writes one SVG file.

Run:  python3 analysis/make_architecture_svg.py
"""
from pathlib import Path

W, H = 1240, 935
INK = "#0f172a"
MUTED = "#475569"
LINE = "#94a3b8"
FONT = "Segoe UI, Helvetica Neue, Arial, sans-serif"

parts = []
add = parts.append


def esc(s):
    return s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


def text(x, y, s, size=14, fill=INK, weight="400", anchor="start", family=FONT, ls="0"):
    add(
        f'<text x="{x}" y="{y}" font-family="{family}" font-size="{size}" fill="{fill}" '
        f'font-weight="{weight}" text-anchor="{anchor}" letter-spacing="{ls}">{esc(s)}</text>'
    )


def band(x, y, w, h, fill, stroke, title, sub, accent):
    add(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="12" fill="{fill}" stroke="{stroke}" stroke-width="1.5"/>')
    add(f'<rect x="{x}" y="{y}" width="6" height="{h}" rx="3" fill="{accent}"/>')
    text(x + 22, y + 30, title, 16, INK, "700")
    text(x + 22, y + 50, sub, 12.5, MUTED)


def box(x, y, w, h, title, lines, fill="#ffffff", stroke="#cbd5e1", accent=None, mono=False):
    add(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="8" fill="{fill}" stroke="{stroke}" stroke-width="1.4"/>')
    if accent:
        add(f'<rect x="{x}" y="{y}" width="{w}" height="4" rx="2" fill="{accent}"/>')
    text(x + 12, y + 24, title, 13.5, INK, "700")
    for i, ln in enumerate(lines):
        fam = "ui-monospace, SFMono-Regular, Menlo, Consolas, monospace" if mono else FONT
        text(x + 12, y + 43 + i * 16, ln, 11.5, MUTED, "400", family=fam)


def arrow(x1, y1, x2, y2, label=None, color="#0891b2", dash=None, lx=None, ly=None, anchor="start"):
    d = f' stroke-dasharray="{dash}"' if dash else ""
    add(
        f'<line x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" stroke="{color}" stroke-width="2" '
        f'marker-end="url(#arrow-{color.strip("#")})"{d}/>'
    )
    if label:
        text(lx if lx is not None else (x1 + x2) / 2 + 10, ly if ly is not None else (y1 + y2) / 2, label, 11.5, color, "600", anchor)


colors = {"#0891b2", "#059669", "#b45309", "#7c3aed", "#be123c"}

add(f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}" role="img" aria-label="System architecture of the AI-assisted 3D mapping rover">')
add("<defs>")
for c in colors:
    add(
        f'<marker id="arrow-{c.strip("#")}" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" '
        f'orient="auto-start-reverse"><path d="M 0 0 L 10 5 L 0 10 z" fill="{c}"/></marker>'
    )
add("</defs>")
add(f'<rect width="{W}" height="{H}" fill="#ffffff"/>')

text(40, 44, "AI-Assisted 3D Mapping & Autonomous Obstacle-Avoidance 4WD Rover", 22, INK, "700")
text(40, 68, "System architecture as built: three layers, one Wi-Fi link, one UART link. No camera, no internet, no cloud.",
     13.5, MUTED)
text(W - 40, 44, "dual-MCU · offline", 13, "#0891b2", "700", anchor="end")

# ---------------- Layer 3: browser ----------------
band(40, 92, 1160, 210, "#f8fafc", "#e2e8f0", "Layer 3 · AI & user interface",
     "Any phone, tablet or laptop browser on the rover's own Wi-Fi. Runs offline; nothing leaves the device.", "#0891b2")

box(64, 156, 250, 124, "app.js · control shell", [
    "WebSocket client, 10 Hz control loop",
    "Modes: manual RC / vector goal",
    "Pre-flight safety check (IR, < 20 cm)",
    "E-STOP button + spacebar",
], accent="#0891b2")

box(330, 156, 270, 124, "map3d.js · Three.js scene", [
    "WebGL 3D proximity heatmap",
    "InstancedMesh voxels, 6 cm grid",
    "Live pan/tilt beam + rear ray",
    "Path ribbon, trail, goal beacon",
], accent="#0891b2")

box(616, 156, 270, 124, "ai/navigator.js · onboard AI", [
    "Dead reckoning + sonar flow fix",
    "13-sector occupancy grid (90x90)",
    "A* planner, potential fields",
    "18-48-24-5 MLP action selector",
], accent="#0891b2")

box(902, 156, 274, 124, "ai/uci_model.json", [
    "2,213 weights, 33.9 KB JSON",
    "Inputs: 13 sectors + rear + IR",
    "Trained on UCI SCITOS-G5 sonar",
    "Inference measured at ~4 us",
], accent="#0891b2")

# ---------------- Layer 2: ESP32 ----------------
band(40, 322, 1160, 230, "#f8fafc", "#e2e8f0", "Layer 2 · communication & routing (ESP32 master)",
     "Owns Wi-Fi, the web server, the drivetrain PWM and the safety supervisor. Runs the command loop every few ms.",
     "#059669")

box(64, 386, 240, 144, "Wi-Fi AP + servers", [
    'SSID "AI-Rover-3D"',
    "HTTP :80  ->  LittleFS site",
    "WS   :81  ->  JSON telemetry",
    "7.1 packets/s at 140 ms/sector",
], accent="#059669")

box(320, 386, 250, 144, "Telemetry & command parser", [
    'RX  "D:th,front,rear,irL,irR"',
    'RX  "I:irL,irR"   RX  "DONE"',
    'TX  {"cmd":"DIFF","l_spd":...}',
    "UART 9600 8N1, 19-byte max line",
], accent="#059669", mono=True)

box(586, 386, 258, 144, "Safety supervisor", [
    "Floor IR  -> instant stop",
    "Front < 15 cm in +-30 deg cone",
    "Rear  < 15 cm while reversing",
    "2.5 s command watchdog",
    "80 ms active brake, then coast",
], accent="#be123c")

box(860, 386, 316, 144, "L298N drivetrain driver", [
    "ENA/ENB PWM, 0-180 of 255",
    "IN1-IN4 direction, H-bridge",
    "Ramp: 35 PWM per 12 ms",
    "0 -> 180 in ~72 ms",
    "left/right trim + invert flags",
], accent="#059669")

# ---------------- Layer 1: hardware ----------------
band(40, 632, 1160, 274, "#f8fafc", "#e2e8f0", "Layer 1 · hardware & motion (Arduino Uno slave + chassis)",
     "The Uno does nothing but measure and point: it never sees the network and never decides where to go.", "#b45309")

add('<rect x="56" y="700" width="900" height="188" rx="10" fill="#ffffff" stroke="#e2e8f0" stroke-width="1.2" stroke-dasharray="5 4"/>')
text(72, 722, "Arduino Uno (slave)", 12.5, "#b45309", "700")

box(68, 734, 210, 138, "Front ultrasonic", [
    "HC-SR04 on the pan turret",
    "TRIG D4 / ECHO D5",
    "3-ping median, 4-160 cm",
    "12000 us pulseIn timeout",
], accent="#b45309")

box(290, 734, 210, 138, "Rear ultrasonic", [
    "HC-SR04, fixed bumper",
    "TRIG D6 / ECHO D7",
    "reverse guard",
    "sonar flow correction",
], accent="#b45309")

box(512, 734, 210, 138, "Floor IR x2", [
    "digital D2 (left)",
    "digital D3 (right)",
    "hazard = HIGH",
    "z = 0, drop-off",
], accent="#b45309")

box(734, 734, 210, 138, "SG90 pan servo", [
    "signal D9, Timer1 OC1A",
    "50 Hz, 0.625-2.375 ms",
    "0-180 deg, 15 deg steps",
    "13 sectors, ping-pong",
], accent="#b45309")

box(978, 734, 210, 138, "4WD chassis", [
    "4x DC gear motors",
    "OUT1/OUT2 = left pair",
    "OUT3/OUT4 = right pair",
    "2x 18650, 7.4-8.4 V",
], accent="#b45309")

# ---------------- links ----------------
arrow(600, 282, 600, 318, None, "#0891b2")
arrow(612, 318, 612, 282, None, "#0891b2")
text(622, 305, "WebSocket JSON: telemetry up, drive commands down", 12, "#0891b2", "600")

arrow(1018, 532, 1018, 730, "ENA / IN1-IN4 / ENB", "#059669", lx=1030, ly=670)

arrow(420, 556, 420, 630, None, "#7c3aed")
arrow(432, 630, 432, 556, None, "#7c3aed")
text(450, 572, "UART 9600 8N1", 12, "#7c3aed", "700")
text(450, 588, "ESP32 TX2 (GPIO19) -> Arduino D10 direct", 11.5, "#7c3aed", "400")
text(450, 604, "Arduino D11 -> 1k / 2k divider -> ESP32 RX2 (GPIO16)", 11.5, "#7c3aed", "400")

text(40, 926, "Source of truth for every pin: firmware/arduino/arduino.ino and firmware/esp32/esp32.ino. "
              "The earlier blueprint PDFs in docs/ describe an Arduino-driven drivetrain; the shipped firmware moves it to the ESP32.",
     11.5, "#64748b")

add("</svg>")

out = Path(__file__).resolve().parent.parent / "docs" / "architecture.svg"
out.write_text("\n".join(parts) + "\n", encoding="utf-8")
print(f"wrote {out} ({out.stat().st_size} bytes)")
