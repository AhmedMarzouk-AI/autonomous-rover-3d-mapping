#!/usr/bin/env node
/**
 * Scan-cycle timing model for the rover firmware.
 *
 * Nothing here touches hardware. Every number is derived from the constants
 * and the blocking calls in firmware/arduino/arduino.ino, plus the HC-SR04
 * speed-of-sound constant used by that file (0.0343 cm/us).
 *
 * Run:  node analysis/scan_timing.mjs
 */
import { writeFileSync, mkdirSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';

const OUT = join(dirname(fileURLToPath(import.meta.url)), 'results');

// ---- constants, copied from firmware/arduino/arduino.ino --------------------
const PAN_SECTORS = 13;       // #define PAN_SECTORS 13
const SWEEP_STEP_DEG = 15;    // setServoAngle(idx * 15)
const SWEEP_MS = 140;         // #define SWEEP_MS 140
const PULSE_TIMEOUT_US = 12000;  // pulseIn(echoPin, HIGH, 12000UL)
const TRIG_US = 13;           // 3 us low + 10 us high
const PING_GAP_MS = 8;        // delay(8) between pings in readDistanceCm()
const IR_WAIT_MS = 20;        // waitWithIR(20) inside measureAndSend()
const SCAN_HOME_MS = 300;     // waitWithIR(300) after setServoAngle(0)
const SCAN_SETTLE_MS = 110;   // waitWithIR(110) per sector in performFullScan()
const SCAN_PARK_MS = 260;     // waitWithIR(260) after returning to 90 deg
const PINGS_PER_READ = 3;     // a, b, c in readDistanceCm()
const SOUND_CM_PER_US = 0.0343;

// ---- single ping ------------------------------------------------------------
// pulseIn blocks for the echo width, or for the full timeout when nothing comes back.
function pingMs(distanceCm) {
  if (distanceCm === null) return (PULSE_TIMEOUT_US + TRIG_US) / 1000;
  const echoUs = (2 * distanceCm) / SOUND_CM_PER_US; // r = t*0.0343/2  =>  t = 2r/0.0343
  return (Math.min(echoUs, PULSE_TIMEOUT_US) + TRIG_US) / 1000;
}

// readDistanceCm(): three pings with two 8 ms gaps, median of three.
function readDistanceMs(distanceCm) {
  return PINGS_PER_READ * pingMs(distanceCm) + 2 * PING_GAP_MS;
}

// measureAndSend(): front read, one IR poll, 20 ms IR window, rear read.
function measureAndSendMs(frontCm, rearCm) {
  return readDistanceMs(frontCm) + IR_WAIT_MS + readDistanceMs(rearCm);
}

const f = (n) => Number(n.toFixed(2));

// ---- 1. measurement cost ----------------------------------------------------
const worstPing = f(pingMs(null));
const worstRead = f(readDistanceMs(null));
const worstMeasure = f(measureAndSendMs(null, null));

// Distances a demo room actually produces: 40 / 100 / 160 cm, and one sensor
// seeing nothing (timeout).
const typicalCases = [
  { label: 'both sensors at 40 cm', front: 40, rear: 40 },
  { label: 'both sensors at 100 cm', front: 100, rear: 100 },
  { label: 'both sensors at 160 cm (max valid)', front: 160, rear: 160 },
  { label: 'both sensors clear / timeout', front: null, rear: null },
];

// ---- 2. continuous sweep (loop()) ------------------------------------------
// loop() sets lastStepMs = now *before* calling measureAndSend(), so the period
// is max(SWEEP_MS, measurement time) per sector.
function sectorPeriodMs(frontCm, rearCm) {
  return Math.max(SWEEP_MS, measureAndSendMs(frontCm, rearCm));
}

// The sweep ping-pongs 6->12->0->6..., so sector i is measured once per
// (2*(PAN_SECTORS-1)) steps.
const STEPS_PER_CYCLE = 2 * (PAN_SECTORS - 1); // 24
const traverseSteps = PAN_SECTORS - 1;         // 12 steps 0 -> 180

const sweep = typicalCases.map((c) => {
  const period = sectorPeriodMs(c.front, c.rear);
  return {
    case: c.label,
    measure_and_send_ms: f(measureAndSendMs(c.front, c.rear)),
    sector_period_ms: f(period),
    traverse_0_to_180_s: f((period * traverseSteps) / 1000),
    front_sector_revisit_s: f((period * STEPS_PER_CYCLE) / 1000),
  };
});

// ---- 3. stop-and-scan (performFullScan()) ----------------------------------
function fullScanMs(frontCm, rearCm) {
  return (
    SCAN_HOME_MS +
    PAN_SECTORS * (SCAN_SETTLE_MS + measureAndSendMs(frontCm, rearCm)) +
    SCAN_PARK_MS
  );
}

const fullScan = typicalCases.map((c) => ({
  case: c.label,
  total_ms: f(fullScanMs(c.front, c.rear)),
  per_sector_ms: f(SCAN_SETTLE_MS + measureAndSendMs(c.front, c.rear)),
}));

// ---- 4. floor-IR reaction path --------------------------------------------
// checkIRImmediate() runs in loop(), inside every waitWithIR(), and once
// between the front and rear reads. The longest window in which the IR pins
// are NOT looked at is a single readDistanceCm() call.
const irLatency = {
  typical_ms: f(readDistanceMs(100)),
  worst_ms: f(worstRead),
  note:
    'Longest gap between two digitalRead()s of the IR pins. A change during that ' +
    'window is reported at the next check, which is either an "I:" line or the IR ' +
    'fields of the next "D:" line.',
};

// ---- 5. UART budget --------------------------------------------------------
// "D:180,300,300,0,0\r\n" is the widest telemetry line the firmware can emit.
const UART_BAUD = 9600;
const sampleLines = ['D:90,120,300,0,0', 'D:180,300,300,1,1', 'I:1,0', 'DONE'];
const bytes = (s) => Buffer.byteLength(s, 'utf8');
const uart = sampleLines.map((line) => {
  const n = bytes(line) + 2; // CRLF
  return { line: line.replace(/\r?\n/g, ''), bytes: n, wire_ms: f((n * 10 * 1000) / UART_BAUD) };
});
const dLineBytes = uart[0].bytes;
const uartLoad = {
  baud: UART_BAUD,
  max_line_bytes: Math.max(...uart.map((u) => u.bytes)),
  line_wire_ms: f((dLineBytes * 10 * 1000) / UART_BAUD),
  packets_per_s_at_sweep_rate: f(1000 / SWEEP_MS),
  link_utilisation_pct: f(((dLineBytes * 10 * 1000) / UART_BAUD / SWEEP_MS) * 100),
};

// ---- 6. what the control loop actually sees --------------------------------
const findings = {
  angular_rate_deg_per_s: f((SWEEP_STEP_DEG * 1000) / SWEEP_MS),
  angular_resolution_deg: SWEEP_STEP_DEG,
  front_sector_revisit_ms: f(sectorPeriodMs(100, 100) * STEPS_PER_CYCLE),
  worst_measurement_block_ms: worstMeasure,
  worst_ping_ms: worstPing,
  worst_read_ms: worstRead,
  servo_travel_15deg_ms_est: 25,
  note_servo:
    'SG90 datasheet figures give roughly 0.1-0.12 s per 60 deg at 4.8 V, so a 15 deg ' +
    'step needs about 25-30 ms of travel; the 110 ms settle window in performFullScan() ' +
    'and the 140 ms sector period both clear that with margin.',
};

// ---- 7. summary table ------------------------------------------------------
const summary = {
  generated: new Date().toISOString(),
  source: 'firmware/arduino/arduino.ino (constants and blocking calls)',
  measurement_block_ms: {
    worst_single_ping: worstPing,
    worst_readDistanceCm: worstRead,
    worst_measureAndSend: worstMeasure,
  },
  continuous_sweep: sweep,
  stop_and_scan: fullScan,
  floor_ir_latency: irLatency,
  uart: { lines: uart, budget: uartLoad },
  control_loop: findings,
};

mkdirSync(OUT, { recursive: true });
writeFileSync(join(OUT, 'scan_timing.json'), JSON.stringify(summary, null, 2) + '\n');

console.log(JSON.stringify(summary, null, 2));
