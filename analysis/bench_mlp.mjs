#!/usr/bin/env node
/**
 * In-browser MLP cost, measured rather than estimated.
 *
 * Loads web/ai/uci_model.json and runs the exact forward pass from
 * web/ai/navigator.js (predictNN) in Node, then reports wall-clock cost.
 *
 * Run:  node analysis/bench_mlp.mjs [iterations]
 */
import { readFileSync, writeFileSync, mkdirSync, statSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';

const HERE = dirname(fileURLToPath(import.meta.url));
const ROOT = join(HERE, '..');
const MODEL = join(ROOT, 'web/ai/uci_model.json');
const NAV = join(ROOT, 'web/ai/navigator.js');
const OUT = join(HERE, 'results');

const ITER = Number(process.argv[2] || 5000);
const WARMUP = 500;

// navigator.js is a plain browser script (no module syntax): evaluate it and
// hand back the class. localStorage is absent in Node, which the constructor
// already tolerates inside its own try/catch.
const RoverNavigator = new Function(readFileSync(NAV, 'utf8') + '\nreturn RoverNavigator;')();
const nav = new RoverNavigator();

const model = JSON.parse(readFileSync(MODEL, 'utf8'));
const bytes = statSync(MODEL).size;
const layers = model.layers.map((l, i) => ({
  index: i,
  shape: `${l.W[0].length} -> ${l.W.length}`,
  weights: l.W.length * l.W[0].length,
  biases: l.b.length,
  activation: l.activation,
}));
const params = layers.reduce((a, l) => a + l.weights + l.biases, 0);

// Keep the input changing so the engine cannot hoist a constant result.
let seed = 0x2f6e2b1;
const rnd = () => ((seed = (seed * 1664525 + 1013904223) >>> 0) / 4294967296);
const refreshInputs = () => {
  for (let i = 0; i < 13; i++) nav.sectors[i] = 8 + Math.floor(rnd() * 240);
  nav.rRear = 8 + Math.floor(rnd() * 240);
  nav.irL = rnd() < 0.1 ? 1 : 0;
  nav.irR = rnd() < 0.1 ? 1 : 0;
  for (let i = 0; i < 13; i++) nav.overhangs[i] = 20 + Math.floor(rnd() * 200);
};

const ok = nav.loadModel.length > 0; // loadModel() is async and needs fetch; inject directly
nav.nn = model;
nav.nnActions = model.actions;
if (!nav.nn) throw new Error('model did not load');

const now = () => Number(process.hrtime.bigint()) / 1e6; // ms

for (let i = 0; i < WARMUP; i++) { refreshInputs(); nav.predictNN(); }

const samples = new Float64Array(ITER);
const conf = new Float64Array(ITER);
let t0 = now();
for (let i = 0; i < ITER; i++) {
  refreshInputs();            // represents a fresh telemetry packet
  const a = now();
  const out = nav.predictNN();
  const b = now();
  samples[i] = (b - a) * 1000; // us
  conf[i] = out.confidence;
}
const total = now() - t0;

const sorted = Array.from(samples).sort((x, y) => x - y);
const pct = (p) => sorted[Math.min(sorted.length - 1, Math.floor((p / 100) * sorted.length))];
const mean = sorted.reduce((a, b) => a + b, 0) / sorted.length;
// Trim the slowest 1%: those samples are V8 garbage collection in this harness,
// not arithmetic, and they dominate a plain mean.
const trimmed = sorted.slice(0, Math.max(1, Math.floor(sorted.length * 0.99)));
const meanTrimmed = trimmed.reduce((a, b) => a + b, 0) / trimmed.length;

const result = {
  generated: new Date().toISOString(),
  runtime: `node ${process.version}`,
  model_file: 'web/ai/uci_model.json',
  model_bytes: bytes,
  model_kb: Number((bytes / 1024).toFixed(1)),
  architecture: model.meta?.architecture || 'MLP 18->48->24->5',
  actions: model.actions,
  layers,
  parameters_total: params,
  parameter_bytes_float32: params * 4,
  reported_val_accuracy: model.meta?.val_accuracy ?? null,
  reported_accuracy_note:
    'Value copied from the model file\'s own meta block. It was produced during the ' +
    'training run that created the file and is NOT re-verified here (the training set ' +
    'is not in this repository).',
  iterations: ITER,
  warmup_iterations: WARMUP,
  inference_us: {
    mean: Number(mean.toFixed(3)),
    mean_trimmed_1pct: Number(meanTrimmed.toFixed(3)),
    median: Number(pct(50).toFixed(3)),
    p95: Number(pct(95).toFixed(3)),
    p99: Number(pct(99).toFixed(3)),
    min: Number(sorted[0].toFixed(3)),
    max: Number(sorted[sorted.length - 1].toFixed(3)),
  },
  total_wall_ms: Number(total.toFixed(1)),
  inferences_per_second: Math.round((ITER / total) * 1000),
  mean_us_excluding_gc_outliers: Number(meanTrimmed.toFixed(3)),
  mean_confidence: Number((conf.reduce((a, b) => a + b, 0) / conf.length).toFixed(4)),
  telemetry_rate_hz_from_firmware: Number((1000 / 140).toFixed(2)),
};

mkdirSync(OUT, { recursive: true });
writeFileSync(join(OUT, 'mlp_bench.json'), JSON.stringify(result, null, 2) + '\n');
console.log(JSON.stringify(result, null, 2));
