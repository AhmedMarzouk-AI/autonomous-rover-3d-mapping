#!/usr/bin/env node
/**
 * Planner benchmark: the browser A* from web/ai/navigator.js against an
 * exhaustive Dijkstra on exactly the same graph, same edge costs, same
 * clearance rule.
 *
 * This is a simulation on synthetic occupancy grids. It says nothing about how
 * the physical rover drives; it isolates the planner.
 *
 * Run:  node analysis/bench_planner.mjs
 */
import { readFileSync, writeFileSync, mkdirSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';

const HERE = dirname(fileURLToPath(import.meta.url));
const ROOT = join(HERE, '..');
const OUT = join(HERE, 'results');

const NAV_SRC = readFileSync(join(ROOT, 'web/ai/navigator.js'), 'utf8');
const RoverNavigator = new Function(NAV_SRC + '\nreturn RoverNavigator;')();

// A second copy of the same class with two counters spliced in, so node
// expansions and the 5000-iteration budget can be counted from outside. The
// search logic is untouched: the paths it returns are compared against the
// unmodified class below and must match exactly.
const INSTRUMENTED = NAV_SRC
  .replace('while (heap.length && ++iter < 5000) {', 'while (heap.length && (STATS.iter = ++iter) < 5000) {')
  .replace('const [, cur] = pop();', 'const [, cur] = pop(); STATS.expanded++;');
if (INSTRUMENTED === NAV_SRC) throw new Error('instrumentation splice failed');
globalThis.STATS = { expanded: 0, iter: 0 };
const RoverNavigatorCounted = new Function(INSTRUMENTED + '\nreturn RoverNavigator;')();

// Control run: the same planner with the 5000-expansion budget lifted, to show
// whether a failure is the budget or the map.
const RoverNavigatorUnbounded = new Function(
  NAV_SRC.replace('++iter < 5000', '++iter < 500000') + '\nreturn RoverNavigator;'
)();

const N = 90;         // nav.N  - grid is 90 x 90 cells
const CELL = 10;      // nav.CELL - 10 cm per cell => 9 m x 9 m of floor
const HALF = 45;
const DIRS = [[1, 0, 1], [-1, 0, 1], [0, 1, 1], [0, -1, 1], [1, 1, Math.SQRT2], [-1, 1, Math.SQRT2], [1, -1, Math.SQRT2], [-1, -1, Math.SQRT2]];

// ---------- deterministic RNG ----------
function mulberry32(a) {
  return function () {
    a |= 0; a = (a + 0x6D2B79F5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

// ---------- synthetic maps ----------
// Cells: 0 = unknown, 1 = known free, 2 = obstacle (same encoding the app uses).
function blank() { const g = new Uint8Array(N * N).fill(1); return g; }
const idx = (x, y) => y * N + x;
function rect(g, x0, y0, w, h) {
  for (let y = y0; y < y0 + h; y++) for (let x = x0; x < x0 + w; x++)
    if (x > 0 && x < N - 1 && y > 0 && y < N - 1) g[idx(x, y)] = 2;
}
function clearAround(g, cx, cy, r = 3) {
  for (let y = cy - r; y <= cy + r; y++) for (let x = cx - r; x <= cx + r; x++)
    if (x > 0 && x < N - 1 && y > 0 && y < N - 1) g[idx(x, y)] = 1;
}

const START = { gx: 45, gy: 8 };
const GOAL = { gx: 45, gy: 80 };

const families = {
  'open field, scattered pillars': (r) => {
    const g = blank();
    for (let i = 0; i < 14; i++) {
      const s = 1 + Math.floor(r() * 3);
      rect(g, 8 + Math.floor(r() * 70), 12 + Math.floor(r() * 60), s, s);
    }
    return g;
  },
  'wall with a doorway': (r) => {
    const g = blank();
    const door = 10 + Math.floor(r() * 60);
    rect(g, 1, 40, 88, 1); // wall
    for (let y = 39; y <= 41; y++) for (let x = door; x < door + 5; x++) g[idx(x, y)] = 1; // doorway
    return g;
  },
  'U-shaped dead end': (r) => {
    const g = blank();
    const cx = 30 + Math.floor(r() * 25);
    rect(g, cx - 12, 30, 1, 26);   // left wall
    rect(g, cx + 12, 30, 1, 26);   // right wall
    rect(g, cx - 12, 30, 25, 1);   // bottom of the U (facing the start)
    return g;
  },
  'corridor maze': (r) => {
    const g = blank();
    for (let y = 14; y < 76; y += 8) {
      const gap = 6 + Math.floor(r() * 70);
      rect(g, 1, y, 88, 1);
      for (let x = gap; x < gap + 4; x++) g[idx(x, y)] = 1;
    }
    return g;
  },
  'cluttered room': (r) => {
    const g = blank();
    for (let i = 0; i < 26; i++) {
      rect(g, 5 + Math.floor(r() * 74), 10 + Math.floor(r() * 66), 3 + Math.floor(r() * 6), 2 + Math.floor(r() * 5));
    }
    return g;
  },
  'two-cell gap (clearance test)': () => {
    const g = blank();
    rect(g, 1, 40, 40, 6);
    rect(g, 43, 40, 46, 6); // leaves a 2-cell gap at x = 41,42
    return g;
  },
};

// ---------- cost model, taken from navigator._cellPenalty ----------
function makeCost(nav, sx, sy) {
  return (gx, gy, isGoal) => (isGoal ? 0 : nav._cellPenalty(gx, gy, sx, sy));
}

// ---------- exhaustive Dijkstra on the identical graph ----------
function dijkstra(nav, start, goal) {
  const cost = makeCost(nav, start.gx, start.gy);
  const sIdx = idx(start.gx, start.gy), gIdx = idx(goal.gx, goal.gy);
  const g = new Float64Array(N * N).fill(Infinity);
  const parent = new Int32Array(N * N).fill(-1);
  const closed = new Uint8Array(N * N);
  const heap = [];
  const push = (f, i) => {
    heap.push([f, i]);
    for (let k = heap.length - 1, p; k > 0 && heap[p = (k - 1) >> 1][0] > heap[k][0]; k = p)
      [heap[p], heap[k]] = [heap[k], heap[p]];
  };
  const pop = () => {
    const top = heap[0], last = heap.pop();
    if (heap.length) {
      heap[0] = last;
      for (let i = 0; ;) {
        let l = i * 2 + 1, rr = l + 1, m = i;
        if (l < heap.length && heap[l][0] < heap[m][0]) m = l;
        if (rr < heap.length && heap[rr][0] < heap[m][0]) m = rr;
        if (m === i) break;
        [heap[i], heap[m]] = [heap[m], heap[i]]; i = m;
      }
    }
    return top;
  };

  g[sIdx] = 0; push(0, sIdx);
  let expanded = 0, reached = false;
  while (heap.length) {
    const [, cur] = pop();
    if (closed[cur]) continue;
    closed[cur] = 1; expanded++;
    if (cur === gIdx) { reached = true; break; }
    const cx = cur % N, cy = (cur / N) | 0;
    for (const [dx, dy, step] of DIRS) {
      const nx = cx + dx, ny = cy + dy;
      if (nx < 1 || nx >= N - 1 || ny < 1 || ny >= N - 1) continue;
      const ni = idx(nx, ny);
      if (closed[ni]) continue;
      const pen = cost(nx, ny, ni === gIdx);
      if (!isFinite(pen)) continue;
      const ng = g[cur] + step + pen;
      if (ng < g[ni]) { g[ni] = ng; parent[ni] = cur; push(ng, ni); }
    }
  }
  const cells = [];
  for (let p = reached ? gIdx : -1; p !== -1 && p !== sIdx; p = parent[p]) cells.push(p);
  cells.reverse();
  return { reached, cost: reached ? g[gIdx] : Infinity, expanded, cells };
}

// ---------- helpers on the A* result ----------
const cellCenter = (gx, gy) => ({ x: (gx - HALF + 0.5) * CELL, y: (gy - HALF + 0.5) * CELL });

function pathLength(pts) {
  let L = 0;
  for (let i = 1; i < pts.length; i++) L += Math.hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
  return L;
}
function pathCost(nav, pts, sx, sy) {
  const cost = makeCost(nav, sx, sy);
  let c = 0;
  for (let i = 1; i < pts.length; i++) {
    const step = Math.hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y) / CELL;
    const gx = Math.floor(pts[i].x / CELL) + HALF, gy = Math.floor(pts[i].y / CELL) + HALF;
    c += step + cost(gx, gy, false);
  }
  return c;
}

// ---------- run ----------
const INSTANCES_PER_FAMILY = 6;
const nav = new RoverNavigator();
const rows = [];
const perFamily = {};

let seed = 20260101;
for (const [name, build] of Object.entries(families)) {
  for (let k = 0; k < INSTANCES_PER_FAMILY; k++) {
    const rnd = mulberry32(seed++);
    const grid = build(rnd);
    clearAround(grid, START.gx, START.gy);
    clearAround(grid, GOAL.gx, GOAL.gy);

    nav.grid.set(grid);
    nav.pose = { x: cellCenter(START.gx, START.gy).x, y: cellCenter(START.gx, START.gy).y, heading: 0 };
    const goal = cellCenter(GOAL.gx, GOAL.gy);
    nav.goal = goal;

    const t0 = process.hrtime.bigint();
    const a = nav.planAStar(goal);
    const t1 = process.hrtime.bigint();

    // same search, counters on
    const navc = new RoverNavigatorCounted();
    navc.grid.set(grid);
    navc.pose = { x: nav.pose.x, y: nav.pose.y, heading: 0 };
    navc.goal = goal;
    globalThis.STATS.expanded = 0; globalThis.STATS.iter = 0;
    const a2 = navc.planAStar(goal);
    const identical = JSON.stringify(a) === JSON.stringify(a2);
    if (!identical) throw new Error('instrumented planner diverged from the original');
    const astarExpanded = globalThis.STATS.expanded;
    const astarIterCapHit = globalThis.STATS.iter >= 5000;

    const navu = new RoverNavigatorUnbounded();
    navu.grid.set(grid);
    navu.pose = { x: nav.pose.x, y: nav.pose.y, heading: 0 };
    navu.goal = goal;
    const u0 = process.hrtime.bigint();
    const au = navu.planAStar(goal);
    const u1 = process.hrtime.bigint();
    const unboundedReached = Math.hypot(au[au.length - 1].x - goal.x, au[au.length - 1].y - goal.y) < 1;

    const dj = dijkstra(nav, START, GOAL);
    const aReached = Math.hypot(a[a.length - 1].x - goal.x, a[a.length - 1].y - goal.y) < 1;
    const aLen = pathLength(a);
    const aCost = pathCost(nav, a, START.gx, START.gy);
    const djPts = [cellCenter(START.gx, START.gy), ...dj.cells.map((i) => cellCenter(i % N, (i / N) | 0))];
    const djLen = pathLength(djPts);

    rows.push({
      family: name,
      instance: k,
      astar_reached: aReached,
      astar_points: a.length,
      astar_path_cm: Number(aLen.toFixed(1)),
      astar_cost: Number(aCost.toFixed(3)),
      dijkstra_reached: dj.reached,
      dijkstra_path_cm: Number(djLen.toFixed(1)),
      dijkstra_cost: Number(dj.cost.toFixed(3)),
      cost_equal: aReached && dj.reached ? Math.abs(aCost - dj.cost) < 1e-6 : false,
      astar_nodes_expanded: astarExpanded,
      astar_iteration_budget_exhausted: astarIterCapHit,
      dijkstra_nodes_expanded: dj.expanded,
      astar_ms: Number((Number(t1 - t0) / 1e6).toFixed(3)),
      astar_unbounded_reached: unboundedReached,
      astar_unbounded_ms: Number((Number(u1 - u0) / 1e6).toFixed(3)),
    });
  }
}

for (const name of Object.keys(families)) {
  const rs = rows.filter((r) => r.family === name);
  const solved = rs.filter((r) => r.astar_reached && r.dijkstra_reached);
  const mean = (arr) => (arr.length ? arr.reduce((a, b) => a + b, 0) / arr.length : null);
  perFamily[name] = {
    instances: rs.length,
    astar_reached: rs.filter((r) => r.astar_reached).length,
    dijkstra_reached: rs.filter((r) => r.dijkstra_reached).length,
    mean_astar_path_cm: solved.length ? Number(mean(solved.map((r) => r.astar_path_cm)).toFixed(1)) : null,
    mean_dijkstra_path_cm: solved.length ? Number(mean(solved.map((r) => r.dijkstra_path_cm)).toFixed(1)) : null,
    mean_detour_vs_optimum_pct: solved.length
      ? Number(mean(solved.map((r) => ((r.astar_path_cm - r.dijkstra_path_cm) / r.dijkstra_path_cm) * 100)).toFixed(2))
      : null,
    mean_astar_ms: Number(mean(rs.map((r) => r.astar_ms)).toFixed(3)),
    mean_astar_nodes_expanded: Math.round(mean(rs.map((r) => r.astar_nodes_expanded))),
    mean_dijkstra_nodes_expanded: Math.round(mean(rs.map((r) => r.dijkstra_nodes_expanded))),
    iteration_budget_exhausted: rs.filter((r) => r.astar_iteration_budget_exhausted).length + '/' + rs.length,
    reached_with_unbounded_budget: rs.filter((r) => r.astar_unbounded_reached).length + '/' + rs.length,
    mean_astar_unbounded_ms: Number(mean(rs.map((r) => r.astar_unbounded_ms)).toFixed(3)),
    cost_matches_optimum: solved.filter((r) => r.cost_equal).length + '/' + solved.length,
  };
}

const solvedAll = rows.filter((r) => r.astar_reached && r.dijkstra_reached);
const mean = (arr) => arr.reduce((a, b) => a + b, 0) / arr.length;

const summary = {
  generated: new Date().toISOString(),
  what_this_is:
    'Simulation on synthetic 90x90 occupancy grids (9 m x 9 m at 10 cm per cell). ' +
    'A* is the planner from web/ai/navigator.js, called unmodified. Dijkstra runs on the ' +
    'same cells, the same 8-connected moves and the same _cellPenalty() cost field, so it ' +
    'is the true optimum for the graph the rover actually plans on.',
  caveat:
    'No physical rover was driven. These numbers measure the planner code, not the vehicle.',
  grid: { cells: N * N, cell_cm: CELL, extent_m: (N * CELL) / 100 },
  start: START,
  goal: GOAL,
  instances_total: rows.length,
  astar_reached_total: rows.filter((r) => r.astar_reached).length,
  dijkstra_reached_total: rows.filter((r) => r.dijkstra_reached).length,
  optimal_cost_matches: solvedAll.filter((r) => r.cost_equal).length + '/' + solvedAll.length,
  mean_detour_vs_optimum_pct: Number(
    mean(solvedAll.map((r) => ((r.astar_path_cm - r.dijkstra_path_cm) / r.dijkstra_path_cm) * 100)).toFixed(2)
  ),
  mean_astar_ms: Number(mean(rows.map((r) => r.astar_ms)).toFixed(3)),
  mean_astar_nodes_expanded: Math.round(mean(rows.map((r) => r.astar_nodes_expanded))),
  mean_dijkstra_nodes_expanded: Math.round(mean(rows.map((r) => r.dijkstra_nodes_expanded))),
  solved_instances: solvedAll.length,
  mean_astar_nodes_expanded_on_solved: Math.round(mean(solvedAll.map((r) => r.astar_nodes_expanded))),
  mean_dijkstra_nodes_expanded_on_solved: Math.round(mean(solvedAll.map((r) => r.dijkstra_nodes_expanded))),
  iteration_budget_exhausted_total: rows.filter((r) => r.astar_iteration_budget_exhausted).length + '/' + rows.length,
  reached_with_unbounded_budget_total: rows.filter((r) => r.astar_unbounded_reached).length + '/' + rows.length,
  mean_astar_unbounded_ms: Number(mean(rows.map((r) => r.astar_unbounded_ms)).toFixed(3)),
  max_astar_unbounded_ms: Number(Math.max(...rows.map((r) => r.astar_unbounded_ms)).toFixed(3)),
  max_astar_ms: Number(Math.max(...rows.map((r) => r.astar_ms)).toFixed(3)),
  by_family: perFamily,
  instances: rows,
};

mkdirSync(OUT, { recursive: true });
writeFileSync(join(OUT, 'planner_bench.json'), JSON.stringify(summary, null, 2) + '\n');
console.log(JSON.stringify({ ...summary, instances: undefined }, null, 2));
