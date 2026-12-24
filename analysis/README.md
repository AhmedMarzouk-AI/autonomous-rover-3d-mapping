# Analysis

Four scripts that measure what can be measured about this project without the rover. Each one writes JSON into `results/`, and the top-level README quotes those files.

Nothing here needs a dependency, a build step or a network connection. Node 22 for the JavaScript, Python 3 for the diagram.

| Script | Produces | What it answers |
|---|---|---|
| `scan_timing.mjs` | `results/scan_timing.json` | how long a sweep takes, how stale a reading can be, how fast the floor IR can react, how much of the UART the telemetry uses |
| `bench_mlp.mjs` | `results/mlp_bench.json` | the shape and size of `ai/uci_model.json`, and the wall-clock cost of one forward pass |
| `bench_planner.mjs` | `results/planner_bench.json` | path length and cells expanded by the app's A*, against a Dijkstra optimum on the same maps |
| `make_architecture_svg.py` | `docs/architecture.svg` | the system diagram, regenerated from code so a box or label can be changed without a drawing tool |

```bash
node analysis/scan_timing.mjs
node analysis/bench_mlp.mjs 5000
node analysis/bench_planner.mjs
python3 analysis/make_architecture_svg.py
```

## How each one works

**`scan_timing.mjs`** re-implements the timing of `firmware/arduino/arduino.ino` from its own constants: the 13 sectors, the 140 ms sweep period, the 110 ms settle in a full scan, the 12000 µs `pulseIn` timeout, three pings per reading with two 8 ms gaps, and the 20 ms IR window inside every measurement. Echo travel time comes from the same 0.0343 cm/µs constant the firmware uses. It is a model of the firmware, not a logic-analyser capture, and it is labelled that way in the README.

**`bench_mlp.mjs`** evaluates `web/ai/navigator.js` outside a browser and calls the real `predictNN()` with fresh random sensor vectors between calls, so the engine cannot hoist a constant result. It reports median, percentiles and a 1% trimmed mean. The plain mean is inflated by garbage-collection pauses in the harness, which is why both are printed.

**`bench_planner.mjs`** loads the real class, builds 36 synthetic 90 × 90 occupancy grids, and calls the real `planAStar()`. It then runs Dijkstra over the same cells with the same 8-connected moves and the same `_cellPenalty()` function, which is the exact optimum for the graph the planner searches. To count cells expanded, a second copy of the class is loaded with two counters spliced into the search loop; the script asserts that the paths from both copies are identical before reporting anything, so the counter cannot be hiding a behaviour change. A third copy runs with the 5000-expansion budget lifted, which separates "the map is unsolvable" from "the planner ran out of budget".

## What these numbers are not

They are not measurements of the rover. No wheel turned, no battery drained, no carpet was involved. Braking distance, collision rate, odometry drift and time-to-goal repeatability all need the physical build, and the README lists the bench test that would produce each one.
