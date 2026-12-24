// AI navigation engine
class RoverNavigator {
  constructor() {
    this.cal = this._loadCal();
    this.pose = { x: 0, y: 0, heading: 0 };
    this.sectors = new Array(13).fill(250);
    this.overhangs = new Array(13).fill(250);
    this.rRear = 250; this.irL = 0; this.irR = 0; this.vMax = 180;
    this._prevF = null; this._prevR = null; this.flowCorrCm = 0;
    this.N = 90; this.CELL = 10; this.HALF = 45;
    this.grid = new Uint8Array(this.N * this.N);
    this.trail = [{ x: 0, y: 0 }];
    this.goal = null; this.path = []; this._ticks = 0; this._lastScanMs = 0;
    this.nn = null; this.nnActions = ['F', 'L', 'R', 'B', 'S']; this.lastNN = { action: 'S', confidence: 0 };
  }

  _loadCal() {
    const d = { time100cmMs: 3200, time90degMs: 650, turretHeightCm: 12, refPwm: 180 };
    try { return Object.assign(d, JSON.parse(localStorage.getItem('rover_cal') || '{}')); } catch { return d; }
  }
  saveCal(p) { Object.assign(this.cal, p); try { localStorage.setItem('rover_cal', JSON.stringify(this.cal)); } catch {} }
  resetPose() { this.pose = { x: 0, y: 0, heading: 0 }; this.trail = [{ x: 0, y: 0 }]; this.flowCorrCm = 0; }
  clearGrid() { this.grid.fill(0); this.sectors.fill(250); this.overhangs.fill(250); this.path = []; this.trail = [{ x: this.pose.x, y: this.pose.y }]; }
  _localToWorld(xl, yl) {
    const c = Math.cos(this.pose.heading), s = Math.sin(this.pose.heading);
    return { x: this.pose.x + xl * c - yl * s, y: this.pose.y + xl * s + yl * c };
  }

  // Neural model
  async loadModel(url = 'ai/uci_model.json') {
    try {
      const r = await fetch(url, { cache: 'no-cache' });
      const d = r.ok ? await r.json() : null;
      if (!d || !Array.isArray(d.layers)) return false;
      this.nn = d; if (Array.isArray(d.actions)) this.nnActions = d.actions; return true;
    } catch { return false; }
  }

  predictNN() {
    if (!this.nn) return { action: 'S', confidence: 0 };
    const n = v => Math.max(0, Math.min(1, (v || 250) / 200));
    let vec = [...this.sectors.map(n), n(this.rRear), this.irL ? 1 : 0, this.irR ? 1 : 0, n(Math.min(...this.overhangs.slice(4, 9))), n(Math.min(this.sectors[5], this.sectors[6], this.sectors[7]))];
    for (const { W, b, activation } of this.nn.layers) {
      vec = b.map((bj, j) => {
        let s = bj, row = W[j];
        for (let i = 0; i < vec.length; i++) s += row[i] * vec[i];
        return activation === 'relu' ? (s > 0 ? s : 0) : s;
      });
    }
    const mx = Math.max(...vec), ex = vec.map(v => Math.exp(v - mx)), sum = ex.reduce((a, b) => a + b, 0) || 1;
    let bi = 0; for (let i = 1; i < ex.length; i++) if (ex[i] > ex[bi]) bi = i;
    return (this.lastNN = { action: this.nnActions[bi], confidence: ex[bi] / sum });
  }

  // Motion estimation
  integrateMotion(lPwm, rPwm, dt) {
    if (dt <= 0 || dt > 0.5) return 0;
    const cap = Math.max(0, this.vMax || 180), ref = this.cal.refPwm || 180;
    const l = Math.sign(lPwm) * Math.min(Math.abs(lPwm), cap), r = Math.sign(rPwm) * Math.min(Math.abs(rPwm), cap);
    if (!l && !r) return 0;
    const avg = (l + r) * 0.5, diff = (r - l) * 0.5;
    const scale = a => Math.max(0.25, Math.min(1.6, Math.abs(a) / ref));
    const v = avg  ? Math.sign(avg)  * (100000 / this.cal.time100cmMs) * scale(avg) : 0;
    const w = diff ? Math.sign(diff) * ((90000 / this.cal.time90degMs) * Math.PI / 180) * scale(diff) : 0;
    this.pose.heading = RoverNavigator.wrap(this.pose.heading + w * dt);
    const dist = v * dt;
    this.pose.x += -Math.sin(this.pose.heading) * dist; this.pose.y += Math.cos(this.pose.heading) * dist;
    const last = this.trail[this.trail.length - 1];
    if (!last || Math.hypot(this.pose.x - last.x, this.pose.y - last.y) >= 8) {
      this.trail.push({ x: this.pose.x, y: this.pose.y }); if (this.trail.length > 400) this.trail.shift();
    }
    return dist;
  }

  ingestTelemetry(pkt, straightDir = 0) {
    this.vMax = pkt.v_max ?? this.vMax; this.rRear = pkt.r_rear ?? this.rRear;
    this.irL = pkt.ir_l || 0; this.irR = pkt.ir_r || 0;
    const idx = Math.max(0, Math.min(12, Math.round((pkt.theta ?? 90) / 15)));
    if (pkt.phi >= 30) this.overhangs[idx] = pkt.r_front;
    else if (pkt.phi <= 10) this.sectors[idx] = pkt.r_front;

    const frontOk = (pkt.phi || 0) === 0 && pkt.theta >= 75 && pkt.theta <= 105;
    if (straightDir) {
      const flow = (prev, cur, sign, wt) => (prev !== null && cur > 15 && cur < 160 && Math.abs(cur - prev) < 12 && Math.sign((cur - prev) * sign) === Math.sign(straightDir)) ? (cur - prev) * sign * wt : 0;
      const dF = frontOk ? flow(this._prevF, pkt.r_front, -1, 0.25) : 0;
      const delta = dF || flow(this._prevR, pkt.r_rear, 1, 0.22);
      if (frontOk && pkt.r_front > 15 && pkt.r_front < 160) this._prevF = pkt.r_front;
      if (pkt.r_rear > 15 && pkt.r_rear < 160) this._prevR = pkt.r_rear;
      if (Math.abs(delta) > 0.05) {
        this.pose.x += -Math.sin(this.pose.heading) * delta; this.pose.y += Math.cos(this.pose.heading) * delta;
        this.flowCorrCm += Math.abs(delta);
      }
    } else { this._prevF = frontOk ? pkt.r_front : null; this._prevR = pkt.r_rear; }
    this._updateGrid(pkt);
    this.predictNN();
  }

  // Occupancy grid
  _toCell(x, y) { const gx = Math.floor(x / this.CELL) + this.HALF, gy = Math.floor(y / this.CELL) + this.HALF; return { gx, gy, ok: gx >= 0 && gx < this.N && gy >= 0 && gy < this.N }; }
  _toWorld(gx, gy) { return { x: (gx - this.HALF + 0.5) * this.CELL, y: (gy - this.HALF + 0.5) * this.CELL }; }
  _setCell(gx, gy, v) { if (gx >= 0 && gx < this.N && gy >= 0 && gy < this.N) { const i = gy * this.N + gx; if (!(this.grid[i] === 3 && v === 1)) this.grid[i] = v; } }

  _ray(x0, y0, x1, y1, hit) {
    const a = this._toCell(x0, y0), b = this._toCell(x1, y1); if (!a.ok) return;
    let gx = a.gx, gy = a.gy, dx = Math.abs(b.gx - a.gx), dy = Math.abs(b.gy - a.gy), err = dx - dy;
    const sx = a.gx < b.gx ? 1 : -1, sy = a.gy < b.gy ? 1 : -1;
    for (let s = 0; s < 40 && (gx !== b.gx || gy !== b.gy); s++) {
      this._setCell(gx, gy, 1);
      const e2 = 2 * err; if (e2 > -dy) { err -= dy; gx += sx; } if (e2 < dx) { err += dx; gy += sy; }
    }
    if (hit && b.ok) this._setCell(b.gx, b.gy, 2);
  }

  _updateGrid(pkt) {
    const rc = this._toCell(this.pose.x, this.pose.y);
    if (rc.ok) for (let oy = -1; oy <= 1; oy++) for (let ox = -1; ox <= 1; ox++) this._setCell(rc.gx + ox, rc.gy + oy, 1);
    const r = Math.min(pkt.r_front || 160, 165), th = (pkt.theta ?? 90) * Math.PI / 180, ph = (pkt.phi ?? 0) * Math.PI / 180;
    const e = this._localToWorld(r * Math.cos(ph) * Math.cos(th), r * Math.cos(ph) * Math.sin(th) + 8.5);
    if ((pkt.phi || 0) <= 20) this._ray(this.pose.x, this.pose.y, e.x, e.y, pkt.r_front < 240);
    else if (pkt.phi >= 35 && pkt.r_front < 65) { const c = this._toCell(e.x, e.y); if (c.ok) this._setCell(c.gx, c.gy, 2); }
    const re = this._localToWorld(0, -(Math.min(pkt.r_rear || 160, 165) + 12));
    this._ray(this.pose.x, this.pose.y, re.x, re.y, pkt.r_rear < 200);
    for (const [flag, lx] of [[pkt.ir_l, -6], [pkt.ir_r, 6]]) if (flag) {
      const p = this._localToWorld(lx, 15), c = this._toCell(p.x, p.y); if (c.ok) this._setCell(c.gx, c.gy, 3);
    }
  }

  getOverlayCells() {
    const out = [];
    for (let i = 0; i < this.N * this.N; i++) if (this.grid[i] === 1 || this.grid[i] === 3) {
      const w = this._toWorld(i % this.N, (i / this.N) | 0); out.push({ x: w.x, y: w.y, state: this.grid[i] });
    }
    return out;
  }

  // A* planner
  setRelativeGoal(distM, relDeg) {
    const d = distM * 100, rad = relDeg * Math.PI / 180, w = this._localToWorld(d * Math.cos(rad), d * Math.sin(rad));
    return this.setWorldGoal(w.x, w.y);
  }
  setWorldGoal(x, y) { this.goal = { x, y }; this.path = this.planAStar(this.goal); this._ticks = 0; return this.goal; }

  _cellPenalty(gx, gy, sx, sy) {
    const v = this.grid[gy * this.N + gx];
    if (gx === sx && gy === sy) return 0;
    if (v >= 2) return Infinity;
    let dMin = 3;
    for (let oy = -2; oy <= 2; oy++) for (let ox = -2; ox <= 2; ox++) {
      const nx = gx + ox, ny = gy + oy;
      if (nx >= 0 && nx < this.N && ny >= 0 && ny < this.N && this.grid[ny * this.N + nx] >= 2)
        dMin = Math.min(dMin, Math.max(Math.abs(ox), Math.abs(oy)));
    }
    if (dMin <= 1) return Math.max(Math.abs(gx - sx), Math.abs(gy - sy)) <= 2 ? 24 : Infinity;
    return (v === 0 ? 0.35 : 0) + (dMin === 2 ? 5.5 : 0);
  }

  planAStar(goal) {
    if (!goal) return [];
    const N = this.N, st = this._toCell(this.pose.x, this.pose.y), gl = this._toCell(goal.x, goal.y);
    if (!st.ok) return [this.pose, goal];
    const tx = Math.max(1, Math.min(N - 2, gl.gx)), ty = Math.max(1, Math.min(N - 2, gl.gy));
    const sIdx = st.gy * N + st.gx, gIdx = ty * N + tx, heur = (x, y) => Math.hypot(x - tx, y - ty);
    const gCost = new Float32Array(N * N).fill(Infinity), parent = new Int32Array(N * N).fill(-1), closed = new Uint8Array(N * N), heap = [];
    const push = (f, idx) => { heap.push([f, idx]); for (let i = heap.length - 1, p; i > 0 && heap[p = (i - 1) >> 1][0] > heap[i][0]; i = p) [heap[p], heap[i]] = [heap[i], heap[p]]; };
    const pop = () => {
      const top = heap[0], last = heap.pop();
      if (heap.length) {
        heap[0] = last;
        for (let i = 0; ;) {
          let l = i * 2 + 1, r = l + 1, m = i;
          if (l < heap.length && heap[l][0] < heap[m][0]) m = l;
          if (r < heap.length && heap[r][0] < heap[m][0]) m = r;
          if (m === i) break; [heap[i], heap[m]] = [heap[m], heap[i]]; i = m;
        }
      }
      return top;
    };

    gCost[sIdx] = 0; push(heur(st.gx, st.gy), sIdx);
    let bestIdx = sIdx, bestH = heur(st.gx, st.gy), reached = false, iter = 0;
    const dirs = [[1,0,1],[-1,0,1],[0,1,1],[0,-1,1],[1,1,1.414],[-1,1,1.414],[1,-1,1.414],[-1,-1,1.414]];

    while (heap.length && ++iter < 5000) {
      const [, cur] = pop();
      if (closed[cur]) continue; closed[cur] = 1;
      if (cur === gIdx) { reached = true; break; }
      const cx = cur % N, cy = (cur / N) | 0, h = heur(cx, cy);
      if (h < bestH && cur !== sIdx) { bestH = h; bestIdx = cur; }
      for (const [dx, dy, step] of dirs) {
        const nx = cx + dx, ny = cy + dy, ni = ny * N + nx;
        if (nx < 1 || nx >= N - 1 || ny < 1 || ny >= N - 1 || closed[ni]) continue;
        const pen = ni === gIdx ? 0 : this._cellPenalty(nx, ny, st.gx, st.gy);
        if (!isFinite(pen)) continue;
        const ng = gCost[cur] + step + pen;
        if (ng < gCost[ni]) { gCost[ni] = ng; parent[ni] = cur; push(ng + heur(nx, ny), ni); }
      }
    }
    const pts = [];
    for (let p = reached ? gIdx : bestIdx; p !== -1 && p !== sIdx; p = parent[p]) pts.push(this._toWorld(p % N, (p / N) | 0));
    pts.reverse(); if (reached) pts.push({ x: goal.x, y: goal.y });
    return [{ x: this.pose.x, y: this.pose.y }, ...pts];
  }

  // Goal step
  computeGoalStep(baseSpeed = 165) {
    if (!this.goal) return { dir: 'S', spd: 0, l: 0, r: 0, arrived: true, distCm: 0, status: 'IDLE', path: [] };
    const distCm = Math.hypot(this.goal.x - this.pose.x, this.goal.y - this.pose.y);
    if (distCm < 20) return { dir: 'S', spd: 0, l: 0, r: 0, arrived: true, distCm, status: 'ARRIVED', path: [this.pose, this.goal] };
    if (this.irL || this.irR) {
      const turn = this.irL && !this.irR ? 'R' : 'L';
      return { dir: 'B', spd: 145, l: -140, r: -140, arrived: false, distCm, status: `IR AVOID -> ${turn}`, recoveryTurn: turn, path: this.path };
    }
    const blocked = this.path.slice(1, 10).some(pt => { const c = this._toCell(pt.x, pt.y); return c.ok && this.grid[c.gy * this.N + c.gx] >= 2; });
    if (++this._ticks >= 5 || this.path.length < 2 || blocked) { this.path = this.planAStar(this.goal); this._ticks = 0; }

    let frontMin = 250, leftClear = 0, rightClear = 0, repX = 0, repY = 0;
    for (let i = 0; i < 13; i++) {
      const d = Math.min(this.sectors[i], this.overhangs[i] < 65 ? this.overhangs[i] : 250);
      if (i >= 4 && i <= 8) frontMin = Math.min(frontMin, d);
      if (i >= 8) leftClear += d; if (i <= 4) rightClear += d;
      if (d < 48) { const rad = i * 15 * Math.PI / 180, f = ((48 - d) / 48) ** 2 * 1.6; repX -= Math.cos(rad) * f; repY -= Math.sin(rad) * f; }
    }
    if (frontMin < 24) {
      const now = performance.now(), trigger3D = now - this._lastScanMs > 8000;
      if (trigger3D) this._lastScanMs = now;
      if (leftClear < 140 && rightClear < 140 && this.rRear > 30)
        return { dir: 'B', spd: 145, l: -145, r: -145, arrived: false, distCm, status: 'DEAD-END BACKOUT', trigger3D, path: this.path };
      const nnDir = (this.lastNN.confidence > 0.55 && (this.lastNN.action === 'L' || this.lastNN.action === 'R')) ? this.lastNN.action : null;
      const turnL = nnDir ? nnDir === 'L' : leftClear >= rightClear, p = Math.min(baseSpeed, 165);
      return { dir: turnL ? 'L' : 'R', spd: p, l: turnL ? -p : p, r: turnL ? p : -p, arrived: false, distCm, status: `AVOID ${turnL ? 'LEFT' : 'RIGHT'}`, trigger3D, path: this.path };
    }

    const wp = this.path.slice(1).find(p => Math.hypot(p.x - this.pose.x, p.y - this.pose.y) >= 35) || this.goal;
    const err = RoverNavigator.wrap(Math.atan2(-(wp.x - this.pose.x), wp.y - this.pose.y) - this.pose.heading);
    let fx = -Math.sin(err) * 1.5 + repX, fy = Math.cos(err) * 1.5 + repY;
    if (frontMin < 46 && this.lastNN.confidence > 0.65) {
      if (this.lastNN.action === 'L') fx -= 0.45; if (this.lastNN.action === 'R') fx += 0.45;
    }
    const deg = Math.atan2(-fx, fy) * 180 / Math.PI;
    let dir = 'F', l = baseSpeed, r = baseSpeed;
    if (Math.abs(deg) > 40) { const p = Math.min(baseSpeed, 165); dir = deg > 0 ? 'L' : 'R'; l = deg > 0 ? -p : p; r = deg > 0 ? p : -p; }
    else { const g = Math.max(-0.85, Math.min(0.85, deg / 45)); l = Math.round(baseSpeed * (1 - Math.max(0, g))); r = Math.round(baseSpeed * (1 - Math.max(0, -g))); dir = Math.abs(deg) < 12 ? 'F' : (deg > 0 ? 'L' : 'R'); }
    return { dir, spd: baseSpeed, l, r, arrived: false, distCm, status: this.path.length > 2 ? `A* ROUTE (${this.path.length} pts)` : 'DIRECT SEEK', path: this.path };
  }

  static wrap(a) { while (a > Math.PI) a -= Math.PI * 2; while (a < -Math.PI) a += Math.PI * 2; return a; }
}
