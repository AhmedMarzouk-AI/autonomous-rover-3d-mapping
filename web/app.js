// Rover control app
(() => {
  'use strict';
  const $ = id => document.getElementById(id), nowMs = () => Math.round(performance.now());
  const nav = new RoverNavigator();
  const st = {
    ws: null, on: false, tab: 'tManual', mode: 'MANUAL', safe: true, speed: 180,
    lPwm: 0, rPwm: 0, act: 'S', lastCmd: 0, lastPose: performance.now(), lastPkt: null, wait3D: false, recUntil: 0, recTurn: 'L', goalFromTap: false
  };
  const setStatus = m => { $('statusBar').textContent = m; };
  const send = o => (st.ws && st.ws.readyState === 1) ? (st.ws.send(JSON.stringify(o)), true) : false;

  const map3d = new RoverMap3D($('canvas3d'), {
    turretHeightCm: nav.cal.turretHeightCm,
    onFloorClick: (x, y) => {
      if (st.tab !== 'tGoal') return;
      nav.setWorldGoal(x, y); st.goalFromTap = true; map3d.setGoal(x, y, true); map3d.setPath(nav.path);
      const dx = x - nav.pose.x, dy = y - nav.pose.y;
      $('gDist').value = (Math.hypot(dx, dy) / 100).toFixed(2);
      $('gAng').value = Math.round(((90 + RoverNavigator.wrap(Math.atan2(-dx, dy) - nav.pose.heading) * 180 / Math.PI) % 360 + 360) % 360);
      setStatus(`Goal set at (${Math.round(x)}, ${Math.round(y)}) cm`);
    }
  });

  nav.loadModel('ai/uci_model.json').then(ok => { $('sNN').textContent = ok ? 'UCI READY' : 'OFF'; });
  try { const u = localStorage.getItem('rover_ws'); if (u) $('wsUrl').value = u; } catch {}
  if (location.hostname && !/^(localhost|127\.0\.0\.1)$/.test(location.hostname) && location.protocol.startsWith('http')) $('wsUrl').value = `ws://${location.hostname}:81`;

  // WebSocket and motion
  $('btnConn').onclick = () => {
    if (st.ws) { st.ws.close(); return; }
    const url = $('wsUrl').value.trim() || 'ws://192.168.4.1:81';
    try { localStorage.setItem('rover_ws', url); } catch {}
    setStatus(`Connecting to ${url}...`);
    const ws = (st.ws = new WebSocket(url));
    ws.onopen = () => { st.on = true; $('pConn').textContent = 'ONLINE'; $('pConn').className = 'pill on'; $('btnConn').textContent = 'Disconnect'; send({ cmd: 'SAFETY', enabled: st.safe }); setStatus(`Connected to ESP32 (${url})`); };
    ws.onmessage = e => { try { onPacket(JSON.parse(e.data)); } catch {} };
    ws.onerror = () => setStatus('Connection error — join Wi-Fi "AI-Rover-3D" (pass: rover1234)');
    ws.onclose = () => { st.on = false; st.ws = null; $('pConn').textContent = 'OFFLINE'; $('pConn').className = 'pill off'; $('btnConn').textContent = 'Connect'; $('pPing').textContent = '-- ms'; haltAll(false); };
  };
  setInterval(() => { if (st.on) send({ cmd: 'PING', ts: nowMs() }); }, 2000);

  function drive(dir, spd, l = null, r = null) {
    const cap = nav.vMax || 255, es = Math.min(spd, cap);
    if (st.safe && st.lastPkt) {
      const t = st.lastPkt, fwd = l !== null ? (l + r > 20) : dir === 'F', bwd = l !== null ? (l + r < -20) : dir === 'B';
      const cMin = Math.min(nav.sectors[5], nav.sectors[6], nav.sectors[7]);
      if (fwd && (t.ir_l || t.ir_r)) return stopNow('Safety Brake: Floor IR drop-off!');
      if (fwd && cMin < 20)          return stopNow(`Safety Brake: Front obstacle (${cMin.toFixed(0)}cm)`);
      if (bwd && t.r_rear < 20)      return stopNow(`Safety Brake: Rear obstacle (${t.r_rear.toFixed(0)}cm)`);
    }
    st.act = dir;
    if (l !== null && r !== null) {
      st.lPwm = Math.max(-cap, Math.min(cap, Math.round(l))); st.rPwm = Math.max(-cap, Math.min(cap, Math.round(r)));
      send({ cmd: 'DIFF', l_spd: st.lPwm, r_spd: st.rPwm, dur: 0 });
    } else {
      st.lPwm = dir === 'F' || dir === 'R' ? es : (dir === 'B' || dir === 'L' ? -es : 0);
      st.rPwm = dir === 'F' || dir === 'L' ? es : (dir === 'B' || dir === 'R' ? -es : 0);
      send({ cmd: 'MOVE', dir, spd: es, dur: 0 });
    }
    st.lastCmd = performance.now();
  }
  const stopNow = (m = '') => { st.act = 'S'; st.lPwm = st.rPwm = 0; send({ cmd: 'STOP' }); if (m) setStatus(m); };
  const haltAll = (log = true) => { st.mode = 'MANUAL'; st.wait3D = false; $('gState').textContent = $('sPlan').textContent = 'IDLE'; stopNow(log ? 'EMERGENCY STOP' : ''); };

  // Telemetry loop
  function onPacket(p) {
    if (p.type === 'pong') { $('pPing').textContent = `${Math.max(1, nowMs() - Number(p.ts || 0))} ms`; return; }
    if (p.type === 'scan_complete') { st.wait3D = false; setStatus('Full 180° scan complete — replanning route.'); return; }
    if (p.type !== 'scan') return;
    st.lastPkt = p;
    const now = performance.now(), dt = (now - st.lastPose) / 1000; st.lastPose = now;
    const moved = nav.integrateMotion(st.lPwm, st.rPwm, dt);
    nav.ingestTelemetry(p, (st.lPwm > 20 && st.rPwm > 20) ? 1 : (st.lPwm < -20 && st.rPwm < -20 ? -1 : 0));
    map3d.setRoverPose(nav.pose.x, nav.pose.y, nav.pose.heading, moved ? Math.sign(moved) : 0);
    map3d.updateVisuals(p); map3d.ingestPacket(p, nav.pose); map3d.setTrail(nav.trail);
    if (p.estop) { st.lPwm = st.rPwm = 0; setStatus(`Onboard E-Stop (code ${p.estop})`); }
    $('tFront').textContent = p.r_front >= 290 ? 'CLEAR' : `${p.r_front.toFixed(0)} cm`;
    $('tRear').textContent  = p.r_rear  >= 290 ? 'CLEAR' : `${p.r_rear.toFixed(0)} cm`;
    $('tAng').textContent = `${p.theta}°`; $('tCap').textContent = $('capVal').textContent = `${p.v_max}`;
    const irBad = p.ir_l || p.ir_r; $('tIr').textContent = irBad ? 'DROP!' : 'SAFE'; $('tIr').className = irBad ? 'bad' : 'ok';
    $('tVox').textContent = `${map3d.voxCount}`;
    if (nav.nn) $('sNN').textContent = `${nav.lastNN.action} (${Math.round(nav.lastNN.confidence * 100)}%)`;
  }

  setInterval(() => {
    if (!st.on) return;
    if (Math.random() < 0.25) map3d.updateOverlay(nav.getOverlayCells());
    if (st.wait3D) return;
    const now = performance.now();
    if (now < st.recUntil) { drive(now < st.recUntil - 500 ? 'B' : st.recTurn, 145); return; }
    if (st.mode === 'GOAL' && nav.goal) {
      const s = nav.computeGoalStep(Math.min(st.speed, 175));
      map3d.setPath(s.path); $('sDist').textContent = `${s.distCm.toFixed(0)} cm`; $('sPlan').textContent = s.status; $('sFlow').textContent = `${nav.flowCorrCm.toFixed(1)} cm`;
      if (s.arrived)      { st.mode = 'MANUAL'; $('gState').textContent = 'ARRIVED'; return stopNow('Goal reached!'); }
      if (s.recoveryTurn) { st.recUntil = now + 1000; st.recTurn = s.recoveryTurn; return; }
      if (s.trigger3D)    { st.wait3D = true; stopNow('Obstacle ahead — scanning 180° to find detour...'); send({ cmd: 'SCAN_3D' }); setTimeout(() => { st.wait3D = false; }, 5500); return; }
      return drive(s.dir, s.spd, s.l, s.r);
    }
    if (st.mode === 'MANUAL' && (st.lPwm || st.rPwm) && now - st.lastCmd > 600) drive(st.act, st.speed, st.lPwm, st.rPwm);
  }, 100);

  // Controls
  const joy = $('joy'), knob = $('knob'); let jId = null;
  const moveJoy = (cx, cy) => {
    const r = joy.getBoundingClientRect(), m = r.width * 0.36;
    let dx = cx - (r.left + r.width / 2), dy = cy - (r.top + r.height / 2), d = Math.hypot(dx, dy);
    if (d > m) { dx = dx / d * m; dy = dy / d * m; }
    knob.style.left = `${50 + dx / r.width * 100}%`; knob.style.top = `${50 + dy / r.height * 100}%`;
    const nx = dx / m, ny = -dy / m; if (Math.hypot(nx, ny) < 0.16) return stopNow();
    st.mode = 'MANUAL'; $('gState').textContent = 'IDLE';
    const s = st.speed, l = Math.max(-s, Math.min(s, (ny + nx * 0.85) * s)), ri = Math.max(-s, Math.min(s, (ny - nx * 0.85) * s));
    drive(Math.abs(nx) > Math.abs(ny) * 1.1 ? (nx > 0 ? 'R' : 'L') : (ny >= 0 ? 'F' : 'B'), s, l, ri);
  };
  const dropJoy = () => { jId = null; knob.style.left = knob.style.top = '50%'; stopNow(); };
  joy.onpointerdown = e => { joy.setPointerCapture(e.pointerId); jId = e.pointerId; moveJoy(e.clientX, e.clientY); };
  joy.onpointermove = e => { if (e.pointerId === jId) moveJoy(e.clientX, e.clientY); };
  joy.onpointerup = joy.onpointercancel = e => { if (e.pointerId === jId) dropJoy(); };

  document.querySelectorAll('.dp').forEach(b => {
    const d = b.dataset.d;
    b.onpointerdown = e => { e.preventDefault(); st.mode = 'MANUAL'; d === 'S' ? stopNow() : drive(d, st.speed); };
    b.onpointerup = b.onpointerleave = b.onpointercancel = () => { if (d !== 'S') stopNow(); };
  });

  const held = new Set(), kMap = { w: 'F', arrowup: 'F', s: 'B', arrowdown: 'B', a: 'L', arrowleft: 'L', d: 'R', arrowright: 'R' };
  window.addEventListener('keydown', e => {
    if (e.target.tagName === 'INPUT') return;
    const k = e.key.toLowerCase();
    if (k === ' ') { e.preventDefault(); return haltAll(true); }
    if (kMap[k] && !held.has(k)) { e.preventDefault(); held.add(k); st.mode = 'MANUAL'; drive(kMap[k], st.speed); }
  });
  window.addEventListener('keyup', e => { if (held.delete(e.key.toLowerCase()) && !held.size) stopNow(); });

  const clicks = {
    btnStop: () => haltAll(true),
    btnScan3D: () => { send({ cmd: 'SCAN_3D' }); setStatus('Full 180° sweep started (0° → 180°)...'); },
    btnChase: () => map3d.setCamera('chase'), btnTop: () => map3d.setCamera('top'), btnFree: () => map3d.setCamera('free'),
    btnGrid: () => { $('btnGrid').textContent = `Grid: ${map3d.toggleGrid() ? 'ON' : 'OFF'}`; },
    btnClear: () => { map3d.clear(); nav.clearGrid(); $('tVox').textContent = '0'; },
    btnGo: () => {
      if (!st.on) return setStatus('Connect to ESP32 first!');
      if (!st.goalFromTap || !nav.goal) { const g = nav.setRelativeGoal(parseFloat($('gDist').value) || 1.5, parseFloat($('gAng').value) || 90); map3d.setGoal(g.x, g.y, true); map3d.setPath(nav.path); }
      st.mode = 'GOAL'; $('gState').textContent = 'ACTIVE'; setStatus('Navigating to goal with A* + UCI AI...');
    },
    btnCancel: () => { nav.goal = null; st.goalFromTap = false; map3d.setGoal(0, 0, false); map3d.setPath([]); haltAll(false); },
    btnCalSave: () => { nav.saveCal({ time100cmMs: Math.max(500, +$('c100').value || 3200), time90degMs: Math.max(150, +$('c90').value || 650), refPwm: nav.vMax || 180 }); setStatus('Calibration saved.'); },
    btnResetPose: () => { nav.resetPose(); map3d.setRoverPose(0, 0, 0); map3d.setTrail([]); setStatus('Pose reset to (0,0).'); },
    btnHomeTurret: () => { send({ cmd: 'HOME_TURRET' }); setStatus('Turret zeroed at 90°.'); }
  };
  Object.entries(clicks).forEach(([id, fn]) => { $(id).onclick = fn; });
  document.querySelectorAll('.tab').forEach(b => b.onclick = () => {
    document.querySelectorAll('.tab,.pane').forEach(x => x.classList.remove('active'));
    b.classList.add('active'); $(b.dataset.tab).classList.add('active');
    st.tab = b.dataset.tab; $('tapHint').classList.toggle('show', st.tab === 'tGoal');
  });
  $('spdSlider').oninput = e => { st.speed = +e.target.value; $('spdVal').textContent = `${st.speed}`; };
  $('chkSafe').onchange  = e => { st.safe = e.target.checked; send({ cmd: 'SAFETY', enabled: st.safe }); };
  document.querySelectorAll('.preset').forEach(b => b.onclick = () => { $('gAng').value = b.dataset.a; st.goalFromTap = false; });
  $('gDist').oninput = $('gAng').oninput = () => { st.goalFromTap = false; };
  $('c100').value = nav.cal.time100cmMs; $('c90').value = nav.cal.time90degMs;
})();
