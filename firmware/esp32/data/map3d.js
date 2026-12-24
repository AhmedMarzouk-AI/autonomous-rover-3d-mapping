// 3D heatmap scene
class RoverMap3D {
  constructor(canvas, opts = {}) {
    this.canvas = canvas; this.onFloorClick = opts.onFloorClick || null; this.turretH = opts.turretHeightCm || 12;
    this.scene = new THREE.Scene(); this.scene.background = new THREE.Color(0x050a14); this.scene.fog = new THREE.FogExp2(0x050a14, 0.0014);
    this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true, powerPreference: 'high-performance' });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    this.camera = new THREE.PerspectiveCamera(52, 1, 2, 1800);
    this.camMode = 'chase'; this.camTarget = new THREE.Vector3(0, 10, 0);
    this.orbitR = 200; this.orbitAz = 0; this.orbitEl = 0.62; this.roverPose = { x: 0, y: 0, heading: 0 };
    this.MAX_VOX = 4500; this.VOX_CM = 6; this.voxMap = new Map(); this.voxCount = 0; this.showOcc = true;
    this._dum = new THREE.Object3D(); this._col = new THREE.Color();
    this._ptrs = new Map(); this._drag = null; this._moved = false; this._pinch = 0;
    this._ray = new THREE.Raycaster(); this._plane = new THREE.Plane(new THREE.Vector3(0, 1, 0), 0);
    this._buildScene(); this._bindEvents(); this.resize(); this._loop();
  }

  static to3(x, y, z = 0) { return new THREE.Vector3(x, z, -y); }

  _buildScene() {
    const add = (parent, obj, p) => { if (p) obj.position.set(...p); parent.add(obj); return obj; };
    const phong = (color, ex = {}) => new THREE.MeshPhongMaterial(Object.assign({ color }, ex));
    const basic = (color, ex = {}) => new THREE.MeshBasicMaterial(Object.assign({ color }, ex));

    add(this.scene, new THREE.AmbientLight(0x8bb8e8, 0.75));
    add(this.scene, new THREE.DirectionalLight(0xe0f7ff, 0.9), [120, 260, 140]);
    this.rLight = add(this.scene, new THREE.PointLight(0x00e5ff, 0.85, 500), [0, 85, 0]);

    const grid = add(this.scene, new THREE.GridHelper(800, 40, 0x0ea5e9, 0x10233d), [0, 0.05, 0]);
    grid.material.opacity = 0.5; grid.material.transparent = true;
    this.radar = add(this.scene, new THREE.Group());
    for (const [r, c, op] of [[25, 0xff3b30, 0.55], [50, 0xfbbf24, 0.42], [100, 0x00e5ff, 0.25], [200, 0x00e5ff, 0.14]]) {
      const pts = Array.from({ length: 49 }, (_, i) => { const a = i / 48 * Math.PI * 2; return new THREE.Vector3(Math.cos(a) * r, 0.4, Math.sin(a) * r); });
      this.radar.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts), new THREE.LineBasicMaterial({ color: c, transparent: true, opacity: op })));
    }

    // Rover model
    this.rover = add(this.scene, new THREE.Group());
    const dMat = phong(0x0f2744, { emissive: 0x061426, shininess: 70 }), eMat = new THREE.LineBasicMaterial({ color: 0x00e5ff, transparent: true, opacity: 0.7 });
    for (const y of [3.5, 8.5]) { const g = new THREE.BoxGeometry(15, 0.8, 24), m = add(this.rover, new THREE.Mesh(g, dMat), [0, y, 0]); m.add(new THREE.LineSegments(new THREE.EdgesGeometry(g), eMat)); }
    const wG = new THREE.CylinderGeometry(3.3, 3.3, 2.4, 14), hG = new THREE.CylinderGeometry(1.6, 1.6, 2.55, 8); wG.rotateZ(Math.PI / 2); hG.rotateZ(Math.PI / 2);
    const wM = phong(0x1e293b), hM = phong(0xfacc15);
    this.wheels = [[-8.8,-6.5],[8.8,-6.5],[-8.8,6.5],[8.8,6.5]].map(([x, z]) => {
      const wg = add(this.rover, new THREE.Group(), [x, 3.3, z]); wg.add(new THREE.Mesh(wG, wM), new THREE.Mesh(hG, hM)); return wg;
    });
    const mcuG = new THREE.BoxGeometry(10, 2.2, 8), mcuM = add(this.rover, new THREE.Mesh(mcuG, phong(0x172554)), [0, 10, 3.5]);
    mcuM.add(new THREE.LineSegments(new THREE.EdgesGeometry(mcuG), new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.65 })));

    this.irLMat = basic(0x10b981); this.irRMat = basic(0x10b981); const irG = new THREE.SphereGeometry(0.9, 8, 8);
    add(this.rover, new THREE.Mesh(irG, this.irLMat), [-5.5, 2.2, -12.2]); add(this.rover, new THREE.Mesh(irG, this.irRMat), [5.5, 2.2, -12.2]);

    this.panGrp = add(this.rover, new THREE.Group(), [0, 10.5, -8.5]);
    add(this.panGrp, new THREE.Mesh(new THREE.CylinderGeometry(2, 2.2, 2.2, 10), phong(0x334155)));
    this.tiltGrp = add(this.panGrp, new THREE.Group(), [0, 2, 0]);
    add(this.tiltGrp, new THREE.Mesh(new THREE.BoxGeometry(4.6, 2.2, 1.2), phong(0x0284c7)));
    const bG = new THREE.ConeGeometry(10, 1, 14, 1, true); bG.translate(0, -0.5, 0); bG.rotateX(Math.PI / 2);
    this.beamMat = basic(0x00e5ff, { transparent: true, opacity: 0.18, side: THREE.DoubleSide, depthWrite: false });
    this.beam = add(this.tiltGrp, new THREE.Mesh(bG, this.beamMat)); this.beam.scale.set(1, 1, 50);
    this.rearMat = new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.45 });
    this.rearLine = add(this.rover, new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(0, 9.5, 12.2), new THREE.Vector3(0, 9.5, 62)]), this.rearMat));

    // Map layers
    const s = this.VOX_CM * 0.86;
    this.voxMesh = add(this.scene, new THREE.InstancedMesh(new THREE.BoxGeometry(s, s, s), new THREE.MeshLambertMaterial({ color: 0xffffff, emissive: 0x111827, transparent: true, opacity: 0.92 }), this.MAX_VOX));
    this.voxMesh.count = 0; this.voxMesh.frustumCulled = false;
    const tG = new THREE.PlaneGeometry(9.2, 9.2); tG.rotateX(-Math.PI / 2);
    this.occMesh = add(this.scene, new THREE.InstancedMesh(tG, basic(0xffffff, { transparent: true, opacity: 0.25, depthWrite: false }), 3600), [0, 0.2, 0]);
    this.occMesh.count = 0; this.occMesh.frustumCulled = false;

    this.pathLine  = add(this.scene, new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: 0x00e5ff })));
    this.trailLine = add(this.scene, new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: 0x10b981, transparent: true, opacity: 0.65 })));
    this.beacon = add(this.scene, new THREE.Group()); this.beacon.visible = false;
    const rG = new THREE.RingGeometry(7, 10, 24); rG.rotateX(-Math.PI / 2);
    this.bRing = add(this.beacon, new THREE.Mesh(rG, basic(0x00e5ff, { side: THREE.DoubleSide, transparent: true, opacity: 0.85 })), [0, 0.8, 0]);
    add(this.beacon, new THREE.Mesh(new THREE.CylinderGeometry(1, 2, 36, 10, 1, true), basic(0x00e5ff, { transparent: true, opacity: 0.35, side: THREE.DoubleSide })), [0, 18, 0]);
  }

  setRoverPose(x, y, h, spin = 0) {
    this.roverPose = { x, y, heading: h }; const p = RoverMap3D.to3(x, y, 0);
    this.rover.position.copy(p); this.rover.rotation.y = h;
    this.radar.position.set(p.x, 0, p.z); this.radar.rotation.y = h; this.rLight.position.set(p.x, 85, p.z);
    if (spin) for (const w of this.wheels) w.rotation.x -= spin * 0.25;
  }

  updateVisuals(p) {
    this.panGrp.rotation.y = ((p.theta - 90) * Math.PI) / 180; this.tiltGrp.rotation.x = ((p.phi || 0) * Math.PI) / 180;
    const fVal = p.r_front >= 240 ? 160 : (p.r_front || 160), bL = Math.max(8, Math.min(fVal, 180)), sp = Math.max(0.4, bL * 0.012);
    this.beam.scale.set(sp, sp, bL);
    this.beamMat.color.setHex((p.r_front < 25 || ((p.phi || 0) >= 35 && p.r_front < 65)) ? 0xff3b30 : (p.r_front <= 50 ? 0xfbbf24 : 0x00e5ff));
    const rVal = p.r_rear >= 240 ? 140 : (p.r_rear || 140);
    this.rearLine.geometry.attributes.position.array[5] = 12.2 + Math.max(8, Math.min(rVal, 180));
    this.rearLine.geometry.attributes.position.needsUpdate = true;
    this.rearMat.color.setHex(p.r_rear < 25 ? 0xff3b30 : (p.r_rear <= 50 ? 0xfbbf24 : 0x38bdf8));
    this.irLMat.color.setHex(p.ir_l ? 0xff3b30 : 0x10b981); this.irRMat.color.setHex(p.ir_r ? 0xff3b30 : 0x10b981);
  }

  ingestPacket(p, pose) {
    const c = Math.cos(pose.heading), s = Math.sin(pose.heading), W = (xl, yl) => [pose.x + xl * c - yl * s, pose.y + xl * s + yl * c];
    if (p.r_front >= 3 && p.r_front <= 240) {
      const th = p.theta * Math.PI / 180, ph = (p.phi || 0) * Math.PI / 180, r = p.r_front, [wx, wy] = W(r * Math.cos(ph) * Math.cos(th), r * Math.cos(ph) * Math.sin(th) + 8.5);
      const ov = (p.phi || 0) >= 35 && r < 70;
      this.addVoxel(wx, wy, this.turretH + r * Math.sin(ph), (r < 25 || ov) ? (ov ? 0xff6b1a : 0xff3b30) : (r <= 50 ? 0xfbbf24 : (r > 120 ? 0x10b981 : 0x00e5ff)));
    }
    if (p.r_rear >= 3 && p.r_rear <= 200) { const [wx, wy] = W(0, -(p.r_rear + 12)); this.addVoxel(wx, wy, 9.5, p.r_rear < 25 ? 0xff3b30 : (p.r_rear <= 50 ? 0xfbbf24 : 0x0ea5e9)); }
    if (p.ir_l) { const [wx, wy] = W(-6, 14); this.addVoxel(wx, wy, 2, 0xff1744); }
    if (p.ir_r) { const [wx, wy] = W( 6, 14); this.addVoxel(wx, wy, 2, 0xff1744); }
  }

  addVoxel(wx, wy, wz, hex) {
    const vs = this.VOX_CM, ix = Math.round(wx / vs), iy = Math.round(wy / vs), iz = Math.max(0, Math.round(wz / vs)), key = `${ix},${iy},${iz}`;
    this._col.setHex(hex);
    let idx = this.voxMap.get(key);
    if (idx === undefined) {
      if (this.voxCount >= this.MAX_VOX) return;
      idx = this.voxCount++; this.voxMap.set(key, idx);
      this._dum.position.copy(RoverMap3D.to3(ix * vs, iy * vs, Math.max(vs * 0.5, iz * vs))); this._dum.updateMatrix();
      this.voxMesh.setMatrixAt(idx, this._dum.matrix); this.voxMesh.count = this.voxCount; this.voxMesh.instanceMatrix.needsUpdate = true;
    }
    this.voxMesh.setColorAt(idx, this._col); if (this.voxMesh.instanceColor) this.voxMesh.instanceColor.needsUpdate = true;
  }

  _setLine(line, pts, z) {
    line.visible = pts && pts.length >= 2; if (!line.visible) return;
    line.geometry.dispose(); line.geometry = new THREE.BufferGeometry().setFromPoints(pts.map(p => RoverMap3D.to3(p.x, p.y, z)));
  }
  setPath(pts)  { this._setLine(this.pathLine, pts, 3); }
  setTrail(pts) { this._setLine(this.trailLine, pts, 1.2); }
  setGoal(x, y, vis = true) { this.beacon.visible = vis; if (vis) { const p = RoverMap3D.to3(x, y, 0); this.beacon.position.set(p.x, 0, p.z); } }
  updateOverlay(cells) {
    if (!this.showOcc || !cells) { this.occMesh.count = 0; return; }
    const cF = new THREE.Color(0x064e3b), cH = new THREE.Color(0x991b1b); let n = 0;
    for (const c of cells) { if (n >= 3600) break; this._dum.position.copy(RoverMap3D.to3(c.x, c.y, 0.25)); this._dum.updateMatrix(); this.occMesh.setMatrixAt(n, this._dum.matrix); this.occMesh.setColorAt(n, c.state === 3 ? cH : cF); n++; }
    this.occMesh.count = n; this.occMesh.instanceMatrix.needsUpdate = true; if (this.occMesh.instanceColor) this.occMesh.instanceColor.needsUpdate = true;
  }
  setCamera(m) { this.camMode = m; this.orbitEl = m === 'top' ? 1.48 : (m === 'chase' ? 0.58 : 0.65); this.orbitR = m === 'top' ? 300 : (m === 'chase' ? 185 : 225); }
  toggleGrid() { this.showOcc = !this.showOcc; if (!this.showOcc) this.occMesh.count = 0; return this.showOcc; }
  clear() { this.voxMap.clear(); this.voxCount = this.voxMesh.count = this.occMesh.count = 0; this.setPath([]); this.setTrail([]); }

  _bindEvents() {
    window.addEventListener('resize', () => this.resize());
    this.canvas.addEventListener('pointerdown', e => {
      this.canvas.setPointerCapture(e.pointerId); this._ptrs.set(e.pointerId, { x: e.clientX, y: e.clientY });
      if (this._ptrs.size === 1) { this._drag = { x: e.clientX, y: e.clientY }; this._moved = false; }
      else if (this._ptrs.size === 2) { const p = [...this._ptrs.values()]; this._pinch = Math.hypot(p[0].x - p[1].x, p[0].y - p[1].y); this._moved = true; }
    });
    this.canvas.addEventListener('pointermove', e => {
      if (!this._ptrs.has(e.pointerId)) return;
      const pr = this._ptrs.get(e.pointerId), dx = e.clientX - pr.x, dy = e.clientY - pr.y; this._ptrs.set(e.pointerId, { x: e.clientX, y: e.clientY });
      if (this._ptrs.size === 2) { const p = [...this._ptrs.values()], d = Math.hypot(p[0].x - p[1].x, p[0].y - p[1].y); this.orbitR = Math.max(60, Math.min(620, this.orbitR + (this._pinch - d) * 0.9)); this._pinch = d; return; }
      if (this._drag && Math.hypot(e.clientX - this._drag.x, e.clientY - this._drag.y) > 6) { this._moved = true; if (this.camMode === 'chase') this.camMode = 'free'; }
      if (this._moved) { this.orbitAz -= dx * 0.007; this.orbitEl = Math.max(0.12, Math.min(1.52, this.orbitEl + dy * 0.006)); }
    });
    const up = e => {
      const tap = this._ptrs.size === 1 && !this._moved; this._ptrs.delete(e.pointerId);
      if (tap && this.onFloorClick) {
        const r = this.canvas.getBoundingClientRect(), hit = new THREE.Vector3();
        this._ray.setFromCamera(new THREE.Vector2(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1), this.camera);
        if (this._ray.ray.intersectPlane(this._plane, hit)) this.onFloorClick(hit.x, -hit.z);
      }
    };
    this.canvas.addEventListener('pointerup', up); this.canvas.addEventListener('pointercancel', up);
    this.canvas.addEventListener('wheel', e => { e.preventDefault(); this.orbitR = Math.max(55, Math.min(650, this.orbitR + e.deltaY * 0.25)); }, { passive: false });
  }

  resize() { const p = this.canvas.parentElement; if (!p) return; const w = p.clientWidth || 640, h = p.clientHeight || 480; this.renderer.setSize(w, h, false); this.camera.aspect = w / h; this.camera.updateProjectionMatrix(); }
  _loop() {
    requestAnimationFrame(() => this._loop());
    this.camTarget.lerp(RoverMap3D.to3(this.roverPose.x, this.roverPose.y, 10), 0.14);
    if (this.camMode === 'chase') { let d = this.roverPose.heading - this.orbitAz; while (d > Math.PI) d -= Math.PI * 2; while (d < -Math.PI) d += Math.PI * 2; this.orbitAz += d * 0.08; }
    const rh = this.orbitR * Math.cos(this.orbitEl);
    this.camera.position.set(this.camTarget.x + rh * Math.sin(this.orbitAz), this.camTarget.y + this.orbitR * Math.sin(this.orbitEl), this.camTarget.z + rh * Math.cos(this.orbitAz));
    this.camera.lookAt(this.camTarget);
    if (this.beacon.visible) { const s = 1 + 0.15 * Math.sin(performance.now() * 0.006); this.bRing.scale.set(s, s, 1); }
    this.renderer.render(this.scene, this.camera);
  }
}
