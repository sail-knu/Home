/* TCCBF Multi-Robot — 3D lab scene (three.js r128). 1 unit = 1 m; sim (x, y) → three (X = x, Z = −y). */
(function () {
  'use strict';
  const TC = window.TC;
  const DynLine = TC.DynLine;
  const BODY = TC.ROBOT_BODY;
  const Y_ZONE = 0.003, Y_LINE = 0.006, Y_PATH = 0.009;
  const lerp = (a, b, t) => a + (b - a) * t;
  const COL = { stbd: 0x16b364, port: 0xe5484d, plan: 0xf97316, ok: 0x22c55e, bad: 0xef4444 };
  const LED = { track: 0x3ddc84, watch: 0x9be15d, bind: 0xff8a1f, overlap: 0xff3b3b, arrived: 0x4aa8ff };
  const THEME = {
    light: { bg: 0xe8ecef, wall: 0xcfd6dc, hemiSky: 0xffffff, hemiGnd: 0xaeb8c1, hemiI: 0.78, keyI: 0.9, body: 0x2c3138, plate: 0x3a414a, nominal: 0x5b6b78, fade: [0.91, 0.925, 0.937] },
    dark: { bg: 0x0a0f14, wall: 0x27323d, hemiSky: 0x9fb4cc, hemiGnd: 0x0a0f14, hemiI: 0.5, keyI: 0.7, body: 0x3a414a, plate: 0x4a525c, nominal: 0xc9d4de, fade: [0.04, 0.06, 0.08] },
  };

  function floorTexture(dark) {
    const c = document.createElement('canvas'); c.width = c.height = 512;
    const g = c.getContext('2d');
    g.fillStyle = dark ? '#111920' : '#e3e7ea'; g.fillRect(0, 0, 512, 512);
    let s = 11;
    const rnd = () => ((s = (s * 16807) % 2147483647) / 2147483647);
    for (let i = 0; i < 3000; i++) { g.fillStyle = dark ? `rgba(255,255,255,${rnd() * 0.03})` : `rgba(0,0,0,${rnd() * 0.03})`; g.fillRect(rnd() * 512, rnd() * 512, 2, 2); }
    g.strokeStyle = dark ? 'rgba(140,180,210,0.10)' : 'rgba(30,50,70,0.09)'; g.lineWidth = 2;
    for (let i = 128; i < 512; i += 128) { g.beginPath(); g.moveTo(i, 0); g.lineTo(i, 512); g.moveTo(0, i); g.lineTo(512, i); g.stroke(); }
    g.strokeStyle = dark ? 'rgba(150,190,220,0.30)' : 'rgba(30,50,70,0.26)'; g.lineWidth = 4;
    g.strokeRect(0, 0, 512, 512);
    const t = new THREE.CanvasTexture(c);
    t.wrapS = t.wrapT = THREE.RepeatWrapping; t.anisotropy = 8;
    return t;
  }

  let G = null;
  function geos() {
    if (G) return G;
    const nose = new THREE.Shape();
    nose.moveTo(0.055, 0); nose.lineTo(-0.02, 0.038); nose.lineTo(-0.02, -0.038); nose.closePath();
    const noseG = new THREE.ExtrudeGeometry(nose, { depth: 0.004, bevelEnabled: false }); noseG.rotateX(-Math.PI / 2);
    const flag = new THREE.Shape(); flag.moveTo(0, 0); flag.lineTo(0.11, -0.035); flag.lineTo(0, -0.07); flag.closePath();
    G = {
      base: new THREE.CylinderGeometry(BODY, BODY, 0.05, 48),
      plate: new THREE.CylinderGeometry(BODY - 0.008, BODY - 0.008, 0.008, 48),
      top: new THREE.CylinderGeometry(BODY - 0.003, BODY - 0.003, 0.012, 48),
      wheel: new THREE.CylinderGeometry(0.034, 0.034, 0.026, 24).rotateX(Math.PI / 2),
      hub: new THREE.BoxGeometry(0.05, 0.012, 0.028),
      post: new THREE.CylinderGeometry(0.006, 0.006, 0.09, 8),
      caster: new THREE.SphereGeometry(0.016, 12, 8),
      lidar: new THREE.CylinderGeometry(0.042, 0.046, 0.036, 28),
      cap: new THREE.CylinderGeometry(0.036, 0.036, 0.014, 28),
      win: new THREE.BoxGeometry(0.012, 0.012, 0.034),
      led: new THREE.TorusGeometry(BODY + 0.002, 0.006, 8, 64).rotateX(Math.PI / 2),
      nose: noseG,
      disc: new THREE.CircleGeometry(1, 64),
      ring: new THREE.RingGeometry(0.1, 0.14, 48),
      pole: new THREE.CylinderGeometry(0.005, 0.005, 0.32, 8),
      flag: new THREE.ShapeGeometry(flag),
    };
    return G;
  }

  class RobotWorld {
    constructor(container, labelLayer) {
      this.container = container; this.labelLayer = labelLayer;
      this.S = 1;
      this.lineMats = []; this.vis = new Map(); this.show = {}; this.time = 0;
      this.dark = false;
      const r = (this.renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' }));
      r.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
      r.shadowMap.enabled = true; r.shadowMap.type = THREE.PCFSoftShadowMap;
      r.domElement.className = 'gl';
      container.prepend(r.domElement);
      this.scene = new THREE.Scene();
      this.camera = new THREE.PerspectiveCamera(42, 1, 0.05, 300);
      this.controls = new THREE.OrbitControls(this.camera, r.domElement);
      const ct = this.controls;
      ct.enableDamping = true; ct.dampingFactor = 0.08; ct.maxPolarAngle = Math.PI * 0.47; ct.minDistance = 0.6; ct.maxDistance = 40; ct.screenSpacePanning = false;
      ct.addEventListener('start', () => { this.tween = null; });

      this.mats = {
        body: new THREE.MeshStandardMaterial({ color: THEME.light.body, roughness: 0.55, metalness: 0.2 }),
        plate: new THREE.MeshStandardMaterial({ color: THEME.light.plate, roughness: 0.6, metalness: 0.2 }),
        rubber: new THREE.MeshStandardMaterial({ color: 0x15171a, roughness: 0.95 }),
        metal: new THREE.MeshStandardMaterial({ color: 0xb9c1c8, roughness: 0.35, metalness: 0.8 }),
        lidar: new THREE.MeshStandardMaterial({ color: 0x15181c, roughness: 0.4, metalness: 0.3 }),
        win: new THREE.MeshBasicMaterial({ color: 0x5fd4ff }),
        white: new THREE.MeshStandardMaterial({ color: 0xf2f4f5, roughness: 0.5 }),
        pole: new THREE.MeshStandardMaterial({ color: 0x9aa4ad, roughness: 0.5, metalness: 0.5 }),
      };
      this.hemi = new THREE.HemisphereLight(THEME.light.hemiSky, THEME.light.hemiGnd, THEME.light.hemiI);
      this.key = new THREE.DirectionalLight(0xffffff, THEME.light.keyI);
      this.key.position.set(3.5, 9, 4.5);
      this.key.castShadow = true;
      this.key.shadow.mapSize.set(2048, 2048);
      this.key.shadow.bias = -0.0004; this.key.shadow.radius = 3;
      this.scene.add(this.hemi, this.key, this.key.target);
      this.scene.background = new THREE.Color(THEME.light.bg);
      this.scene.fog = new THREE.Fog(THEME.light.bg, 18, 60);

      this.tex = { light: floorTexture(false), dark: floorTexture(true) };
      [this.tex.light, this.tex.dark].forEach((t) => t.repeat.set(80, 80));
      this.floor = new THREE.Mesh(new THREE.PlaneGeometry(80, 80), new THREE.MeshStandardMaterial({ map: this.tex.light, roughness: 0.92, metalness: 0, polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 1 }));
      this.floor.rotation.x = -Math.PI / 2; this.floor.receiveShadow = true;
      this.scene.add(this.floor);
      this.wallMat = new THREE.MeshStandardMaterial({ color: THEME.light.wall, roughness: 0.7 });
      this.walls = new THREE.Group(); this.scene.add(this.walls);

      this.buildOverlays();
      this.raycaster = new THREE.Raycaster();
      this.tween = null; this.camMode = 'orbit'; this.home = { half: 4 };
      this.lastSel = null;
      this.resize();
      this.ro = new ResizeObserver(() => this.resize()); this.ro.observe(container);
    }

    lineMat(o) {
      const m = new THREE.LineMaterial({
        color: o.color == null ? 0xffffff : o.color, linewidth: o.width || 2, transparent: true, opacity: o.opacity == null ? 1 : o.opacity,
        depthWrite: false, dashed: !!o.dashed, dashSize: o.dashSize || 1, gapSize: o.gapSize || 1, vertexColors: !!o.vertexColors,
      });
      if (this.size) m.resolution.set(this.size.w, this.size.h);
      this.lineMats.push(m);
      return m;
    }
    staticLine(pts, o) {
      const g = new THREE.LineGeometry(); g.setPositions(pts);
      const l = new THREE.Line2(g, this.lineMat(o));
      l.computeLineDistances(); l.renderOrder = o.order || 4; l.frustumCulled = false;
      this.scene.add(l);
      return l;
    }
    dyn(maxPts, o) { const d = new DynLine(this, maxPts, o); this.scene.add(d.obj); return d; }

    buildOverlays() {
      const circ = TC.unitCircle(128);
      this.circlePts = circ;
      const ov = (this.ov = {});
      ov.tcP = this.staticLine(circ, { color: COL.port, width: 1.6, opacity: 0.6, dashed: true, dashSize: 0.07, gapSize: 0.06 });
      ov.tcSpoke = this.staticLine([0, 0, 0, 1, 0, 0], { color: COL.stbd, width: 1.4, opacity: 0.8 });
      ov.tcDot = new THREE.Mesh(geos().disc, new THREE.MeshBasicMaterial({ color: COL.stbd, transparent: true, depthWrite: false }));
      ov.tcDot.rotation.x = -Math.PI / 2; ov.tcDot.renderOrder = 6; this.scene.add(ov.tcDot);
      ov.barrier = []; ov.fill = []; ov.link = [];
      ov.fan = this.dyn(41 * 120, { width: 1.5, opacity: 0.75, vertexColors: true, order: 3, fadeTo: THEME.light.fade });
      ov.fanChosen = this.dyn(160, { color: COL.plan, width: 2.6, opacity: 1, order: 6 });
      ov.fanNominal = this.dyn(160, { color: THEME.light.nominal, width: 1.6, opacity: 0.9, dashed: true, dashSize: 0.06, gapSize: 0.05, order: 6 });
      ov.sel = this.staticLine(circ, { color: COL.plan, width: 2.2, opacity: 0.95, order: 8 });
      ov.ghost = this.dyn(8, { color: COL.plan, width: 2.4, opacity: 1, order: 8 });
      ov.ghostRing = this.staticLine(circ, { color: COL.plan, width: 1.6, opacity: 0.9, dashed: true, dashSize: 0.05, gapSize: 0.05, order: 8 });
      ov.ghostRing.visible = false;
      ov.arena = this.staticLine([-1, 0, -1, 1, 0, -1, 1, 0, 1, -1, 0, 1, -1, 0, -1], { color: 0x8796a3, width: 1.2, opacity: 0.6, order: 2 });
    }

    pool(arr, make) { return (i) => { while (arr.length <= i) arr.push(make()); return arr[i]; }; }

    setArena(half) {
      this.home.half = half;
      while (this.walls.children.length) this.walls.remove(this.walls.children[0]);
      const h = 0.14, th = 0.06, L = 2 * half + th;
      [[0, half + th / 2, L, th], [0, -half - th / 2, L, th], [half + th / 2, 0, th, L], [-half - th / 2, 0, th, L]].forEach(([x, y, w, d]) => {
        const m = new THREE.Mesh(new THREE.BoxGeometry(w, h, d), this.wallMat);
        m.position.set(x, h / 2, -y); m.castShadow = m.receiveShadow = true;
        this.walls.add(m);
      });
      this.ov.arena.scale.setScalar(half); this.ov.arena.position.y = Y_ZONE;
      const sc = this.key.shadow.camera, e = half + 1.5;
      sc.left = -e; sc.right = e; sc.top = e; sc.bottom = -e; sc.near = 0.5; sc.far = 30; sc.updateProjectionMatrix();
    }

    buildRobot(r) {
      const g = geos(), m = this.mats;
      const group = new THREE.Group(), model = new THREE.Group();
      group.add(model);
      const add = (geo, mat, x, y, z, parent) => { const o = new THREE.Mesh(geo, mat); o.position.set(x, y, z); o.castShadow = true; o.receiveShadow = true; (parent || model).add(o); return o; };
      add(g.base, m.body, 0, 0.045, 0);
      const topMat = new THREE.MeshStandardMaterial({ color: r.color, roughness: 0.45, metalness: 0.1 });
      const ledMat = new THREE.MeshBasicMaterial({ color: LED.track });
      const led = new THREE.Mesh(g.led, ledMat); led.position.y = 0.05; model.add(led);
      [[0.085, 0.085], [0.085, -0.085], [-0.085, 0.085], [-0.085, -0.085]].forEach(([x, z]) => add(g.post, m.metal, x, 0.115, z));
      add(g.plate, m.plate, 0, 0.112, 0);
      add(g.top, topMat, 0, 0.162, 0);
      add(g.nose, m.white, 0.075, 0.168, 0);
      add(g.lidar, m.lidar, -0.01, 0.186, 0);
      const cap = add(g.cap, m.lidar, -0.01, 0.211, 0);
      add(g.win, m.win, 0.033, 0, 0, cap).castShadow = false;
      const wheels = [-1, 1].map((sgn) => {
        const w = new THREE.Group(); w.position.set(0, 0.034, sgn * (BODY + 0.006)); model.add(w);
        add(g.wheel, m.rubber, 0, 0, 0, w); add(g.hub, m.metal, 0, 0, 0, w);
        return w;
      });
      add(g.caster, m.metal, -0.125, 0.016, 0);
      return { group, model, wheels, cap, ledMat, topMat };
    }

    ensureVis(r) {
      let v = this.vis.get(r.id);
      if (v) return v;
      const m = this.buildRobot(r);
      this.scene.add(m.group);
      const col = new THREE.Color(r.color).getHex();
      const zone = new THREE.Mesh(geos().disc, new THREE.MeshBasicMaterial({ color: col, transparent: true, opacity: 0.16, depthWrite: false }));
      zone.rotation.x = -Math.PI / 2; zone.renderOrder = 1; this.scene.add(zone);
      const zoneRing = this.staticLine(this.circlePts, { color: col, width: 1.3, opacity: 0.8, order: 2 });
      const tc = this.staticLine(this.circlePts, { color: COL.stbd, width: 1.3, opacity: 0.55, order: 3 });
      const trail = this.dyn(6001, { color: col, width: 2.2, opacity: 0.95, order: 3 });
      const pred = this.dyn(400, { color: col, width: 1.6, opacity: 0.8, dashed: true, dashSize: 0.07, gapSize: 0.06, order: 4 });
      const vec = this.staticLine([0, 0, 0, 1, 0, 0], { color: col, width: 2, opacity: 0.95, order: 5 });
      // goal pin and the start→goal reference line used by the LOS guidance
      const goal = new THREE.Group();
      const gring = new THREE.Mesh(geos().ring, new THREE.MeshBasicMaterial({ color: col, transparent: true, opacity: 0.95, depthWrite: false, side: THREE.DoubleSide }));
      gring.rotation.x = -Math.PI / 2; gring.position.y = Y_ZONE; gring.renderOrder = 2; goal.add(gring);
      const pole = new THREE.Mesh(geos().pole, this.mats.pole); pole.position.y = 0.16; pole.castShadow = true; goal.add(pole);
      const flag = new THREE.Mesh(geos().flag, new THREE.MeshStandardMaterial({ color: col, side: THREE.DoubleSide, roughness: 0.6 }));
      flag.position.set(0.005, 0.315, 0); flag.castShadow = true; goal.add(flag);
      goal.position.set(r.goal[0], 0, -r.goal[1]);
      this.scene.add(goal);
      const ref = this.staticLine([r.wp[0][0], Y_ZONE, -r.wp[0][1], r.goal[0], Y_ZONE, -r.goal[1]], { color: col, width: 1.2, opacity: 0.45, dashed: true, dashSize: 0.08, gapSize: 0.08, order: 2 });
      const label = document.createElement('div');
      label.className = 'tag robot';
      label.innerHTML = '<span class="dot"></span><b></b><span class="sp"></span><span class="enc"></span>';
      label.querySelector('.dot').style.background = r.color;
      label.querySelector('b').textContent = r.short;
      this.labelLayer.appendChild(label);
      v = { ...m, zone, zoneRing, tc, trail, pred, vec, goal, flag, ref, label, cache: {}, wl: 0, wr: 0 };
      this.vis.set(r.id, v);
      return v;
    }
    dropVis(id) {
      const v = this.vis.get(id);
      if (!v) return;
      [v.group, v.zone, v.zoneRing, v.tc, v.trail.obj, v.pred.obj, v.vec, v.goal, v.ref].forEach((o) => this.scene.remove(o));
      v.label.remove(); v.topMat.dispose(); v.ledMat.dispose();
      this.vis.delete(id);
    }
    clearRobots() { for (const id of Array.from(this.vis.keys())) this.dropVis(id); }
    syncRobots(sim) {
      const ids = new Set(sim.robots.map((r) => r.id));
      for (const id of Array.from(this.vis.keys())) if (!ids.has(id)) this.dropVis(id);
      for (const r of sim.robots) this.ensureVis(r);
    }

    resize() {
      const w = this.container.clientWidth || 1, h = this.container.clientHeight || 1;
      this.size = { w, h };
      this.renderer.setSize(w, h, false);
      this.camera.aspect = w / h; this.camera.updateProjectionMatrix();
      for (const m of this.lineMats) m.resolution.set(w, h);
    }

    setDark(dark) {
      this.dark = dark;
      const T = dark ? THEME.dark : THEME.light;
      this.scene.background.set(T.bg); this.scene.fog.color.set(T.bg);
      this.floor.material.map = dark ? this.tex.dark : this.tex.light; this.floor.material.needsUpdate = true;
      this.wallMat.color.set(T.wall);
      this.hemi.color.set(T.hemiSky); this.hemi.groundColor.set(T.hemiGnd); this.hemi.intensity = T.hemiI; this.key.intensity = T.keyI;
      this.mats.body.color.set(T.body); this.mats.plate.color.set(T.plate);
      this.ov.fan.fade = T.fade;
      this.ov.fanNominal.mat.color.set(T.nominal);
    }

    /* ---------- camera ---------- */
    setView(mode, instant) {
      this.camMode = mode;
      this.controls.enabled = mode !== 'eye';
      this.tween = { t: 0, dur: instant ? 0 : 0.8, p0: this.camera.position.clone(), q0: this.controls.target.clone() };
      this.camera.fov = mode === 'eye' ? 62 : 42; this.camera.updateProjectionMatrix();
    }
    desired(sel) {
      const d = this.home.half * 2.05;
      const ctr = new THREE.Vector3(0, 0, 0);
      if (this.camMode === 'orbit' || (!sel && this.camMode !== 'top')) return { p: new THREE.Vector3(0, d * 0.66, d * 0.8), q: ctr };
      if (this.camMode === 'top') return { p: new THREE.Vector3(0, d * 1.6, 0.001), q: ctr };
      const o = new THREE.Vector3(sel.x, 0, -sel.y), f = new THREE.Vector3(Math.cos(sel.psi), 0, -Math.sin(sel.psi));
      if (this.camMode === 'follow') return { p: o.clone().addScaledVector(f, -1.7).add(new THREE.Vector3(0, 1.35, 0)), q: o.clone().addScaledVector(f, 0.9) };
      return { p: o.clone().addScaledVector(f, 0.02).setY(0.27), q: o.clone().addScaledVector(f, 5).setY(0.12) };
    }
    updateCamera(sel, dt) {
      const ct = this.controls;
      if (this.tween) {
        const tw = this.tween;
        tw.t = tw.dur ? Math.min(1, tw.t + dt / tw.dur) : 1;
        const e = tw.t < 0.5 ? 4 * tw.t ** 3 : 1 - (-2 * tw.t + 2) ** 3 / 2;
        const d = this.desired(sel);
        this.camera.position.lerpVectors(tw.p0, d.p, e); ct.target.lerpVectors(tw.q0, d.q, e);
        if (tw.t >= 1) this.tween = null;
      } else if (sel && this.camMode === 'follow' && this.lastSel && this.lastSel.id === sel.id) {
        const dx = sel.x - this.lastSel.x, dz = -(sel.y - this.lastSel.y);
        this.camera.position.x += dx; this.camera.position.z += dz; ct.target.x += dx; ct.target.z += dz;
      } else if (sel && this.camMode === 'eye') {
        const d = this.desired(sel); this.camera.position.copy(d.p); ct.target.copy(d.q);
      }
      this.lastSel = sel ? { id: sel.id, x: sel.x, y: sel.y } : null;
      if (this.camMode === 'eye') this.camera.lookAt(ct.target); else ct.update();
    }

    pickFloor(cx, cy) {
      const rc = this.renderer.domElement.getBoundingClientRect();
      const ndc = new THREE.Vector2(((cx - rc.left) / rc.width) * 2 - 1, -((cy - rc.top) / rc.height) * 2 + 1);
      this.raycaster.setFromCamera(ndc, this.camera);
      const ray = this.raycaster.ray;
      if (Math.abs(ray.direction.y) < 1e-6) return null;
      const t = -ray.origin.y / ray.direction.y;
      if (t < 0) return null;
      const p = ray.origin.clone().addScaledVector(ray.direction, t);
      return { x: p.x, y: -p.z };
    }
    setGhost(p0, p1, rSafe) {
      const ov = this.ov;
      if (!p0) { ov.ghost.clear(); ov.ghostRing.visible = false; return; }
      const dx = p1.x - p0.x, dy = p1.y - p0.y, len = Math.hypot(dx, dy);
      if (len > 0.05) {
        const ux = dx / len, uy = dy / len;
        const back = (a) => [p1.x - 0.18 * (ux * Math.cos(a) - uy * Math.sin(a)), p1.y - 0.18 * (uy * Math.cos(a) + ux * Math.sin(a))];
        const b1 = back(0.45), b2 = back(-0.45);
        const c = new THREE.Color(COL.plan);
        ov.ghost.setSegments([[[p0.x, p0.y, p1.x, p1.y], c.r, c.g, c.b], [[b1[0], b1[1], p1.x, p1.y, b2[0], b2[1]], c.r, c.g, c.b]], Y_PATH + 0.01);
      } else ov.ghost.clear();
      ov.ghostRing.visible = true; ov.ghostRing.position.set(p0.x, Y_LINE, -p0.y); ov.ghostRing.scale.setScalar(rSafe);
    }

    setPrediction(pred, sim, selId) {
      for (const r of sim.robots) {
        const v = this.vis.get(r.id);
        if (!v) continue;
        const p = pred && pred.paths.get(r.id);
        if (p) v.pred.setPath(p, Y_PATH); else v.pred.clear();
        v.pred.mat.linewidth = r.id === selId ? 2.8 : 1.5;
        v.pred.mat.opacity = r.id === selId ? 1 : 0.7;
      }
    }
    setFan(fan) {
      const ov = this.ov;
      if (!fan) { ov.fan.clear(); ov.fanChosen.clear(); ov.fanNominal.clear(); return; }
      const ok = new THREE.Color(COL.ok), bad = new THREE.Color(COL.bad), neutral = new THREE.Color(this.dark ? 0x9fb3c4 : 0x7d8c99);
      ov.fan.setSegments(fan.arcs.map((a) => { const c = fan.nRows === 0 ? neutral : a.ok ? ok : bad; return [a.pts, c.r, c.g, c.b]; }), Y_LINE + 0.001);
      ov.fanChosen.setPath(fan.chosen.pts, Y_PATH + 0.002);
      ov.fanNominal.setPath(fan.nominal.pts, Y_PATH + 0.001);
    }
    updateTrails(sim) {
      for (const r of sim.robots) {
        const v = this.vis.get(r.id);
        if (!v) continue;
        const flat = [];
        for (const q of r.trail) flat.push(q[0], q[1]);
        flat.push(r.state[0], r.state[1]);
        v.trail.setPath(flat, Y_LINE);
      }
    }
    interp(r, a) {
      const p = r.prev, q = r.state;
      return { x: lerp(p[0], q[0], a), y: lerp(p[1], q[1], a), psi: lerp(p[2], q[2], a), u: lerp(p[3], q[3], a) };
    }

    update(sim, alpha, dt, ui) {
      this.time += dt;
      const P = sim.P, sh = this.show;
      const pose = new Map();
      for (const r of sim.robots) pose.set(r.id, this.interp(r, alpha));
      const overlap = new Set();
      for (const key of sim.stats.inO) key.split(':').forEach((k) => overlap.add(+k));
      const Rr = (u) => (P.rMin || 0) + (P.kTurn * u) / P.rotMax;
      for (const r of sim.robots) {
        const v = this.ensureVis(r), p = pose.get(r.id);
        v.group.position.set(p.x, 0, -p.y); v.group.rotation.y = p.psi;
        // differential drive: wheel speeds v ∓ ω·b/2 (left wheel on the −z side)
        const w = r.input[1], b2 = BODY + 0.006;
        v.wl += ((p.u - w * b2) * dt) / 0.034; v.wr += ((p.u + w * b2) * dt) / 0.034;
        v.wheels[0].rotation.z = -v.wl; v.wheels[1].rotation.z = -v.wr;
        v.cap.rotation.y += dt * 9;
        const act = r.ctl ? r.ctl.enc.filter((e) => e.active).length : 0;
        const bind = r.ctl && r.ctl.actCbf > 0;
        v.ledMat.color.setHex(overlap.has(r.id) ? LED.overlap : r.arrived ? LED.arrived : bind ? LED.bind : act ? LED.watch : LED.track);
        v.zone.visible = v.zoneRing.visible = !!sh.zones;
        v.zone.position.set(p.x, Y_ZONE, -p.y); v.zone.scale.setScalar(P.rSafe);
        v.zoneRing.position.set(p.x, Y_ZONE + 0.0005, -p.y); v.zoneRing.scale.setScalar(P.rSafe);
        v.zone.material.color.set(overlap.has(r.id) ? 0xff3b30 : r.color);
        v.zone.material.opacity = overlap.has(r.id) ? 0.35 : 0.16;
        const R = Rr(p.u);
        v.tc.visible = !!sh.tcAll;
        if (v.tc.visible) { v.tc.position.set(p.x + R * Math.sin(p.psi), Y_LINE, -(p.y - R * Math.cos(p.psi))); v.tc.scale.setScalar(R); v.tc.material.opacity = r.id === ui.selected ? 0.95 : 0.5; v.tc.material.linewidth = r.id === ui.selected ? 2.6 : 1.3; }
        v.trail.obj.visible = !!sh.trails;
        v.pred.obj.visible = !!sh.plan;
        v.goal.visible = v.ref.visible = !!sh.goals;
        v.flag.rotation.y = 0.3 * Math.sin(this.time * 2 + r.id);
        v.vec.visible = !!sh.vectors;
        if (sh.vectors) { v.vec.position.set(p.x, Y_PATH, -p.y); v.vec.rotation.y = p.psi; v.vec.scale.set(Math.max(p.u, 0.001) * 2, 1, 1); }
        v.label.hidden = !sh.labels || (this.camMode === 'eye' && r.id === ui.selected);
        if (!v.label.hidden) this.placeLabel(v, r, p, act, bind, ui.selected === r.id);
      }
      if (sh.labels) this.layoutLabels(ui.selected);

      // selected robot: port circle, barrier rings, links, fan
      const ov = this.ov;
      const sel = ui.selected != null ? sim.robots.find((r) => r.id === ui.selected) : null;
      const sp = sel ? pose.get(sel.id) : null;
      const showC = !!(sel && sh.circles);
      ov.tcP.visible = ov.tcSpoke.visible = ov.tcDot.visible = showC;
      let cS = null, D = 0;
      if (sel) {
        const R = Rr(sp.u);
        D = 2 * P.rSafe + R;
        cS = [sp.x + R * Math.cos(sp.psi - Math.PI / 2), sp.y + R * Math.sin(sp.psi - Math.PI / 2)];
        if (showC) {
          const cP = [sp.x + R * Math.cos(sp.psi + Math.PI / 2), sp.y + R * Math.sin(sp.psi + Math.PI / 2)];
          ov.tcP.position.set(cP[0], Y_LINE, -cP[1]); ov.tcP.scale.setScalar(R);
          ov.tcDot.position.set(cS[0], Y_LINE + 0.002, -cS[1]); ov.tcDot.scale.setScalar(0.025);
          ov.tcSpoke.position.set(sp.x, Y_LINE + 0.001, -sp.y); ov.tcSpoke.rotation.y = sp.psi - Math.PI / 2; ov.tcSpoke.scale.set(R, 1, 1);
        }
      }
      const barrier = this.pool(ov.barrier, () => this.staticLine(this.circlePts, { color: 0xffffff, width: 2, opacity: 0.95, dashed: true, dashSize: 0.05, gapSize: 0.035, order: 5 }));
      const fill = this.pool(ov.fill, () => { const m = new THREE.Mesh(geos().disc, new THREE.MeshBasicMaterial({ color: 0xffffff, transparent: true, opacity: 0.1, depthWrite: false })); m.rotation.x = -Math.PI / 2; m.renderOrder = 1; this.scene.add(m); return m; });
      const link = this.pool(ov.link, () => this.staticLine([0, 0, 0, 1, 0, 0], { color: COL.stbd, width: 2, opacity: 0.95, order: 6 }));
      let nb = 0;
      if (sel && sel.ctl && sh.barriers) {
        for (const e of sel.ctl.enc) {
          if (!e.active) continue;
          const tp = pose.get(e.id), tr = sim.robots.find((x) => x.id === e.id);
          if (!tp || !tr) continue;
          const bl = barrier(nb), fl = fill(nb), lk = link(nb);
          bl.visible = fl.visible = lk.visible = true;
          bl.material.color.set(tr.color); bl.position.set(tp.x, Y_LINE + 0.001, -tp.y); bl.scale.setScalar(D);
          fl.material.color.set(tr.color); fl.position.set(tp.x, Y_ZONE - 0.001, -tp.y); fl.scale.setScalar(D);
          const dx = tp.x - cS[0], dy = tp.y - cS[1], dd = Math.hypot(dx, dy);
          lk.position.set(cS[0], Y_PATH, -cS[1]); lk.rotation.y = Math.atan2(dy, dx); lk.scale.set(dd, 1, 1);
          lk.material.color.set(dd - D >= 0 ? COL.stbd : COL.port);
          nb++;
        }
      }
      for (let i = nb; i < ov.barrier.length; i++) ov.barrier[i].visible = ov.fill[i].visible = ov.link[i].visible = false;
      ov.fan.obj.visible = ov.fanChosen.obj.visible = ov.fanNominal.obj.visible = !!(sh.fan && sel);
      ov.sel.visible = !!sp;
      if (sp) { ov.sel.position.set(sp.x, Y_LINE, -sp.y); ov.sel.scale.setScalar(BODY + 0.07 + 0.01 * Math.sin(this.time * 4)); }

      this.updateCamera(sp ? { id: sel.id, ...sp } : null, dt);
      this.renderer.render(this.scene, this.camera);
    }

    placeLabel(v, r, p, act, bind, isSel) {
      const w = this.size.w, h = this.size.h;
      const pos = new THREE.Vector3(p.x, 0.42, -p.y).project(this.camera);
      v.lx = null;
      if (pos.z > 1 || pos.x < -1.2 || pos.x > 1.2 || pos.y < -1.2 || pos.y > 1.2) { v.label.style.visibility = 'hidden'; return; }
      v.label.style.visibility = 'visible';
      let changed = false;
      const spd = p.u.toFixed(2) + ' m/s';
      if (v.cache.spd !== spd) { v.label.querySelector('.sp').textContent = spd; v.cache.spd = spd; changed = true; }
      const st = r.arrived ? 'arrived' : bind ? 'avoiding' : act ? `${act} watched` : '';
      const cls = 'enc ' + (r.arrived ? 'enc-so' : bind ? 'enc-ho on' : act ? 'enc-gw' : '');
      if (v.cache.st !== st + cls) { const e = v.label.querySelector('.enc'); e.textContent = st; e.className = cls; e.hidden = !st; v.cache.st = st + cls; changed = true; }
      if (v.cache.sel !== isSel) { v.label.classList.toggle('own', isSel); v.cache.sel = isSel; changed = true; }
      if (changed || !v.cache.w) { v.cache.w = v.label.offsetWidth || 70; v.cache.h = v.label.offsetHeight || 22; }
      v.lx = ((pos.x + 1) / 2) * w; v.ly = ((1 - pos.y) / 2) * h; v.isSel = isSel;
    }
    layoutLabels() {
      const items = [];
      for (const v of this.vis.values()) if (v.lx != null && !v.label.hidden) items.push(v);
      items.sort((a, b) => (b.isSel - a.isSel) || (b.ly - a.ly));
      const placed = [];
      for (const v of items) {
        const w = v.cache.w, h = v.cache.h;
        const x0 = v.lx - w / 2;
        let y1 = v.ly;
        for (let k = 0; k < 14; k++) {
          const hit = placed.find((q) => x0 < q.x1 && x0 + w > q.x0 && y1 - h < q.y1 && y1 > q.y1 - q.h);
          if (!hit) break;
          y1 = hit.y1 - hit.h - 3;
        }
        placed.push({ x0, x1: x0 + w, y1, h });
        v.label.style.transform = `translate(${x0}px, ${y1 - h}px)`;
      }
    }
  }
  TC.RobotWorld = RobotWorld;
})();
