/* TCCBF Playground — 3D world (three.js r128)
 * Scene units: 1 unit = 10 m. Sim (x east, y north) → three (X = x/10, Z = −y/10), Y up.
 * Ships are drawn with L = 700 m, the same exaggerated length the paper figures use.
 */
(function () {
  'use strict';
  const TC = window.TC;
  const S = 0.1;
  const L = 70, B = 11, FB = 4.2, DR = 1.4;
  const Y_ZONE = 0.3, Y_LINE = 0.8, Y_PATH = 1.1;
  const COL = {
    stbd: 0x2fd47f, port: 0xff5c5c, plan: 0xff7a1a, nominal: 0xe9f0f5, ok: 0x8ff0b9, bad: 0xff6b6b,
    white: 0xffffff,
  };
  const lerp = (a, b, t) => a + (b - a) * t;

  function unitCircle(n) {
    const p = [];
    for (let i = 0; i <= n; i++) { const a = (i / n) * Math.PI * 2; p.push(Math.cos(a), 0, -Math.sin(a)); }
    return p;
  }
  function unitArc(a0, a1, n) {
    const p = [];
    for (let i = 0; i <= n; i++) { const a = a0 + (a1 - a0) * (i / n); p.push(Math.cos(a), 0, -Math.sin(a)); }
    return p;
  }
  function glowTexture() {
    const c = document.createElement('canvas'); c.width = c.height = 64;
    const g = c.getContext('2d');
    const grd = g.createRadialGradient(32, 32, 0, 32, 32, 32);
    grd.addColorStop(0, 'rgba(255,255,255,1)');
    grd.addColorStop(0.2, 'rgba(255,255,255,0.85)');
    grd.addColorStop(0.45, 'rgba(255,255,255,0.25)');
    grd.addColorStop(1, 'rgba(255,255,255,0)');
    g.fillStyle = grd; g.fillRect(0, 0, 64, 64);
    return new THREE.CanvasTexture(c);
  }

  /* ---------- dynamic fat line with preallocated buffers ---------- */
  class DynLine {
    constructor(world, maxPts, opts) {
      const geo = new THREE.LineSegmentsGeometry();
      const nSeg = Math.max(1, maxPts - 1);
      this.maxSeg = nSeg;
      this.pos = new Float32Array(nSeg * 6);
      this.ib = new THREE.InstancedInterleavedBuffer(this.pos, 6, 1);
      this.ib.setUsage(THREE.DynamicDrawUsage);
      geo.setAttribute('instanceStart', new THREE.InterleavedBufferAttribute(this.ib, 3, 0));
      geo.setAttribute('instanceEnd', new THREE.InterleavedBufferAttribute(this.ib, 3, 3));
      if (opts.dashed) {
        this.dist = new Float32Array(nSeg * 2);
        this.db = new THREE.InstancedInterleavedBuffer(this.dist, 2, 1);
        this.db.setUsage(THREE.DynamicDrawUsage);
        geo.setAttribute('instanceDistanceStart', new THREE.InterleavedBufferAttribute(this.db, 1, 0));
        geo.setAttribute('instanceDistanceEnd', new THREE.InterleavedBufferAttribute(this.db, 1, 1));
      }
      if (opts.vertexColors) {
        this.col = new Float32Array(nSeg * 6);
        this.cb = new THREE.InstancedInterleavedBuffer(this.col, 6, 1);
        this.cb.setUsage(THREE.DynamicDrawUsage);
        geo.setAttribute('instanceColorStart', new THREE.InterleavedBufferAttribute(this.cb, 3, 0));
        geo.setAttribute('instanceColorEnd', new THREE.InterleavedBufferAttribute(this.cb, 3, 3));
      }
      geo.instanceCount = 0;
      this.geo = geo;
      this.S = world.S != null ? world.S : S;
      this.fade = opts.fadeTo || [0, 0, 0];
      this.mat = world.lineMat(opts);
      this.obj = new THREE.LineSegments2(geo, this.mat);
      this.obj.frustumCulled = false;
      this.obj.renderOrder = opts.order || 4;
    }
    /* polyline from flat sim coords [x0,y0,x1,y1,...] */
    setPath(flat, h, from, to) {
      const S = this.S;
      from = from || 0; to = to == null ? flat.length / 2 : to;
      const n = Math.min(to - from - 1, this.maxSeg);
      let d = 0, q = 0;
      for (let i = 0; i < n; i++) {
        const a = (from + i) * 2, b = a + 2;
        const ax = flat[a] * S, az = -flat[a + 1] * S, bx = flat[b] * S, bz = -flat[b + 1] * S;
        this.pos[q++] = ax; this.pos[q++] = h; this.pos[q++] = az;
        this.pos[q++] = bx; this.pos[q++] = h; this.pos[q++] = bz;
        if (this.dist) { this.dist[i * 2] = d; d += Math.hypot(bx - ax, bz - az); this.dist[i * 2 + 1] = d; }
      }
      this.geo.instanceCount = Math.max(0, n);
      this.ib.needsUpdate = true;
      if (this.db) this.db.needsUpdate = true;
    }
    /* independent segments; segs = [[flatPts, r, g, b], ...] */
    setSegments(list, h) {
      const S = this.S, F = this.fade;
      let n = 0, q = 0, c = 0;
      for (const it of list) {
        const p = it[0];
        for (let i = 0; i + 3 < p.length && n < this.maxSeg; i += 2, n++) {
          this.pos[q++] = p[i] * S; this.pos[q++] = h; this.pos[q++] = -p[i + 1] * S;
          this.pos[q++] = p[i + 2] * S; this.pos[q++] = h; this.pos[q++] = -p[i + 3] * S;
          if (this.col) {
            const k = 0.75 * i / (p.length - 2), k2 = 0.75 * (i + 2) / (p.length - 2);   // fade towards the tip
            for (let ch = 0; ch < 3; ch++) this.col[c++] = it[1 + ch] + (F[ch] - it[1 + ch]) * k;
            for (let ch = 0; ch < 3; ch++) this.col[c++] = it[1 + ch] + (F[ch] - it[1 + ch]) * k2;
          }
        }
      }
      this.geo.instanceCount = n;
      this.ib.needsUpdate = true;
      if (this.cb) this.cb.needsUpdate = true;
    }
    clear() { this.geo.instanceCount = 0; }
  }

  /* ---------- shaders ---------- */
  const OCEAN_VS = `
    varying vec3 vW;
    void main(){ vec4 w = modelMatrix * vec4(position,1.0); vW = w.xyz; gl_Position = projectionMatrix * viewMatrix * w; }`;
  const OCEAN_FS = `
    uniform float uTime; uniform vec3 uSunDir; uniform vec3 uDeep; uniform vec3 uShallow; uniform vec3 uRefl;
    uniform vec3 uHorizon; uniform vec3 uSun; uniform float uSpec; uniform float uGrid; uniform vec3 uGridCol;
    varying vec3 vW;
    float hash(vec2 p){ return fract(sin(dot(p, vec2(127.1,311.7)))*43758.5453); }
    float noise(vec2 p){ vec2 i=floor(p), f=fract(p); vec2 u=f*f*(3.0-2.0*f);
      return mix(mix(hash(i),hash(i+vec2(1.0,0.0)),u.x), mix(hash(i+vec2(0.0,1.0)),hash(i+vec2(1.0,1.0)),u.x), u.y); }
    vec2 wv(vec2 p, vec2 d, float k, float s, float t, float mpp){
      float att = clamp(1.0 - mpp*k*0.7, 0.0, 1.0);
      float w = sqrt(9.81*k)*1.6;
      return d * (s * cos(dot(d,p)*k + w*t)) * att;
    }
    float grid(vec2 p, float sp, float wpx){
      vec2 q = p/sp; vec2 fw = max(fwidth(q), vec2(1e-6));
      vec2 d = abs(fract(q-0.5)-0.5)/fw;
      float l = min(d.x,d.y);
      float dense = 1.0 - smoothstep(0.05, 0.18, max(fw.x,fw.y));
      return (1.0 - clamp(l/wpx, 0.0, 1.0)) * dense;
    }
    void main(){
      vec2 p = vW.xz*10.0;
      float dist = length(cameraPosition - vW);
      vec3 V = normalize(cameraPosition - vW);
      float mpp = length(fwidth(p));
      vec2 g = wv(p, normalize(vec2(1.0,0.35)), 0.012, 0.075, uTime, mpp)
             + wv(p, normalize(vec2(0.6,-0.8)), 0.021, 0.055, uTime, mpp)
             + wv(p, normalize(vec2(-0.3,1.0)), 0.045, 0.045, uTime, mpp)
             + wv(p, normalize(vec2(0.95,0.15)), 0.09, 0.035, uTime, mpp)
             + wv(p, normalize(vec2(-0.8,-0.5)), 0.17, 0.028, uTime, mpp);
      float att = clamp(1.0 - mpp*0.06, 0.0, 1.0);
      vec2 q = p*0.035 + vec2(uTime*0.06, uTime*0.04);
      float n0 = noise(q);
      g += vec2(noise(q+vec2(0.08,0.0))-n0, noise(q+vec2(0.0,0.08))-n0) * 0.9 * att;
      vec3 N = normalize(vec3(-g.x, 1.0, g.y));
      float cosT = max(dot(N,V), 0.0);
      float F = 0.02 + 0.98*pow(1.0-cosT, 5.0);
      vec3 R = reflect(-V, N);
      vec3 refl = mix(uHorizon, uRefl, clamp(R.y*1.6, 0.0, 1.0));
      float pch = noise(p*0.00045 + 3.1)*0.6 + noise(p*0.0013)*0.4;
      vec3 body = mix(uDeep, uShallow, 0.18 + 0.35*pch + 0.25*clamp(dot(N, normalize(vec3(uSunDir.x,0.4,uSunDir.z))),0.0,1.0));
      vec3 col = mix(body, refl, clamp(F*0.95, 0.0, 1.0));
      float sp = max(dot(R, uSunDir), 0.0);
      col += uSun * (pow(sp, 420.0)*1.6 + pow(sp, 60.0)*0.12) * uSpec;
      if (uGrid > 0.0) {
        float gl = max(grid(p, 1000.0, 0.9)*0.28, grid(p, 5000.0, 1.2)*0.55);
        col = mix(col, uGridCol, gl * uGrid * (1.0 - smoothstep(1500.0, 5000.0, dist)));
      }
      col = mix(col, uHorizon, smoothstep(2500.0, 26000.0, dist));
      gl_FragColor = vec4(col, 1.0);
    }`;
  const SKY_VS = `varying vec3 vDir; void main(){ vDir = position; gl_Position = projectionMatrix * modelViewMatrix * vec4(position,1.0); }`;
  const SKY_FS = `
    uniform vec3 uTop; uniform vec3 uHor; uniform vec3 uSunDir; uniform vec3 uSunCol; uniform float uSunSize;
    varying vec3 vDir;
    void main(){
      vec3 d = normalize(vDir);
      float h = clamp(d.y, 0.0, 1.0);
      vec3 col = mix(uHor, uTop, pow(h, 0.5));
      float s = max(dot(d, uSunDir), 0.0);
      col += uSunCol * (smoothstep(1.0-uSunSize, 1.0-uSunSize*0.6, s) + pow(s, 14.0)*0.22);
      gl_FragColor = vec4(col, 1.0);
    }`;
  const WAKE_VS = `
    attribute float aA; attribute float aS; varying float vA; varying float vS; varying vec2 vP;
    void main(){ vA = aA; vS = aS; vec4 w = modelMatrix*vec4(position,1.0); vP = w.xz; gl_Position = projectionMatrix*viewMatrix*w; }`;
  const WAKE_FS = `
    uniform float uTime; uniform float uNight; varying float vA; varying float vS; varying vec2 vP;
    float hash(vec2 p){ return fract(sin(dot(p, vec2(127.1,311.7)))*43758.5453); }
    float noise(vec2 p){ vec2 i=floor(p), f=fract(p); vec2 u=f*f*(3.0-2.0*f);
      return mix(mix(hash(i),hash(i+vec2(1.0,0.0)),u.x), mix(hash(i+vec2(0.0,1.0)),hash(i+vec2(1.0,1.0)),u.x), u.y); }
    void main(){
      float edge = 1.0 - vS*vS;
      float n = noise(vP*0.35 + uTime*0.15)*0.6 + noise(vP*1.1)*0.4;
      float a = vA * pow(edge, 0.7) * (0.45 + 0.75*n);
      gl_FragColor = vec4(mix(vec3(0.93,0.97,1.0), vec3(0.55,0.68,0.8), uNight), a);
    }`;

  /* Scene palettes. gridA scales the chart grid, stars the star field, lights the Rule 21
     navigation lights (0 day, 1 full night), wake the wake tint toward its night colour. */
  const DAY = {
    top: 0x4f8fc9, hor: 0xd8e8f1, sun: 0xfff1d2, deep: 0x0c4a6d, shallow: 0x1d86a6, refl: 0xb6d6ec,
    horizon: 0xd0e2ed, grid: 0xffffff, hemiSky: 0xe3eef7, hemiGnd: 0x30505e, hemiI: 0.9, keyI: 0.85, key: 0xfff3e2, spec: 1.0, sunSize: 0.0016,
    gridA: 1, stars: 0, lights: 0, wake: 0,
  };
  // moonlit navy sea of the MMMPC playground: deep blue water, slate grid, dark horizon, lit navigation lights
  const CHART = {
    top: 0x050c18, hor: 0x14263f, sun: 0xd6e2f5, deep: 0x071f40, shallow: 0x154a85, refl: 0x1d3e66,
    horizon: 0x0f1e33, grid: 0x94a3b8, hemiSky: 0xbcd2f5, hemiGnd: 0x061220, hemiI: 0.9, keyI: 1.0, key: 0xdfe9ff, spec: 0.35, sunSize: 0.0007,
    gridA: 0.6, stars: 0.35, lights: 0.75, wake: 0.45,
  };
  const NIGHT = {
    top: 0x01050b, hor: 0x0b1828, sun: 0xb8c8de, deep: 0x01070d, shallow: 0x04182a, refl: 0x0d1f33,
    horizon: 0x0a1625, grid: 0x7ea7d1, hemiSky: 0x4b6286, hemiGnd: 0x02060b, hemiI: 0.32, keyI: 0.28, key: 0x9fb4d6, spec: 0.45, sunSize: 0.0009,
    gridA: 1, stars: 0.9, lights: 1, wake: 1,
  };
  const PALETTES = { day: DAY, chart: CHART, night: NIGHT };
  const PAL_COLORS = ['top', 'hor', 'sun', 'deep', 'shallow', 'refl', 'horizon', 'grid', 'hemiSky', 'hemiGnd', 'key'];
  function mixPalette(a, b, t) {
    const out = {};
    for (const k in b) {
      if (PAL_COLORS.includes(k)) out[k] = new THREE.Color(a[k]).lerp(new THREE.Color(b[k]), t);
      else out[k] = lerp(a[k], b[k], t);
    }
    return out;
  }

  /* ---------- ship model ---------- */
  const CONTAINER_COLORS = ['#b4473f', '#2f5f8d', '#d8d3c6', '#5b6c76', '#3f7d55', '#c98a32', '#7b3e63', '#8d949a', '#1f5263', '#a6603a', '#e0e3e6', '#41566e'];
  let sharedGeo = null;
  function shared() {
    if (sharedGeo) return sharedGeo;
    const shape = new THREE.Shape();
    const xb = L / 2 - 0.25 * L;
    shape.moveTo(-L / 2, -B * 0.38);
    shape.quadraticCurveTo(-L / 2, -B / 2, -L / 2 + 2.4, -B / 2);
    shape.lineTo(xb, -B / 2);
    shape.bezierCurveTo(xb + 0.15 * L, -B / 2, L / 2 - 1.2, -B * 0.2, L / 2, 0);
    shape.bezierCurveTo(L / 2 - 1.2, B * 0.2, xb + 0.15 * L, B / 2, xb, B / 2);
    shape.lineTo(-L / 2 + 2.4, B / 2);
    shape.quadraticCurveTo(-L / 2, B / 2, -L / 2, B * 0.38);
    shape.closePath();
    const ex = (depth, y0, sx, sz) => {
      const g = new THREE.ExtrudeGeometry(shape, { depth, bevelEnabled: false, curveSegments: 14 });
      g.rotateX(-Math.PI / 2); g.translate(0, y0, 0); g.scale(sx, 1, sz);
      return g;
    };
    sharedGeo = {
      hull: ex(FB + DR, -DR, 1, 1),
      boot: ex(0.75, -0.2, 1.004, 1.035),
      sheer: ex(0.32, FB - 0.55, 1.003, 1.03),
      box: new THREE.BoxGeometry(1, 1, 1),
      cont: new THREE.BoxGeometry(2.45, 0.98, 1.14),
      cyl: new THREE.CylinderGeometry(1, 1, 1, 10),
      halfW: (x) => (x < xb ? B / 2 : (B / 2) * Math.max(0, 1 - Math.pow((x - xb) / (L / 2 - xb), 1.8))),
    };
    return sharedGeo;
  }

  function buildShip(world, color, seed) {
    const G = shared();
    const group = new THREE.Group();
    const model = new THREE.Group();
    group.add(model);
    const hullMat = new THREE.MeshStandardMaterial({ color, roughness: 0.55, metalness: 0.12 });
    const deckMat = world.mats.deck;
    model.add(new THREE.Mesh(G.hull, [deckMat, hullMat]));
    model.add(new THREE.Mesh(G.boot, world.mats.boot));
    model.add(new THREE.Mesh(G.sheer, world.mats.white));
    const box = (w, h, d, x, y, z, m) => { const o = new THREE.Mesh(G.box, m); o.scale.set(w, h, d); o.position.set(x, y, z); model.add(o); return o; };
    const sx = -L / 2 + 7.6;
    box(5.6, 8.4, B * 0.82, sx, FB + 4.2, 0, world.mats.white);
    box(0.12, 0.75, B * 0.78, sx + 2.83, FB + 6.9, 0, world.mats.glass);
    box(0.12, 0.75, B * 0.78, sx + 2.83, FB + 4.6, 0, world.mats.glass);
    box(4.0, 1.7, B * 1.1, sx + 0.7, FB + 9.25, 0, world.mats.white);
    box(4.05, 0.62, B * 1.11, sx + 0.7, FB + 9.45, 0, world.mats.glass);
    box(4.4, 0.25, B * 1.14, sx + 0.7, FB + 10.2, 0, world.mats.grey);
    const mast = new THREE.Mesh(G.cyl, world.mats.grey); mast.scale.set(0.16, 4.2, 0.16); mast.position.set(sx + 0.3, FB + 12.4, 0); model.add(mast);
    box(0.35, 0.18, 3.4, sx + 0.3, FB + 13.4, 0, world.mats.dark);
    const fun = box(3.0, 4.6, 2.7, sx - 4.4, FB + 7.2, 0, hullMat);
    fun.rotation.z = 0.06;
    box(3.05, 0.6, 2.75, sx - 4.55, FB + 9.75, 0, world.mats.dark);
    const fm = new THREE.Mesh(G.cyl, world.mats.grey); fm.scale.set(0.2, 6.5, 0.2); fm.position.set(L / 2 - 9, FB + 3.2, 0); model.add(fm);
    box(4.5, 1.1, B * 0.5, L / 2 - 6.2, FB + 0.5, 0, deckMat);

    // containers
    let rs = seed * 9301 + 49297;
    const rnd = () => ((rs = (rs * 9301 + 49297) % 233280) / 233280);
    const list = [];
    for (let x = sx + 5.2; x < L / 2 - 10.5; x += 2.72) {
      const hw = Math.min(G.halfW(x - 1.2), G.halfW(x + 1.2)) - 0.5;
      const rows = Math.max(0, Math.floor((2 * hw) / 1.2));
      const base = 2 + Math.floor(rnd() * 3);
      for (let rI = 0; rI < rows; rI++) {
        const z = -((rows - 1) * 1.2) / 2 + rI * 1.2;
        const tiers = Math.max(1, base + (rnd() < 0.3 ? -1 : 0) + (rnd() < 0.15 ? 1 : 0));
        for (let k = 0; k < tiers; k++) list.push([x, FB + 0.5 + k * 1.0, z]);
      }
    }
    const inst = new THREE.InstancedMesh(G.cont, world.mats.cont, list.length);
    const m4 = new THREE.Matrix4(), c = new THREE.Color();
    list.forEach((p, i) => {
      m4.makeTranslation(p[0], p[1], p[2]); inst.setMatrixAt(i, m4);
      c.set(CONTAINER_COLORS[Math.floor(rnd() * CONTAINER_COLORS.length)]); inst.setColorAt(i, c);
    });
    inst.instanceMatrix.needsUpdate = true;
    if (inst.instanceColor) inst.instanceColor.needsUpdate = true;
    model.add(inst);

    // navigation lights (COLREGs Rule 21): masthead, sidelights, sternlight
    const lights = [];
    const light = (hex, x, y, z) => {
      const sp = new THREE.Sprite(new THREE.SpriteMaterial({ map: world.glowTex, color: hex, blending: THREE.AdditiveBlending, depthWrite: false, transparent: true, sizeAttenuation: false }));
      sp.position.set(x, y, z); sp.renderOrder = 9; model.add(sp); lights.push(sp); return sp;
    };
    light(0xffffff, L / 2 - 9, FB + 6.6, 0);
    light(0xffffff, sx + 0.3, FB + 14.6, 0);
    light(0xff3b30, sx + 0.7, FB + 9.6, -B * 0.58);
    light(0x30ff7a, sx + 0.7, FB + 9.6, B * 0.58);
    light(0xffffff, -L / 2 - 0.2, FB + 1.5, 0);
    return { group, model, hullMat, lights };
  }

  /* ---------- World ---------- */
  class World {
    constructor(container, labelLayer) {
      this.container = container; this.labelLayer = labelLayer;
      this.lineMats = [];
      this.vis = new Map();
      this.show = {};
      this.pal = mixPalette(CHART, CHART, 1); this.palFrom = this.pal; this.palTo = CHART; this.palT = 1;
      this.lightsF = CHART.lights;
      this.time = 0;
      this.glowTex = glowTexture();

      const r = (this.renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' }));
      r.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
      r.domElement.className = 'gl';
      container.prepend(r.domElement);
      this.scene = new THREE.Scene();
      this.camera = new THREE.PerspectiveCamera(42, 1, 2, 90000);
      this.camera.position.set(1000, 1200, 1000);
      this.controls = new THREE.OrbitControls(this.camera, r.domElement);
      const ct = this.controls;
      ct.enableDamping = true; ct.dampingFactor = 0.08;
      ct.maxPolarAngle = Math.PI * 0.485; ct.minDistance = 25; ct.maxDistance = 7000;
      ct.screenSpacePanning = false;
      ct.addEventListener('start', () => { this.tween = null; });

      this.mats = {
        deck: new THREE.MeshStandardMaterial({ color: 0x3f4b4f, roughness: 0.9 }),
        boot: new THREE.MeshStandardMaterial({ color: 0x7c1f1f, roughness: 0.7 }),
        white: new THREE.MeshStandardMaterial({ color: 0xf1f1ec, roughness: 0.6 }),
        glass: new THREE.MeshStandardMaterial({ color: 0x14212b, roughness: 0.25, metalness: 0.4 }),
        grey: new THREE.MeshStandardMaterial({ color: 0x9aa3a8, roughness: 0.6 }),
        dark: new THREE.MeshStandardMaterial({ color: 0x1b1f22, roughness: 0.8 }),
        cont: new THREE.MeshStandardMaterial({ color: 0xffffff, roughness: 0.75 }),
      };

      // lights
      this.hemi = new THREE.HemisphereLight(DAY.hemiSky, DAY.hemiGnd, DAY.hemiI);
      this.key = new THREE.DirectionalLight(DAY.key, DAY.keyI);
      this.key.position.set(0.55, 1, 0.75);
      this.scene.add(this.hemi, this.key);
      this.scene.fog = new THREE.Fog(DAY.horizon, 3500, 26000);

      // sky
      this.sunDir = new THREE.Vector3(0.22, 0.3, -1).normalize();
      this.skyU = { uTop: { value: new THREE.Color(DAY.top) }, uHor: { value: new THREE.Color(DAY.hor) }, uSunDir: { value: this.sunDir }, uSunCol: { value: new THREE.Color(DAY.sun) }, uSunSize: { value: DAY.sunSize } };
      this.sky = new THREE.Mesh(new THREE.SphereGeometry(40000, 32, 16), new THREE.ShaderMaterial({ uniforms: this.skyU, vertexShader: SKY_VS, fragmentShader: SKY_FS, side: THREE.BackSide, depthWrite: false, fog: false }));
      this.sky.renderOrder = -10;
      this.scene.add(this.sky);
      // stars
      const sp = [];
      let s = 7;
      const rnd = () => ((s = (s * 16807) % 2147483647) / 2147483647);
      for (let i = 0; i < 1400; i++) {
        const th = rnd() * Math.PI * 2, y = 0.05 + 0.95 * Math.pow(rnd(), 0.8), rr = Math.sqrt(1 - y * y);
        sp.push(Math.cos(th) * rr * 30000, y * 30000, Math.sin(th) * rr * 30000);
      }
      const sg = new THREE.BufferGeometry(); sg.setAttribute('position', new THREE.Float32BufferAttribute(sp, 3));
      this.stars = new THREE.Points(sg, new THREE.PointsMaterial({ color: 0xdfe8ff, size: 1.6, sizeAttenuation: false, transparent: true, opacity: 0, depthWrite: false, fog: false }));
      this.scene.add(this.stars);

      // ocean
      this.oceanU = {
        uTime: { value: 0 }, uSunDir: { value: this.sunDir }, uDeep: { value: new THREE.Color(DAY.deep) }, uShallow: { value: new THREE.Color(DAY.shallow) },
        uRefl: { value: new THREE.Color(DAY.refl) }, uHorizon: { value: new THREE.Color(DAY.horizon) }, uSun: { value: new THREE.Color(DAY.sun) },
        uSpec: { value: 1 }, uGrid: { value: 1 }, uGridCol: { value: new THREE.Color(DAY.grid) },
      };
      const om = new THREE.ShaderMaterial({ uniforms: this.oceanU, vertexShader: OCEAN_VS, fragmentShader: OCEAN_FS, fog: false });
      om.extensions = { derivatives: true };
      this.ocean = new THREE.Mesh(new THREE.PlaneGeometry(1, 1), om);
      this.ocean.rotation.x = -Math.PI / 2; this.ocean.scale.set(80000, 80000, 1);
      this.ocean.renderOrder = -5;
      this.scene.add(this.ocean);

      this.wakeU = { uTime: { value: 0 }, uNight: { value: 0 } };
      this.wakeMat = new THREE.ShaderMaterial({ uniforms: this.wakeU, vertexShader: WAKE_VS, fragmentShader: WAKE_FS, transparent: true, depthWrite: false });

      this.buildOverlays();
      this.raycaster = new THREE.Raycaster();
      this.tween = null; this.camMode = 'overview'; this.home = { cx: 10000, cy: 0, dist: 2000 };
      this.lastOwn = null;
      // drawn hull length relative to the paper figures (700 m); set before ships are created
      this.shipScale = 1;
      this.resize();
      this.ro = new ResizeObserver(() => this.resize());
      this.ro.observe(container);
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

    buildOverlays() {
      const circ = unitCircle(160);
      const ov = (this.ov = {});
      ov.tcS = this.staticLine(circ, { color: COL.stbd, width: 2.6, opacity: 0.95 });
      ov.tcP = this.staticLine(circ, { color: COL.port, width: 1.6, opacity: 0.5, dashed: true, dashSize: 0.06, gapSize: 0.05 });
      ov.tcSpoke = this.staticLine([0, 0, 0, 1, 0, 0], { color: COL.stbd, width: 1.2, opacity: 0.6, dashed: true, dashSize: 0.04, gapSize: 0.04 });
      const dot = new THREE.Mesh(new THREE.CircleGeometry(1, 24), new THREE.MeshBasicMaterial({ color: COL.stbd, transparent: true, opacity: 0.95, depthWrite: false }));
      dot.rotation.x = -Math.PI / 2; dot.renderOrder = 5; this.scene.add(dot); ov.tcDot = dot;
      // encounter range ring with COLREGs bearing sectors (relative to own heading)
      const d = Math.PI / 180;
      ov.ring = new THREE.Group();
      [[-22.5, 22.5, 0xffb347], [22.5, 112.5, COL.port], [112.5, 247.5, 0x8fb3ff], [247.5, 337.5, COL.stbd]].forEach(([a0, a1, c]) => {
        const g = new THREE.LineGeometry(); g.setPositions(unitArc(a0 * d + 0.01, a1 * d - 0.01, 48));
        const l = new THREE.Line2(g, this.lineMat({ color: c, width: 1.6, opacity: 0.55 })); l.frustumCulled = false; l.renderOrder = 4;
        ov.ring.add(l);
      });
      this.scene.add(ov.ring);
      // pools for per-target overlays
      ov.barrier = []; ov.link = []; ov.fill = [];
      this.circlePts = circ;
      // predicted paths
      ov.plan = new DynLine(this, 2000, { color: COL.plan, width: 3.2, opacity: 1, order: 6 });
      ov.nominal = new DynLine(this, 2000, { color: COL.nominal, width: 1.8, opacity: 0.75, dashed: true, dashSize: 14, gapSize: 10, order: 5 });
      ov.fan = new DynLine(this, 41 * 200, { width: 1.4, opacity: 0.6, vertexColors: true, order: 3 });
      ov.fanChosen = new DynLine(this, 220, { color: COL.plan, width: 2.4, opacity: 0.95, order: 6 });
      ov.fanNominal = new DynLine(this, 220, { color: COL.nominal, width: 1.6, opacity: 0.9, dashed: true, dashSize: 6, gapSize: 5, order: 6 });
      [ov.plan, ov.nominal, ov.fan, ov.fanChosen, ov.fanNominal].forEach((l) => this.scene.add(l.obj));
      ov.ticks = new THREE.Points(new THREE.BufferGeometry(), new THREE.PointsMaterial({ color: COL.plan, size: 6, sizeAttenuation: false, depthWrite: false, transparent: true }));
      ov.tickPos = new Float32Array(3 * 64);
      ov.ticks.geometry.setAttribute('position', new THREE.BufferAttribute(ov.tickPos, 3));
      ov.ticks.frustumCulled = false; ov.ticks.renderOrder = 7;
      this.scene.add(ov.ticks);
      ov.cpa = new THREE.Mesh(new THREE.RingGeometry(0.75, 1, 32), new THREE.MeshBasicMaterial({ color: COL.plan, transparent: true, opacity: 0.9, depthWrite: false, side: THREE.DoubleSide }));
      ov.cpa.rotation.x = -Math.PI / 2; ov.cpa.renderOrder = 7; this.scene.add(ov.cpa);
      // ghost for add-ship tool
      ov.ghost = new DynLine(this, 8, { color: 0xffffff, width: 2.4, opacity: 0.95, order: 8 });
      this.scene.add(ov.ghost.obj);
      ov.ghostRing = this.staticLine(circ, { color: 0xffffff, width: 1.5, opacity: 0.8, dashed: true, dashSize: 0.05, gapSize: 0.05, order: 8 });
      ov.ghostRing.visible = false;
      ov.sel = this.staticLine(circ, { color: 0xffffff, width: 2, opacity: 0.9, order: 8 });
      ov.sel.visible = false;
    }

    pool(arr, make) { return (i) => { while (arr.length <= i) arr.push(make()); return arr[i]; }; }

    ensureVis(s) {
      let v = this.vis.get(s.id);
      if (v) return v;
      const m = buildShip(this, new THREE.Color(s.color), s.id * 7 + 3);
      m.group.scale.setScalar(this.shipScale);
      m.lights.forEach((l) => { l.material.opacity = 0.12 + 0.88 * this.lightsF; l.scale.setScalar(0.012 + 0.012 * this.lightsF); });
      this.scene.add(m.group);
      const zone = new THREE.Mesh(new THREE.CircleGeometry(1, 64), new THREE.MeshBasicMaterial({ color: s.color, transparent: true, opacity: 0.13, depthWrite: false }));
      zone.rotation.x = -Math.PI / 2; zone.renderOrder = 1; this.scene.add(zone);
      const zoneRing = this.staticLine(this.circlePts, { color: new THREE.Color(s.color).getHex(), width: 1.4, opacity: 0.7, order: 2 });
      const trail = new DynLine(this, 1200, { color: new THREE.Color(s.color).getHex(), width: 2.2, opacity: 0.9, order: 3 });
      this.scene.add(trail.obj);
      const vec = this.staticLine([0, 0, 0, 1, 0, 0], { color: new THREE.Color(s.color).getHex(), width: 2, opacity: 0.9, order: 4 });
      const pred = new DynLine(this, 2000, { color: new THREE.Color(s.color).getHex(), width: 1.4, opacity: 0.55, dashed: true, dashSize: 10, gapSize: 12, order: 3 });
      this.scene.add(pred.obj);
      // wake ribbon
      const N = 150;
      const wg = new THREE.BufferGeometry();
      const wp = new Float32Array(N * 2 * 3), wa = new Float32Array(N * 2), ws = new Float32Array(N * 2), idx = [];
      for (let i = 0; i < N; i++) { ws[i * 2] = -1; ws[i * 2 + 1] = 1; if (i < N - 1) { const a = i * 2; idx.push(a, a + 1, a + 2, a + 1, a + 3, a + 2); } }
      wg.setAttribute('position', new THREE.BufferAttribute(wp, 3).setUsage(THREE.DynamicDrawUsage));
      wg.setAttribute('aA', new THREE.BufferAttribute(wa, 1).setUsage(THREE.DynamicDrawUsage));
      wg.setAttribute('aS', new THREE.BufferAttribute(ws, 1));
      wg.setIndex(idx);
      const wake = new THREE.Mesh(wg, this.wakeMat);
      wake.frustumCulled = false; wake.renderOrder = 2;
      this.scene.add(wake);
      const label = document.createElement('div');
      label.className = 'tag' + (s.own ? ' own' : '');
      label.innerHTML = '<span class="dot"></span><b></b><span class="sp"></span><span class="enc"></span>';
      label.querySelector('.dot').style.background = s.color;
      label.querySelector('b').textContent = s.own ? 'Own ship' : s.short;
      this.labelLayer.appendChild(label);
      v = { ...m, zone, zoneRing, trail, vec, pred, wake, wp, wa, N, label, cache: {}, phase: s.id * 1.7 };
      this.vis.set(s.id, v);
      return v;
    }

    dropVis(id) {
      const v = this.vis.get(id);
      if (!v) return;
      [v.group, v.zone, v.zoneRing, v.trail.obj, v.vec, v.pred.obj, v.wake].forEach((o) => this.scene.remove(o));
      v.label.remove();
      v.hullMat.dispose(); v.wake.geometry.dispose();
      this.vis.delete(id);
    }

    syncShips(sim) {
      const ids = new Set(sim.ships.map((s) => s.id));
      for (const id of Array.from(this.vis.keys())) if (!ids.has(id)) this.dropVis(id);
      for (const s of sim.ships) this.ensureVis(s);
    }

    resize() {
      const w = this.container.clientWidth || 1, h = this.container.clientHeight || 1;
      this.size = { w, h };
      this.renderer.setSize(w, h, false);
      this.camera.aspect = w / h; this.camera.updateProjectionMatrix();
      for (const m of this.lineMats) m.resolution.set(w, h);
    }

    /* scene palette: 'chart' (default), 'day' or 'night'; changes blend over about 0.7 s */
    setScene(key) {
      const to = PALETTES[key] || CHART;
      if (to === this.palTo) return;
      this.palFrom = this.pal; this.palTo = to; this.palT = 0;
    }
    setNight(on) { this.setScene(on ? 'night' : 'day'); }
    applyPalette(p) {
      this.pal = p;
      this.skyU.uTop.value.copy(p.top); this.skyU.uHor.value.copy(p.hor);
      this.skyU.uSunCol.value.copy(p.sun); this.skyU.uSunSize.value = p.sunSize;
      const o = this.oceanU;
      o.uDeep.value.copy(p.deep); o.uShallow.value.copy(p.shallow); o.uRefl.value.copy(p.refl);
      o.uHorizon.value.copy(p.horizon); o.uSun.value.copy(p.sun); o.uSpec.value = p.spec;
      o.uGridCol.value.copy(p.grid);
      this.scene.fog.color.copy(p.horizon);
      this.hemi.color.copy(p.hemiSky); this.hemi.groundColor.copy(p.hemiGnd); this.hemi.intensity = p.hemiI;
      this.key.color.copy(p.key); this.key.intensity = p.keyI;
      this.stars.material.opacity = p.stars;
      this.wakeU.uNight.value = p.wake;
      const f = (this.lightsF = p.lights);
      for (const v of this.vis.values()) v.lights.forEach((l) => { l.material.opacity = 0.12 + 0.88 * f; l.scale.setScalar(0.012 + 0.012 * f); });
    }

    /* ---------- camera ---------- */
    setHome(view) { this.home = view; }
    setView(mode, instant) {
      this.camMode = mode;
      this.controls.enabled = mode !== 'bridge';
      this.tween = { t: 0, dur: instant ? 0 : 0.9, p0: this.camera.position.clone(), q0: this.controls.target.clone() };
      this.camera.fov = mode === 'bridge' ? 55 : 42; this.camera.updateProjectionMatrix();
    }
    desired(own) {
      const h = this.home;
      const ctr = new THREE.Vector3(h.cx * S, 0, -h.cy * S);
      if (this.camMode === 'overview' || (!own && this.camMode === 'top')) return { p: ctr.clone().add(new THREE.Vector3(0, h.dist * 0.6, h.dist * 0.84)), q: ctr };
      if (!own) return { p: this.camera.position.clone(), q: this.controls.target.clone() };
      const o = new THREE.Vector3(own.x * S, 0, -own.y * S);
      const f = new THREE.Vector3(Math.cos(own.psi), 0, -Math.sin(own.psi));
      if (this.camMode === 'chase') return { p: o.clone().addScaledVector(f, -470).add(new THREE.Vector3(0, 300, 0)), q: o.clone().addScaledVector(f, 150) };
      if (this.camMode === 'top') return { p: o.clone().add(new THREE.Vector3(0, 1050, 1)), q: o.clone() };
      // bridge
      const p = o.clone().addScaledVector(f, -L / 2 + 9.5); p.y = FB + 11.6;
      return { p, q: o.clone().addScaledVector(f, 900).setY(FB + 4) };
    }
    updateCamera(own, dt) {
      const ct = this.controls;
      if (this.tween) {
        const tw = this.tween;
        tw.t = tw.dur ? Math.min(1, tw.t + dt / tw.dur) : 1;
        const e = tw.t < 0.5 ? 4 * tw.t ** 3 : 1 - (-2 * tw.t + 2) ** 3 / 2;
        const d = this.desired(own);
        this.camera.position.lerpVectors(tw.p0, d.p, e);
        ct.target.lerpVectors(tw.q0, d.q, e);
        if (tw.t >= 1) this.tween = null;
      } else if (own && (this.camMode === 'chase' || this.camMode === 'top') && this.lastOwn) {
        const dx = (own.x - this.lastOwn.x) * S, dz = -(own.y - this.lastOwn.y) * S;
        this.camera.position.x += dx; this.camera.position.z += dz; ct.target.x += dx; ct.target.z += dz;
      } else if (own && this.camMode === 'bridge') {
        const d = this.desired(own);
        this.camera.position.copy(d.p); ct.target.copy(d.q);
      }
      this.lastOwn = own ? { x: own.x, y: own.y } : null;
      if (this.camMode === 'bridge') this.camera.lookAt(ct.target);
      else ct.update();
    }

    /* ---------- picking ---------- */
    pickWater(clientX, clientY) {
      const rc = this.renderer.domElement.getBoundingClientRect();
      const ndc = new THREE.Vector2(((clientX - rc.left) / rc.width) * 2 - 1, -((clientY - rc.top) / rc.height) * 2 + 1);
      this.raycaster.setFromCamera(ndc, this.camera);
      const ray = this.raycaster.ray;
      if (Math.abs(ray.direction.y) < 1e-6) return null;
      const t = -ray.origin.y / ray.direction.y;
      if (t < 0) return null;
      const p = ray.origin.clone().addScaledVector(ray.direction, t);
      return { x: p.x / S, y: -p.z / S };
    }
    setGhost(p0, p1, rSafe) {
      const ov = this.ov;
      if (!p0) { ov.ghost.clear(); ov.ghostRing.visible = false; return; }
      const dx = p1.x - p0.x, dy = p1.y - p0.y, len = Math.hypot(dx, dy);
      const ux = len > 1 ? dx / len : 1, uy = len > 1 ? dy / len : 0, l = Math.max(len, 900);
      const tip = [p0.x + ux * l, p0.y + uy * l];
      const back = (a) => [tip[0] - 280 * (ux * Math.cos(a) - uy * Math.sin(a)), tip[1] - 280 * (uy * Math.cos(a) + ux * Math.sin(a))];
      const b1 = back(0.45), b2 = back(-0.45);
      ov.ghost.setSegments([[[p0.x, p0.y, tip[0], tip[1]], 1, 1, 1], [[b1[0], b1[1], tip[0], tip[1], b2[0], b2[1]], 1, 1, 1]], Y_PATH + 0.5);
      ov.ghostRing.visible = true;
      ov.ghostRing.position.set(p0.x * S, Y_LINE, -p0.y * S);
      ov.ghostRing.scale.setScalar(rSafe * S);
    }

    /* ---------- per-frame update ---------- */
    setPrediction(pred, nom, sim) {
      const ov = this.ov, own = sim.own;
      if (!own || !pred) { ov.plan.clear(); ov.nominal.clear(); ov.ticks.geometry.setDrawRange(0, 0); ov.cpa.visible = false; return; }
      const pp = pred.paths.get(own.id);
      ov.plan.setPath(pp, Y_PATH);
      if (nom) ov.nominal.setPath(nom.paths.get(own.id), Y_PATH - 0.15); else ov.nominal.clear();
      // 60 s ticks
      const every = Math.max(1, Math.round(120 / pred.dt));
      let n = 0;
      for (let i = every; i < pp.length / 2 && n < 64; i += every, n++) {
        ov.tickPos[n * 3] = pp[i * 2] * S; ov.tickPos[n * 3 + 1] = Y_PATH + 0.2; ov.tickPos[n * 3 + 2] = -pp[i * 2 + 1] * S;
      }
      ov.ticks.geometry.attributes.position.needsUpdate = true;
      ov.ticks.geometry.setDrawRange(0, n);
      // predicted closest approach on the plan
      this.cpaOk = isFinite(pred.minSep);
      if (this.cpaOk) {
        const i = Math.round(pred.minSepT / pred.dt);
        ov.cpa.position.set(pp[i * 2] * S, Y_PATH + 0.1, -pp[i * 2 + 1] * S);
        ov.cpa.scale.setScalar(22);
      }
      for (const s of sim.ships) {
        const v = this.vis.get(s.id);
        if (!v || s.own) continue;
        const p = pred.paths.get(s.id);
        if (p) v.pred.setPath(p, Y_LINE); else v.pred.clear();
      }
    }

    setFan(fan) {
      const ov = this.ov;
      if (!fan) { ov.fan.clear(); ov.fanChosen.clear(); ov.fanNominal.clear(); return; }
      const ok = new THREE.Color(COL.ok), bad = new THREE.Color(COL.bad), neutral = new THREE.Color(0xc8dbe8);
      const list = fan.arcs.map((a) => { const c = fan.nRows === 0 ? neutral : a.ok ? ok : bad; return [a.pts, c.r, c.g, c.b]; });
      ov.fan.setSegments(list, Y_LINE + 0.1);
      ov.fanChosen.setPath(fan.chosen.pts, Y_PATH + 0.3);
      ov.fanNominal.setPath(fan.nominal.pts, Y_PATH + 0.25);
    }

    updateTrails(sim) {
      for (const s of sim.ships) {
        const v = this.vis.get(s.id);
        if (!v) continue;
        const flat = [];
        const tr = s.trail;
        const step = Math.max(1, Math.ceil(tr.length / 1100));
        for (let i = 0; i < tr.length; i += step) flat.push(tr[i][0], tr[i][1]);
        flat.push(s.state[0], s.state[1]);
        v.trail.setPath(flat, Y_LINE - 0.2);
      }
    }

    interp(s, a) {
      const p = s.prev, q = s.state;
      return { x: lerp(p[0], q[0], a), y: lerp(p[1], q[1], a), psi: lerp(p[2], q[2], a), u: lerp(p[3], q[3], a) };
    }

    update(sim, alpha, dt, ui) {
      this.time += dt;
      if (this.palT < 1 || this._palInit !== true) {
        this.palT = Math.min(1, this.palT + dt * 1.4);
        const e = this.palT * this.palT * (3 - 2 * this.palT);
        this.applyPalette(mixPalette(this.palFrom, this.palTo, e));
        this._palInit = true;
      }
      this.oceanU.uTime.value = this.time; this.wakeU.uTime.value = this.time;
      this.oceanU.uGrid.value = this.show.grid ? this.pal.gridA : 0;
      const P = sim.P, sh = this.show;
      const own = sim.own;
      const pose = new Map();
      for (const s of sim.ships) pose.set(s.id, this.interp(s, alpha));
      const op = own ? pose.get(own.id) : null;
      const encById = new Map();
      if (own && own.ctl) for (const e of own.ctl.enc) encById.set(e.id, e);

      for (const s of sim.ships) {
        const v = this.ensureVis(s), p = pose.get(s.id);
        v.group.position.set(p.x * S, 0, -p.y * S);
        v.group.rotation.y = p.psi;
        const heel = THREE.MathUtils.clamp(-s.input[1] * p.u * 0.35, -0.06, 0.06);
        v.model.rotation.x = 0.012 * Math.sin(this.time * 0.55 + v.phase) + heel;
        v.model.rotation.z = 0.008 * Math.sin(this.time * 0.42 + v.phase * 1.3);
        v.model.position.y = 0.25 * Math.sin(this.time * 0.8 + v.phase);
        v.zone.visible = v.zoneRing.visible = !!sh.zones;
        v.zone.position.set(p.x * S, Y_ZONE, -p.y * S); v.zone.scale.setScalar(P.rSafe * S);
        v.zoneRing.position.set(p.x * S, Y_ZONE + 0.05, -p.y * S); v.zoneRing.scale.setScalar(P.rSafe * S);
        const breach = own && s !== own && Math.hypot(p.x - op.x, p.y - op.y) < 2 * P.rSafe;
        v.zone.material.color.set(breach || (s.own && sim.stats.inBreach) ? 0xff3b30 : s.color);
        v.zone.material.opacity = breach ? 0.3 + 0.15 * Math.sin(this.time * 8) : 0.13;
        v.trail.obj.visible = !!sh.trails;
        v.wake.visible = !!sh.wakes;
        if (sh.wakes) this.updateWake(v, s, p, sim.t - 1 + alpha);
        v.vec.visible = !!sh.vectors;
        if (sh.vectors) { v.vec.position.set(p.x * S, Y_PATH, -p.y * S); v.vec.rotation.y = p.psi; v.vec.scale.set(Math.max(p.u, 0.01) * 360 * S, 1, 1); }
        v.pred.obj.visible = !!sh.plan && !s.own;
        // label
        v.label.hidden = !sh.labels || (s.own && this.camMode === 'bridge');
        if (!v.label.hidden) this.placeLabel(v, s, p, encById.get(s.id), sim);
      }

      if (sh.labels) this.layoutLabels();

      // own-ship overlays: turning circles, barrier rings, links, encounter ring
      const ov = this.ov;
      const showTC = !!(own && sh.circles);
      ov.tcS.visible = ov.tcP.visible = ov.tcDot.visible = ov.tcSpoke.visible = showTC;
      if (showTC) {
        const R = (P.kTurn * op.u) / P.rotMax;
        const cS = [op.x + R * Math.cos(op.psi - Math.PI / 2), op.y + R * Math.sin(op.psi - Math.PI / 2)];
        const cP = [op.x + R * Math.cos(op.psi + Math.PI / 2), op.y + R * Math.sin(op.psi + Math.PI / 2)];
        ov.tcS.position.set(cS[0] * S, Y_LINE + 0.1, -cS[1] * S); ov.tcS.scale.setScalar(R * S);
        ov.tcP.position.set(cP[0] * S, Y_LINE, -cP[1] * S); ov.tcP.scale.setScalar(R * S);
        ov.tcDot.position.set(cS[0] * S, Y_LINE + 0.15, -cS[1] * S); ov.tcDot.scale.setScalar(5);
        ov.tcSpoke.position.set(op.x * S, Y_LINE + 0.1, -op.y * S); ov.tcSpoke.rotation.y = op.psi - Math.PI / 2; ov.tcSpoke.scale.set(R * S, 1, 1);
        this._cS = cS; this._R = R;
      }
      let nb = 0;
      const barrier = this.pool(ov.barrier, () => this.staticLine(this.circlePts, { color: 0xffffff, width: 2, opacity: 0.95, dashed: true, dashSize: 0.045, gapSize: 0.03, order: 5 }));
      const fill = this.pool(ov.fill, () => { const m = new THREE.Mesh(new THREE.CircleGeometry(1, 72), new THREE.MeshBasicMaterial({ color: 0xffffff, transparent: true, opacity: 0.08, depthWrite: false })); m.rotation.x = -Math.PI / 2; m.renderOrder = 1; this.scene.add(m); return m; });
      const link = this.pool(ov.link, () => this.staticLine([0, 0, 0, 1, 0, 0], { color: COL.stbd, width: 2, opacity: 0.9, order: 6 }));
      if (own && own.ctl && sh.barriers) {
        const R = (P.kTurn * op.u) / P.rotMax, D = 2 * P.rSafe + R;
        const cS = [op.x + R * Math.cos(op.psi - Math.PI / 2), op.y + R * Math.sin(op.psi - Math.PI / 2)];
        for (const e of own.ctl.enc) {
          if (!e.active) continue;
          const tp = pose.get(e.id), ts = sim.ships.find((x) => x.id === e.id);
          if (!tp || !ts) continue;
          const bl = barrier(nb), fl = fill(nb), lk = link(nb);
          bl.visible = fl.visible = lk.visible = true;
          bl.material.color.set(ts.color);
          bl.position.set(tp.x * S, Y_LINE + 0.05, -tp.y * S); bl.scale.setScalar(D * S);
          fl.material.color.set(ts.color); fl.position.set(tp.x * S, Y_ZONE - 0.05, -tp.y * S); fl.scale.setScalar(D * S);
          const dx = tp.x - cS[0], dy = tp.y - cS[1], dd = Math.hypot(dx, dy);
          lk.position.set(cS[0] * S, Y_LINE + 0.2, -cS[1] * S); lk.rotation.y = Math.atan2(dy, dx); lk.scale.set(dd * S, 1, 1);
          lk.material.color.set(dd - D >= 0 ? COL.stbd : COL.port);
          nb++;
        }
      }
      for (let i = nb; i < ov.barrier.length; i++) ov.barrier[i].visible = ov.fill[i].visible = ov.link[i].visible = false;

      ov.ring.visible = !!(own && sh.ring);
      if (ov.ring.visible) { ov.ring.position.set(op.x * S, Y_LINE, -op.y * S); ov.ring.rotation.y = op.psi; ov.ring.scale.setScalar(P.distTh * S); }

      ov.plan.obj.visible = ov.ticks.visible = !!sh.plan;
      ov.cpa.visible = !!(sh.plan && this.cpaOk);
      ov.nominal.obj.visible = !!sh.nominal;
      ov.fan.obj.visible = ov.fanChosen.obj.visible = ov.fanNominal.obj.visible = !!sh.fan;

      // selection ring
      const selP = ui.selected != null ? pose.get(ui.selected) : null;
      ov.sel.visible = !!selP;
      if (selP) { ov.sel.position.set(selP.x * S, Y_LINE + 0.3, -selP.y * S); ov.sel.scale.setScalar(48 + 3 * Math.sin(this.time * 4)); }

      this.ocean.position.x = this.camera.position.x; this.ocean.position.z = this.camera.position.z;
      this.sky.position.copy(this.camera.position);
      this.stars.position.copy(this.camera.position);
      this.updateCamera(op, dt);
      this.renderer.render(this.scene, this.camera);
    }

    updateWake(v, s, p, tNow) {
      const pts = s.wake;
      const out = v.wp, al = v.wa, N = v.N;
      const cosp = Math.cos(p.psi), sinp = Math.sin(p.psi), k = this.shipScale, st = 330 * k;
      // newest first: current stern
      const list = [[p.x - st * cosp, p.y - st * sinp, tNow, cosp, sinp]];
      for (let i = pts.length - 1; i >= 0 && list.length < N; i--) {
        const q = pts[i], nx = i > 0 ? pts[i - 1] : q;
        let tx = q[0] - nx[0], ty = q[1] - nx[1];
        const tl = Math.hypot(tx, ty);
        if (tl > 1e-6) { tx /= tl; ty /= tl; } else { tx = cosp; ty = sinp; }
        list.push([q[0] - st * tx, q[1] - st * ty, q[2], tx, ty]);
      }
      const maxAge = 560;
      for (let i = 0; i < N; i++) {
        const q = list[Math.min(i, list.length - 1)];
        const age = Math.max(0, tNow - q[2]);
        const w = (55 + age * 0.32) * k;
        const nx = -q[4], ny = q[3];
        const a = i < list.length ? 0.55 * Math.pow(Math.max(0, 1 - age / maxAge), 1.5) * Math.min(1, s.state[3] / 2) : 0;
        out[i * 6] = (q[0] + nx * w) * S; out[i * 6 + 1] = 0.45; out[i * 6 + 2] = -(q[1] + ny * w) * S;
        out[i * 6 + 3] = (q[0] - nx * w) * S; out[i * 6 + 4] = 0.45; out[i * 6 + 5] = -(q[1] - ny * w) * S;
        al[i * 2] = al[i * 2 + 1] = i === 0 ? a * 0.6 : a;
      }
      v.wake.geometry.attributes.position.needsUpdate = true;
      v.wake.geometry.attributes.aA.needsUpdate = true;
    }

    placeLabel(v, s, p, enc, sim) {
      const w = this.size.w, h = this.size.h;
      const pos = new THREE.Vector3(p.x * S, FB + 18, -p.y * S).project(this.camera);
      const el = v.label;
      v.lx = null;
      if (pos.z > 1 || pos.x < -1.2 || pos.x > 1.2 || pos.y < -1.2 || pos.y > 1.2) { el.style.visibility = 'hidden'; return; }
      el.style.visibility = 'visible';
      const spd = p.u.toFixed(1) + ' m/s';
      let changed = false;
      if (v.cache.spd !== spd) { v.label.querySelector('.sp').textContent = spd; v.cache.spd = spd; changed = true; }
      let encTxt = '', encCls = '';
      if (enc && enc.cls > 0) { const E = TC.ENC[enc.cls]; encTxt = E.label + (E.role ? ' · ' + E.role : ''); encCls = 'enc enc-' + E.key + (enc.active ? ' on' : ''); }
      if (v.cache.enc !== encTxt + encCls) {
        const e = v.label.querySelector('.enc');
        e.textContent = encTxt; e.className = encCls || 'enc'; e.hidden = !encTxt;
        v.cache.enc = encTxt + encCls; changed = true;
      }
      if (changed || !v.cache.w) { v.cache.w = el.offsetWidth || 80; v.cache.h = el.offsetHeight || 24; }
      v.lx = ((pos.x + 1) / 2) * w; v.ly = ((1 - pos.y) / 2) * h; v.own = s.own;
    }

    /* push overlapping labels upwards, own ship first, then nearest (lowest on screen) */
    layoutLabels() {
      const items = [];
      for (const v of this.vis.values()) if (v.lx != null && !v.label.hidden) items.push(v);
      items.sort((a, b) => (b.own - a.own) || (b.ly - a.ly));
      const placed = [];
      for (const v of items) {
        const w = v.cache.w, h = v.cache.h;
        let x0 = v.lx - w / 2, y1 = v.ly;
        for (let k = 0; k < 12; k++) {
          const hit = placed.find((q) => x0 < q.x1 && x0 + w > q.x0 && y1 - h < q.y1 && y1 > q.y1 - q.h);
          if (!hit) break;
          y1 = hit.y1 - hit.h - 3;
        }
        placed.push({ x0, x1: x0 + w, y1, h });
        v.label.style.transform = `translate(${x0}px, ${y1 - h}px)`;
      }
    }
  }

  TC.World = World;
  TC.DynLine = DynLine;
  TC.unitCircle = unitCircle;
  TC.glowTexture = glowTexture;
})();
