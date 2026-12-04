/* TCCBF Playground — simulation core
 * Port of big_Ship.m (LOS-PD guidance, COLREGs classification, turning-circle CBF QP)
 * and the 7-ship scenario of bigship_MAIN_multi_colav_only_own_control_CBF.m.
 * Units: metres, seconds, radians. Frame: x east, y north, heading psi counter-clockwise from +x.
 */
(function () {
  'use strict';
  const TC = (window.TC = window.TC || {});
  const PI = Math.PI, TAU = 2 * Math.PI;
  const cos = Math.cos, sin = Math.sin, hypot = Math.hypot;
  const to2Pi = (a) => { a %= TAU; return a < 0 ? a + TAU : a; };
  const wrapPi = (a) => Math.atan2(Math.sin(a), Math.cos(a));
  const clamp = (v, lo, hi) => (v < lo ? lo : v > hi ? hi : v);
  TC.to2Pi = to2Pi; TC.wrapPi = wrapPi; TC.clamp = clamp;

  /* linspecer(7) from the MATLAB code (set1JL, brightened 0.9) so ships match the paper figures */
  TC.PAPER_COLORS = ['#e73133', '#4b8bbf', '#5fb75c', '#ff8c1a', '#ddcf6e', '#af673e', '#f88ec5'];
  TC.EXTRA_COLORS = ['#9b6fd1', '#36b3b9', '#c9d3db', '#d65c96', '#7d9a3d', '#e0a14b', '#5a78c7', '#b8875a'];

  /* Encounter codes exactly as get_COLREGs(): 0 none, 1 head-on, 2 overtaking,
     3 crossing with target on starboard (give-way), 4 crossing with target on port (stand-on), 5 overtaken */
  TC.ENC = [
    { key: 'none', label: 'No risk', role: '', give: false },
    { key: 'ho', label: 'Head-on', role: 'give-way', give: true },
    { key: 'ot', label: 'Overtaking', role: 'give-way', give: true },
    { key: 'gw', label: 'Crossing', role: 'give-way', give: true },
    { key: 'so', label: 'Crossing', role: 'stand-on', give: false },
    { key: 'on', label: 'Overtaken', role: 'stand-on', give: false },
  ];

  /* Parameters of big_Ship.m (defaults reproduce the paper code) */
  TC.defaults = () => ({
    dt: 1,
    accMax: 0.05, rotMax: 0.05,
    los: 2000, kpPsi: 0.01, kpU: 0.01,
    gamma: 0.03, rSafe: 500, kTurn: 10,
    wA: 10, wR: 1, wDA: 100, wDR: 10, wS: 1000,
    dcpaTh: 1500, tcpaTh: 1000, distTh: 5000,
    filter: true,       // TCCBF safety filter on/off
    exactRdot: false,   // paper code omits k in dR/du; true applies the exact chain rule
    absBearing: true,   // paper code uses the absolute bearing (exact only while own heading ~ 0)
    latch: false,       // keep a give-way label while the risk persists (not in the paper code)
  });

  /* ---------- Small dense QP ----------
     min ½ xᵀ diag(hd) x + fᵀ x   s.t.  G x ≤ g        (n ≤ 3)
     Exact active-set enumeration: a strictly convex QP in n variables has an
     optimum with at most n linearly independent active rows, so checking KKT
     on every subset of size ≤ n finds the global optimum. Rows are normalised. */
  function qpSolve(hd, f, G, g) {
    const n = hd.length, m = g.length;
    const Gn = new Array(m), gn = new Float64Array(m), viol = new Float64Array(m);
    const x0 = new Float64Array(n);
    for (let j = 0; j < n; j++) x0[j] = -f[j] / hd[j];
    let feasible0 = true;
    for (let i = 0; i < m; i++) {
      const row = G[i];
      let s = 0;
      for (let j = 0; j < n; j++) s += row[j] * row[j];
      s = Math.sqrt(s) || 1;
      const r = new Float64Array(n);
      let v = 0;
      for (let j = 0; j < n; j++) { r[j] = row[j] / s; v += r[j] * x0[j]; }
      Gn[i] = r; gn[i] = g[i] / s; viol[i] = v - gn[i];
      if (viol[i] > 1e-10 * (1 + Math.abs(gn[i]))) feasible0 = false;
    }
    if (feasible0) return { x: Array.from(x0), act: [], lam: [], ok: true };

    const order = Array.from({ length: m }, (_, i) => i).sort((a, b) => viol[b] - viol[a]);
    const K = (i, j) => { let s = 0; const a = Gn[i], b = Gn[j]; for (let q = 0; q < n; q++) s += a[q] * b[q] / hd[q]; return s; };
    const x = new Float64Array(n);
    const check = (W, lam) => {
      for (let q = 0; q < n; q++) {
        let s = 0;
        for (let p = 0; p < W.length; p++) s += lam[p] * Gn[W[p]][q];
        x[q] = x0[q] - s / hd[q];
      }
      for (let i = 0; i < m; i++) {
        let v = -gn[i], sc = 1 + Math.abs(gn[i]);
        for (let q = 0; q < n; q++) { v += Gn[i][q] * x[q]; sc += Math.abs(Gn[i][q] * x[q]); }
        if (v > 1e-9 * sc) return false;
      }
      return true;
    };
    const done = (W, lam) => ({ x: Array.from(x), act: W.slice(), lam: lam.slice(), ok: true });
    const LT = -1e-12;
    for (let a = 0; a < m; a++) {
      const i = order[a], M = K(i, i);
      if (M < 1e-14) continue;
      const l = viol[i] / M;
      if (l < LT) continue;
      if (check([i], [l])) return done([i], [l]);
    }
    if (n >= 2) for (let a = 0; a < m; a++) for (let b = a + 1; b < m; b++) {
      const i = order[a], j = order[b];
      const m00 = K(i, i), m11 = K(j, j), m01 = K(i, j);
      const det = m00 * m11 - m01 * m01;
      if (det < 1e-12 * m00 * m11) continue;
      const l0 = (viol[i] * m11 - viol[j] * m01) / det;
      const l1 = (viol[j] * m00 - viol[i] * m01) / det;
      if (l0 < LT || l1 < LT) continue;
      if (check([i, j], [l0, l1])) return done([i, j], [l0, l1]);
    }
    /* Three active rows (n = 3): the dual Gram matrix squares the conditioning (a barrier row
       with its −1 slack column is nearly parallel to the a/r bound rows), so solve the primal
       square system G_W x = g_W directly, then the multipliers from G_Wᵀ λ = −(H x + f). */
    if (n === 3) for (let a = 0; a < m; a++) for (let b = a + 1; b < m; b++) for (let c = b + 1; c < m; c++) {
      const W = [order[a], order[b], order[c]];
      const A = W.map((i) => Array.from(Gn[i]));
      if (Math.abs(det3(A)) < 1e-13) continue;
      const xs = solve3(A, W.map((i) => gn[i]));
      if (!xs) continue;
      const grad = [hd[0] * xs[0] + f[0], hd[1] * xs[1] + f[1], hd[2] * xs[2] + f[2]];
      const lam = solve3([[A[0][0], A[1][0], A[2][0]], [A[0][1], A[1][1], A[2][1]], [A[0][2], A[1][2], A[2][2]]], grad.map((v) => -v));
      if (!lam) continue;
      const lmax = Math.max(1, Math.abs(lam[0]), Math.abs(lam[1]), Math.abs(lam[2]));
      if (lam[0] < -1e-9 * lmax || lam[1] < -1e-9 * lmax || lam[2] < -1e-9 * lmax) continue;
      let ok = true;
      for (let i = 0; i < m && ok; i++) {
        let v = -gn[i], sc = 1 + Math.abs(gn[i]);
        for (let q = 0; q < 3; q++) { v += Gn[i][q] * xs[q]; sc += Math.abs(Gn[i][q] * xs[q]); }
        if (v > 1e-9 * sc) ok = false;
      }
      if (ok) return { x: xs, act: W, lam, ok: true };
    }
    return { x: Array.from(x0), act: [], lam: [], ok: false };
  }
  function det3(M) {
    return M[0][0] * (M[1][1] * M[2][2] - M[1][2] * M[2][1]) - M[0][1] * (M[1][0] * M[2][2] - M[1][2] * M[2][0]) + M[0][2] * (M[1][0] * M[2][1] - M[1][1] * M[2][0]);
  }
  /* 3×3 Gaussian elimination with partial pivoting */
  function solve3(A0, b0) {
    const A = A0.map((r) => r.slice()), b = b0.slice();
    for (let c = 0; c < 3; c++) {
      let p = c;
      for (let r = c + 1; r < 3; r++) if (Math.abs(A[r][c]) > Math.abs(A[p][c])) p = r;
      if (Math.abs(A[p][c]) < 1e-300) return null;
      if (p !== c) { [A[p], A[c]] = [A[c], A[p]]; [b[p], b[c]] = [b[c], b[p]]; }
      for (let r = c + 1; r < 3; r++) {
        const f = A[r][c] / A[c][c];
        for (let k = c; k < 3; k++) A[r][k] -= f * A[c][k];
        b[r] -= f * b[c];
      }
    }
    const x = [0, 0, 0];
    for (let r = 2; r >= 0; r--) {
      let s = b[r];
      for (let k = r + 1; k < 3; k++) s -= A[r][k] * x[k];
      x[r] = s / A[r][r];
    }
    return x.every(isFinite) ? x : null;
  }
  TC.qpSolve = qpSolve;

  /* ---------- Ship ---------- */
  class Ship {
    constructor(def, id) {
      this.id = id;
      this.def = def;
      this.name = def.name; this.short = def.short || def.name; this.color = def.color; this.own = !!def.own;
      this.wp = [def.wp[0].slice(), def.wp[1].slice()];
      this.vd = def.vd;
      const psi = Math.atan2(this.wp[1][1] - this.wp[0][1], this.wp[1][0] - this.wp[0][0]);
      this.state = [this.wp[0][0], this.wp[0][1], psi, def.vd];   // x, y, psi, u
      this.prev = this.state.slice();
      this.input = [0, 0];       // a, r applied next step
      this.preInput = [0, 0];    // previously applied input (Δu smoothing in the QP)
      this.pdInput = [0, 0];
      this.applied = [0, 0]; this.appliedPd = [0, 0];
      this.prevErr = [0, 0];
      this.ctl = null;
      this.trail = [[this.state[0], this.state[1]]];
      this.wake = [];
    }
  }
  TC.Ship = Ship;

  /* pd_controller(): LOS guidance on the waypoint line + P control of heading and speed */
  function losPd(s, P) {
    const x1 = s.wp[0][0], y1 = s.wp[0][1], x2 = s.wp[1][0], y2 = s.wp[1][1];
    const L = hypot(x2 - x1, y2 - y1) || 1, ex = (x2 - x1) / L, ey = (y2 - y1) / L;
    const x = s.state[0], y = s.state[1], psi = s.state[2], u = s.state[3];
    const proj = (x - x1) * ex + (y - y1) * ey;
    const xp = x1 + proj * ex, yp = y1 + proj * ey;
    const cte = -(x - x1) * ey + (y - y1) * ex;            // signed, + = left of the track
    const psiD = Math.atan2(yp + ey * P.los - y, xp + ex * P.los - x);
    const ePsi = wrapPi(psiD - psi);
    const eU = s.vd - u;
    s.prevErr = [eU, ePsi];
    return { acc: P.kpU * eU, rot: P.kpPsi * ePsi, psiD, cte, xp, yp };
  }

  /* get_COLREGs() for one target + TCPA/DCPA risk filter */
  function classify(o, t, P) {
    const xo = o.state[0], yo = o.state[1], po = o.state[2], Vo = o.state[3];
    const xt = t.state[0], yt = t.state[1], pt = t.state[2], Vt = t.state[3];
    const dx = xt - xo, dy = yt - yo;
    const psiOT = to2Pi(pt - po);
    const betaAbs = to2Pi(Math.atan2(dy, dx));
    // The MATLAB code compares the absolute bearing with sectors meant for the relative one;
    // that only holds for the east-heading own ship, so traffic ships always use the relative bearing.
    const beta = P.absBearing && o.own ? betaAbs : to2Pi(betaAbs - po);
    let cls;
    if (psiOT >= 7 * PI / 8 && psiOT < 9 * PI / 8) cls = 1;
    else if (psiOT >= 9 * PI / 8 && psiOT < 13 * PI / 8) cls = 4;
    else if (psiOT >= 3 * PI / 8 && psiOT < 7 * PI / 8) cls = 3;
    else {
      const betaTO = to2Pi(PI + beta - psiOT);
      if (beta >= 5 * PI / 8 && beta < 11 * PI / 8) cls = 5;
      else if (betaTO >= 5 * PI / 8 && betaTO < 11 * PI / 8) cls = 2;
      else if (beta < PI) cls = 4;
      else cls = 3;
    }
    const geom = cls;
    const du = Vt * cos(pt) - Vo * cos(po), dv = Vt * sin(pt) - Vo * sin(po);
    const vv = du * du + dv * dv, dist = hypot(dx, dy);
    let tcpa, dcpa, lat;
    if (vv < 1e-12) { tcpa = Infinity; dcpa = dist; lat = cos(po) * dy - sin(po) * dx; }
    else {
      tcpa = -(du * dx + dv * dy) / vv;
      const cx = dx + du * tcpa, cy = dy + dv * tcpa;
      dcpa = hypot(cx, cy);
      lat = cos(po) * cy - sin(po) * cx;   // where the target is at the CPA, across the own heading: + = to port
    }
    // astern: for a crossing target (tracks at least 22.5° apart), how far past the crossing point of the two
    // tracks the own ship is when the target gets there: > 0 = it passes (or passed) astern, < 0 = ahead.
    // Own ship at a, target at b seconds: p + vo·a = q + vt·b.
    let astern = NaN;
    const sx = Math.sin(pt - po);
    if (Math.abs(sx) >= Math.sin(PI / 8) && Vt > 1e-6 && Vo > 1e-6) {
      const vox = Vo * cos(po), voy = Vo * sin(po), vtx = Vt * cos(pt), vty = Vt * sin(pt), det = vtx * voy - vox * vty;
      astern = Vo * ((vox * dy - voy * dx) - (vtx * dy - vty * dx)) / det;
    }
    if (tcpa < 0) cls = 0;
    else if (!((tcpa < P.tcpaTh && dcpa < P.dcpaTh) || dist < P.distTh)) cls = 0;
    const phi = wrapPi(Math.atan2(dy, dx) - po);
    return { cls, geom, tcpa, dcpa, lat, astern, dist, phi, ahead: Math.abs(phi) <= PI / 2 };
  }
  TC.classify = classify;

  /* Turning-circle barrier for one target (cbf(), left_right = 1 → starboard circle, side = +1)
     c = p + R·[cos(ψ∓π/2), sin(ψ∓π/2)],  R = k·u/r_max,  h = ‖c − p_t‖² − (2 r_s + R)²
     Constraint row:  −A_a a − A_r r − s ≤ b   ⇔   ḣ + γ h ≥ −s */
  function tcRow(o, t, P, side) {
    const x = o.state[0], y = o.state[1], psi = o.state[2], u = o.state[3];
    const tx = t.state[0], ty = t.state[1], tpsi = t.state[2], tu = t.state[3];
    const th = psi - side * PI / 2;
    const ex = cos(th), ey = sin(th);
    const R = (P.rMin || 0) + P.kTurn * u / P.rotMax;   // rMin = 0 in the paper code
    const cx = x + R * ex, cy = y + R * ey;
    const dx = cx - tx, dy = cy - ty;
    const D = 2 * P.rSafe + R;
    const h = dx * dx + dy * dy - D * D;
    const kk = P.exactRdot ? P.kTurn : 1;
    const Aa = kk * (2 * dx * ex + 2 * dy * ey - 2 * D) / P.rotMax;
    const Ar = 2 * dx * (-R * sin(th)) + 2 * dy * (R * cos(th));
    const b = 2 * dx * (u * cos(psi) - tu * cos(tpsi)) + 2 * dy * (u * sin(psi) - tu * sin(tpsi)) + P.gamma * h;
    return { h, Aa, Ar, b, cx, cy, R, D, clr: hypot(dx, dy) - D };
  }
  TC.tcRow = tcRow;

  /* One controller update for ship s against the other ships (cbf()) */
  function control(s, others, P, filterOn, lite) {
    const t0 = lite ? 0 : performance.now();
    const pd = (s.nominal || losPd)(s, P);
    s.pdInput = [pd.acc, pd.rot];
    const enc = lite ? null : [];
    const G = [], g = [];
    // 'cpa' keeps each target's side from the last update (s.cpaSide, replaced, never changed in place, so
    // rollout copies can share it) and switches once the CPA lies P.cpaHold (default 0.2 rSafe = 100 m) on
    // the other side. In the lab-day traffic, 100 m stopped the sides flickering on near-collision courses
    // with the fewest zone overlaps; 0.4 rSafe or more, or never switching, held on to a side the traffic
    // had made wrong and let the zones overlap more and deeper
    const cpa = P.sideRule === 'cpa', prevSide = cpa ? s.cpaSide : null, nextSide = cpa ? new Map() : null;
    const hold = P.cpaHold == null ? 0.2 * P.rSafe : P.cpaHold;
    for (let i = 0; i < others.length; i++) {
      const t = others[i];
      const c = classify(s, t, P);
      if (P.latch) {
        if (!s.latch) s.latch = new Map();
        if (c.cls === 0) s.latch.delete(t.id);
        else if (c.cls <= 3) s.latch.set(t.id, c.cls);
        else if (s.latch.has(t.id)) { c.cls = s.latch.get(t.id); c.latched = true; }
      }
      // 'colregs' (paper): starboard circle only for give-way encounters; 'all': for every risky neighbour;
      // 'cpa': every risky neighbour, on the side it already passes at the CPA: a target that will pass to
      // port is avoided to starboard (starboard circle, side 1), one passing to starboard to port (side −1)
      let side;
      // 'cpa' also ignores a ship that crosses the own track astern of it (see classify: astern), unless it
      // comes closer than P.cpaAsternDcpa (default 1200 m with rSafe 500: the two zones keep 200 m apart).
      // Ignoring every ship that passes astern let some cross a few tens of metres behind the stern.
      const behind = cpa && c.astern > 0 && c.dcpa >= (P.cpaAsternDcpa == null ? 2.4 * P.rSafe : P.cpaAsternDcpa);
      if (cpa) {
        const prev = prevSide ? prevSide.get(t.id) : 0;
        side = c.cls === 0 || behind ? 0 : prev && c.lat * prev > -hold ? prev : c.lat >= 0 ? 1 : -1;
        if (side) nextSide.set(t.id, side);
      } else side = (P.sideRule === 'all' ? c.cls > 0 : c.cls === 1 || c.cls === 2 || c.cls === 3) ? 1 : 0;
      const active = side !== 0 && (c.ahead || P.aheadOnly === false);   // paper: targets forward of the beam only
      let row = null;
      if (active || !lite) row = tcRow(s, t, P, side || 1);
      if (active) { G.push([-row.Aa, -row.Ar, -1]); g.push(row.b); }
      if (!lite) enc.push({ id: t.id, cls: c.cls, geom: c.geom, latched: !!c.latched, tcpa: c.tcpa, dcpa: c.dcpa, lat: c.lat, astern: c.astern, behind, dist: c.dist, phi: c.phi, ahead: c.ahead, side, active, row });
    }
    if (cpa) s.cpaSide = nextSide;
    const nCbf = g.length;
    G.push([1, 0, 0], [0, 1, 0], [-1, 0, 0], [0, -1, 0], [0, 0, -1]);
    g.push(P.accMax, P.rotMax, P.accMax, P.rotMax, 0);
    const hd = [2 * (P.wA + P.wDA), 2 * (P.wR + P.wDR), 2 * P.wS];
    const f = [-2 * (P.wA * pd.acc + P.wDA * s.preInput[0]), -2 * (P.wR * pd.rot + P.wDR * s.preInput[1]), 0];
    const pdClamped = [clamp(pd.acc, -P.accMax, P.accMax), clamp(pd.rot, -P.rotMax, P.rotMax)];
    let sol = null;
    if (filterOn || !lite) sol = qpSolve(hd, f, G, g);
    if (filterOn) s.input = sol.ok ? [sol.x[0], sol.x[1]] : pdClamped;
    else s.input = pdClamped;
    if (!lite) {
      const ms = performance.now() - t0;
      const actCbf = sol ? sol.act.filter((i) => i < nCbf).length : 0;
      s.ctl = { pd, enc, sol, nCbf, actCbf, slack: sol ? Math.max(0, sol.x[2]) : 0, ms, filterOn, hd, f, x0: [-f[0] / hd[0], -f[1] / hd[1]] };
    }
    return s.input;
  }
  TC.control = control;

  function integrate(s, dt) {
    const x = s.state[0], y = s.state[1], psi = s.state[2], u = s.state[3];
    const a = s.input[0], r = s.input[1];
    s.prev = s.state;
    s.state = [x + u * cos(psi) * dt, y + u * sin(psi) * dt, psi + r * dt, u + a * dt];
    s.applied = s.input.slice(); s.appliedPd = s.pdInput.slice();
    s.preInput = s.input.slice();
  }

  /* ---------- Simulation ---------- */
  class Sim {
    constructor(P) { this.P = P; this.load([], {}); }

    load(defs, opts) {
      this.ships = []; this.pending = []; this.nextId = 1;
      this.t = 0; this.k = 0;
      this.tf = opts.tf == null ? Infinity : opts.tf;
      this.reciprocal = !!opts.reciprocal;
      this.log = { t: [], u: [], a: [], r: [], aPd: [], rPd: [], slack: [], sep: [], cte: [], act: [] };
      this.stats = { minSep: Infinity, minSepT: 0, breaches: 0, inBreach: false, maxCte: 0, qpMs: 0, qpN: 0, qpMax: 0, qpFail: 0 };
      for (const d of defs) {
        if (d.spawnT > 0) this.pending.push(d);
        else this.spawn(d);
      }
      this.pending.sort((a, b) => a.spawnT - b.spawnT);
      this.updateControls();
      this.record();
    }

    spawn(def) {
      const s = new Ship(def, def.uid || this.nextId++);
      if (def.uid) this.nextId = Math.max(this.nextId, def.uid + 1);
      this.ships.push(s);
      return s;
    }

    remove(id) { this.ships = this.ships.filter((s) => s.id !== id || s.own); }
    get own() { return this.ships.find((s) => s.own); }
    isControlled(s) { return s.own || this.reciprocal; }

    updateControls() {
      for (const s of this.ships) {
        if (this.isControlled(s)) {
          const others = this.ships.filter((o) => o !== s);
          control(s, others, this.P, this.P.filter, false);
          if (s.own) {
            const st = this.stats;
            st.qpMs += s.ctl.ms; st.qpN++; st.qpMax = Math.max(st.qpMax, s.ctl.ms);
            if (s.ctl.sol && !s.ctl.sol.ok) st.qpFail++;
          }
        } else {
          s.input = [0, 0]; s.pdInput = [0, 0]; s.ctl = null;
          // traffic ships keep a classification for display only
        }
      }
    }

    step() {
      const dt = this.P.dt;
      for (const s of this.ships) integrate(s, dt);
      this.t += dt; this.k++;
      while (this.pending.length && this.pending[0].spawnT <= this.t + 1e-9) this.spawn(this.pending.shift());
      for (const s of this.ships) {
        if (this.k % 10 === 0) s.trail.push([s.state[0], s.state[1]]);
        if (this.k % 4 === 0) { s.wake.push([s.state[0], s.state[1], this.t]); if (s.wake.length > 140) s.wake.shift(); }
      }
      this.record();
      this.updateControls();
    }

    record() {
      const o = this.own, L = this.log;
      if (!o) return;
      L.t.push(this.t); L.u.push(o.state[3]);
      L.a.push(o.applied[0]); L.r.push(o.applied[1]);
      L.aPd.push(o.appliedPd[0]); L.rPd.push(o.appliedPd[1]);
      let sep = Infinity;
      for (const s of this.ships) if (s !== o) sep = Math.min(sep, hypot(s.state[0] - o.state[0], s.state[1] - o.state[1]));
      L.sep.push(sep);
      const ctl = o.ctl;
      L.slack.push(ctl ? ctl.slack : 0);
      const pd = ctl ? ctl.pd : losPd(o, this.P);
      L.cte.push(pd.cte);
      const act = [];
      if (ctl) for (const e of ctl.enc) if (e.active) act.push([e.id, e.row.clr]);
      L.act.push(act);
      const st = this.stats;
      if (sep < st.minSep) { st.minSep = sep; st.minSepT = this.t; }
      const breach = sep < 2 * this.P.rSafe;
      if (breach && !st.inBreach) st.breaches++;
      st.inBreach = breach;
      st.maxCte = Math.max(st.maxCte, Math.abs(pd.cte));
    }
  }
  TC.Sim = Sim;

  /* Closed-loop forward prediction with the same controller (targets: as simulated) */
  TC.rollout = function (sim, horizon, dtR, ownFilter) {
    const P = sim.P;
    const ships = sim.ships.map((s) => ({
      id: s.id, own: s.own, controlled: sim.isControlled(s), wp: s.wp, vd: s.vd,
      state: s.state.slice(), input: s.input.slice(), preInput: s.preInput.slice(), prevErr: s.prevErr.slice(), pdInput: [0, 0],
      latch: s.latch ? new Map(s.latch) : null, cpaSide: s.cpaSide || null,
      nominal: s.nominal, goal: s.goal, vmax: s.vmax, arrived: s.arrived,
    }));
    const own = ships.find((s) => s.own);
    const paths = new Map(ships.map((s) => [s.id, [s.state[0], s.state[1]]]));
    let minSep = Infinity, minSepT = 0;
    const nSteps = Math.ceil(horizon / dtR);
    for (let k = 0; k < nSteps; k++) {
      if (k > 0 || ownFilter !== P.filter) {
        for (const s of ships) {
          if (!s.controlled) { s.input = [0, 0]; continue; }
          const others = ships.filter((o) => o !== s);
          control(s, others, P, s.own ? ownFilter : P.filter, true);
        }
      }
      for (const s of ships) {
        const x = s.state[0], y = s.state[1], psi = s.state[2], u = s.state[3];
        const uMax = s.vmax ? s.vmax * 1.1 : Infinity;
        s.state = [x + u * cos(psi) * dtR, y + u * sin(psi) * dtR, psi + s.input[1] * dtR, Math.min(uMax, Math.max(0, u + s.input[0] * dtR))];
        s.preInput = s.input.slice();
        paths.get(s.id).push(s.state[0], s.state[1]);
      }
      if (own) for (const s of ships) if (s !== own) {
        const d = hypot(s.state[0] - own.state[0], s.state[1] - own.state[1]);
        if (d < minSep) { minSep = d; minSepT = (k + 1) * dtR; }
      }
    }
    return { paths, minSep, minSepT, dt: dtR };
  };

  /* Constant-(a, r) arcs from the own ship, coloured by whether that turn rate satisfies
     every active TCCBF row right now (with zero slack). Visual aid, not part of the controller. */
  TC.fan = function (own, P, nArcs, tMax, dtArc, uMin) {
    dtArc = dtArc || 5; uMin = uMin == null ? 0.3 : uMin;
    if (!own || !own.ctl) return null;
    const rows = own.ctl.enc.filter((e) => e.active).map((e) => ({ id: e.id, row: e.row }));
    const a = own.input[0];
    const admissible = (r) => rows.every((q) => -q.row.Aa * a - q.row.Ar * r <= q.row.b);
    const arc = (r) => {
      let x = own.state[0], y = own.state[1], psi = own.state[2];
      const u = Math.max(own.state[3], uMin);
      const dtA = dtArc, maxTurn = 1.9;
      const T = Math.min(tMax, Math.abs(r) > 1e-9 ? maxTurn / Math.abs(r) : tMax);
      const pts = [x, y];
      for (let t = 0; t < T; t += dtA) {
        x += u * cos(psi) * dtA; y += u * sin(psi) * dtA; psi += r * dtA;
        pts.push(x, y);
      }
      return pts;
    };
    const arcs = [];
    for (let i = 0; i < nArcs; i++) {
      const s = -1 + (2 * i) / (nArcs - 1);
      const r = P.rotMax * Math.sign(s) * s * s;
      arcs.push({ r, ok: admissible(r), pts: arc(r) });
    }
    return {
      arcs,
      chosen: { r: own.input[1], pts: arc(own.input[1]) },
      nominal: { r: own.pdInput[1], pts: arc(clamp(own.pdInput[1], -P.rotMax, P.rotMax)) },
      nRows: rows.length,
    };
  };

  /* ---------- Scenarios ---------- */
  function mulberry32(a) {
    return function () {
      a |= 0; a = (a + 0x6d2b79f5) | 0;
      let t = Math.imul(a ^ (a >>> 15), 1 | a);
      t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }
  const ownDef = (vd) => ({ own: true, name: 'Own ship', short: 'OS', wp: [[0, 0], [20000, 0]], vd });
  const tgt = (name, short, wp, vd) => ({ name, short, wp, vd });

  TC.randomTraffic = function (n, seed) {
    const rnd = mulberry32(seed);
    const ships = [ownDef(5)];
    const kinds = ['ho', 'gw', 'gw', 'ot', 'pass'];
    for (let i = 0; i < n; i++) {
      const tc = 500 + (i + 0.25 + 0.5 * rnd()) * (3000 / n);
      const px = 5 * tc;
      const kind = kinds[Math.floor(rnd() * kinds.length)];
      let hdg, v, py = (rnd() - 0.5) * 500;
      if (kind === 'ho') { hdg = PI + (rnd() - 0.5) * 0.3; v = 2 + 3 * rnd(); }
      else if (kind === 'gw') { hdg = PI / 2 + (rnd() - 0.5) * 1.0; v = 2 + 3 * rnd(); }
      else if (kind === 'ot') { hdg = (rnd() - 0.5) * 0.12; v = 0.8 + 1.4 * rnd(); }
      else { hdg = rnd() * TAU; v = 1.5 + 3 * rnd(); py += (rnd() < 0.5 ? -1 : 1) * (3000 + 2000 * rnd()); }
      const sx = px - v * cos(hdg) * tc, sy = py - v * sin(hdg) * tc;
      ships.push(tgt(`Traffic ship ${i + 1}`, `TS${i + 1}`, [[sx, sy], [sx + 40000 * cos(hdg), sy + 40000 * sin(hdg)]], Math.round(v * 10) / 10));
    }
    return ships;
  };

  TC.SCENARIOS = [
    {
      key: 'paper', label: 'Paper · 7 ships', tf: 4000, reciprocal: false, view: { cx: 10000, cy: 1500, dist: 2050 },
      note: 'The 7-ship scenario of bigship_MAIN_multi_colav_only_own_control_CBF.m: only the own ship is controlled.',
      ships: () => [
        ownDef(5),
        tgt('Traffic ship 1', 'TS1', [[4000, -4500], [6000, 3000]], 4),
        tgt('Traffic ship 2', 'TS2', [[6000, -3500], [8000, 2500]], 2),
        tgt('Traffic ship 3', 'TS3', [[13000, 6000], [12000, 2000]], 4),
        tgt('Traffic ship 4', 'TS4', [[8000, 0], [20000, 0]], 1),
        tgt('Traffic ship 5', 'TS5', [[10000, 11000], [2000, 11000]], 3),
        tgt('Traffic ship 6', 'TS6', [[14000, -4000], [14000, 2000]], 1.5),
      ],
    },
    {
      key: 'head-on', label: 'Head-on', tf: 3200, reciprocal: false, view: { cx: 8500, cy: 0, dist: 1500 },
      note: 'Rule 14: reciprocal courses, the own ship turns to starboard. With the paper classifier, once the own ship has turned about 23° the target is re-labelled a port-side crossing (stand-on) and the barrier is released. Compare with "Hold the give-way role" in Controller.',
      ships: () => [ownDef(5), tgt('Target', 'T1', [[15000, 150], [0, 150]], 4)],
    },
    {
      key: 'crossing', label: 'Crossing · give-way', tf: 3600, reciprocal: false, view: { cx: 9000, cy: -1500, dist: 1500 },
      note: 'Rule 15: target crossing from starboard. The own ship is give-way and turns to starboard, passing astern of the target.',
      ships: () => [ownDef(5), tgt('Target', 'T1', [[9000, -7200], [9000, 9000]], 4)],
    },
    {
      key: 'stand-on', label: 'Crossing · stand-on', tf: 3600, reciprocal: true, view: { cx: 9000, cy: 1500, dist: 1500 },
      note: 'Rule 17: target crossing from port. The own ship stands on; with "all ships run TCCBF" the target gives way to starboard.',
      ships: () => [ownDef(5), tgt('Target', 'T1', [[9000, 7200], [9000, -9000]], 4)],
    },
    {
      key: 'overtaking', label: 'Overtaking', tf: 3200, reciprocal: false, view: { cx: 6500, cy: 0, dist: 1300 },
      note: 'Rule 13: the own ship overtakes a slower vessel and keeps clear on the starboard turning circle.',
      ships: () => [ownDef(5), tgt('Target', 'T1', [[4000, 120], [30000, 120]], 1.5)],
    },
    {
      key: 'random', label: 'Random traffic', tf: 4000, reciprocal: false, random: true, view: { cx: 10000, cy: 0, dist: 2100 },
      note: 'Seeded random traffic on collision courses (head-on, starboard crossings, overtaking) plus passing ships.',
      ships: (n, seed) => TC.randomTraffic(n, seed),
    },
    {
      key: 'sandbox', label: 'Sandbox', tf: Infinity, reciprocal: false, view: { cx: 6000, cy: 0, dist: 1500 },
      note: 'Only the own ship. Use Add ship (click to drop, drag to set heading) to build your own encounter.',
      ships: () => [ownDef(5)],
    },
  ];
})();
