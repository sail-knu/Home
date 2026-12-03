/* TCCBF Multi-Robot — decentralised turning-circle CBF for differential-drive robots.
 * Same unicycle model, barrier and QP as the ship code (core.js): every robot solves its own
 * three-variable QP and treats the other robots as constant-velocity obstacles.
 * Units: metres, seconds, radians. Frame: x east, y north, heading counter-clockwise from +x.
 */
(function () {
  'use strict';
  const TC = window.TC;
  const hypot = Math.hypot, cos = Math.cos, sin = Math.sin, PI = Math.PI;
  const clamp = TC.clamp, wrapPi = TC.wrapPi;
  TC.ROBOT_BODY = 0.17;   // body radius drawn in 3D [m]

  TC.robotDefaults = () => ({
    dt: 0.05,
    accMax: 0.8, rotMax: 2.0, vMax: 0.5,
    los: 0.5, kpPsi: 2.5, kpU: 2.0, kGoal: 0.8, cruise: 0.4,
    gamma: 1.5, rSafe: 0.2, kTurn: 1.0, rMin: 0.15,
    wA: 40, wR: 1, wDA: 40, wDR: 0.2, wS: 10000,
    dcpaTh: 0.8, tcpaTh: 6, distTh: 1.5,
    filter: true, exactRdot: false, absBearing: false, latch: false,
    sideRule: 'all',     // 'colregs' = paper rule (give-way encounters only)
    aheadOnly: true,     // paper: barrier only for neighbours forward of the beam
  });

  const ROBOT_COLORS = TC.PAPER_COLORS.concat(TC.EXTRA_COLORS);
  TC.robotColor = (i) => {
    if (i < ROBOT_COLORS.length) return ROBOT_COLORS[i];
    const h = (i * 137.508) % 360;
    return `hsl(${h.toFixed(0)}, 62%, 58%)`;
  };

  /* Nominal controller: LOS on the start→goal line (as the ship code), speed shaped by goal distance */
  function goalPd(s, P) {
    const x1 = s.wp[0][0], y1 = s.wp[0][1], gx = s.goal[0], gy = s.goal[1];
    const Lr = hypot(gx - x1, gy - y1) || 1e-9, ex = (gx - x1) / Lr, ey = (gy - y1) / Lr;
    const x = s.state[0], y = s.state[1], psi = s.state[2], u = s.state[3];
    const proj = (x - x1) * ex + (y - y1) * ey;
    const cte = -(x - x1) * ey + (y - y1) * ex;
    const la = Math.min(Math.max(proj, 0) + P.los, Lr);
    const lx = x1 + ex * la, ly = y1 + ey * la;
    const dg = hypot(gx - x, gy - y);
    if (s.arrived) { if (dg > 0.25) s.arrived = false; }
    else if (dg < 0.06) s.arrived = true;
    let psiD = psi, ePsi = 0, vd = 0;
    if (!s.arrived) {
      const tx = dg < P.los ? gx : lx, ty = dg < P.los ? gy : ly;
      psiD = Math.atan2(ty - y, tx - x);
      ePsi = wrapPi(psiD - psi);
      // keep a cruise fraction even when facing away: a stopped robot has no turning circle to steer with
      vd = Math.min(s.vmax, P.kGoal * dg) * (P.cruise + (1 - P.cruise) * Math.max(0, cos(ePsi)));
    }
    s.vd = vd;
    s.prevErr = [vd - u, ePsi];
    return { acc: P.kpU * (vd - u), rot: P.kpPsi * ePsi, psiD, cte, xp: lx, yp: ly, dg };
  }
  TC.goalPd = goalPd;

  class Robot {
    constructor(def, id) {
      this.id = id; this.def = def;
      this.name = def.name; this.short = def.short || def.name; this.color = def.color; this.own = false;
      this.wp = [def.start.slice(), def.goal.slice()];
      this.goal = def.goal.slice();
      this.vmax = def.vmax; this.vd = 0;
      const psi = def.psi != null ? def.psi : Math.atan2(def.goal[1] - def.start[1], def.goal[0] - def.start[0]);
      this.state = [def.start[0], def.start[1], psi, 0];
      this.prev = this.state.slice();
      this.input = [0, 0]; this.preInput = [0, 0]; this.pdInput = [0, 0];
      this.applied = [0, 0]; this.appliedPd = [0, 0]; this.prevErr = [0, 0];
      this.ctl = null; this.arrived = false; this.arrivedT = null; this.nominal = goalPd;
      this.trail = [[def.start[0], def.start[1]]];
      this.pathLen = 0;
      this.straight = hypot(def.goal[0] - def.start[0], def.goal[1] - def.start[1]);
      this.log = { t: [], u: [], a: [], r: [], aPd: [], rPd: [], act: [], slack: [], cte: [] };
    }
  }
  TC.Robot = Robot;

  class RobotSim {
    constructor(P) { this.P = P; this.load([], {}); }
    get ships() { return this.robots; }
    get own() { return null; }
    isControlled() { return true; }

    load(defs, opts) {
      this.robots = []; this.pending = []; this.nextId = 1;
      this.t = 0; this.k = 0; this.tf = opts.tf || 60;
      this.team = { t: [], minSep: [], nAct: [], arrived: [] };
      this.stats = { minSep: Infinity, minSepT: 0, overlaps: 0, contacts: 0, inO: new Set(), inC: new Set(), qpMs: 0, qpN: 0, qpMax: 0, qpFail: 0, doneT: null, still: 0, deadlock: false };
      for (const d of defs) (d.spawnT > 0 ? this.pending : []).push(d);
      for (const d of defs) if (!(d.spawnT > 0)) this.spawn(d);
      this.pending.sort((a, b) => a.spawnT - b.spawnT);
      this.updateControls();
      this.record();
    }

    spawn(def) {
      const r = new Robot(def, def.uid || this.nextId++);
      if (def.uid) this.nextId = Math.max(this.nextId, def.uid + 1);
      r.vmax = this.P.vMax;
      const L = r.log;
      for (const t of this.team.t) { L.t.push(t); L.u.push(NaN); L.a.push(NaN); L.r.push(NaN); L.aPd.push(NaN); L.rPd.push(NaN); L.act.push([]); L.slack.push(0); L.cte.push(NaN); }
      this.robots.push(r);
      this.stats.doneT = null;
      return r;
    }
    remove(id) { this.robots = this.robots.filter((r) => r.id !== id); }

    updateControls() {
      const P = this.P, st = this.stats;
      for (const r of this.robots) {
        r.vmax = P.vMax;
        const others = this.robots.filter((o) => o !== r);
        TC.control(r, others, P, P.filter, false);
        st.qpMs += r.ctl.ms; st.qpN++; st.qpMax = Math.max(st.qpMax, r.ctl.ms);
        if (r.ctl.sol && !r.ctl.sol.ok) st.qpFail++;
      }
    }

    step() {
      const P = this.P, dt = P.dt;
      for (const r of this.robots) {
        const x = r.state[0], y = r.state[1], psi = r.state[2], u = r.state[3];
        const a = r.input[0], w = r.input[1];
        r.prev = r.state;
        r.state = [x + u * cos(psi) * dt, y + u * sin(psi) * dt, psi + w * dt, clamp(u + a * dt, 0, r.vmax * 1.1)];
        r.applied = r.input.slice(); r.appliedPd = r.pdInput.slice(); r.preInput = r.input.slice();
        r.pathLen += u * dt;
      }
      this.t += dt; this.k++;
      while (this.pending.length && this.pending[0].spawnT <= this.t + 1e-9) this.spawn(this.pending.shift());
      if (this.k % 3 === 0) for (const r of this.robots) { r.trail.push([r.state[0], r.state[1]]); if (r.trail.length > 6000) r.trail.shift(); }
      this.record();
      this.updateControls();
      for (const r of this.robots) { if (r.arrived && r.arrivedT == null) r.arrivedT = this.t; if (!r.arrived) r.arrivedT = null; }
    }

    record() {
      const P = this.P, st = this.stats, t = this.t, R = this.robots;
      this.team.t.push(t);
      let nAct = 0;
      for (const r of R) {
        const L = r.log;
        L.t.push(t); L.u.push(r.state[3]); L.a.push(r.applied[0]); L.r.push(r.applied[1]);
        L.aPd.push(r.appliedPd[0]); L.rPd.push(r.appliedPd[1]);
        const act = [];
        if (r.ctl) for (const e of r.ctl.enc) if (e.active) act.push([e.id, e.row.clr]);
        nAct += act.length;
        L.act.push(act); L.slack.push(r.ctl ? r.ctl.slack : 0); L.cte.push(r.ctl ? r.ctl.pd.cte : 0);
      }
      let minSep = Infinity;
      const nowO = new Set(), nowC = new Set();
      for (let i = 0; i < R.length; i++) for (let j = i + 1; j < R.length; j++) {
        const d = hypot(R[i].state[0] - R[j].state[0], R[i].state[1] - R[j].state[1]);
        if (d < minSep) minSep = d;
        const key = R[i].id + ':' + R[j].id;
        if (d < 2 * P.rSafe) { nowO.add(key); if (!st.inO.has(key)) st.overlaps++; }
        if (d < 2 * TC.ROBOT_BODY) { nowC.add(key); if (!st.inC.has(key)) st.contacts++; }
      }
      st.inO = nowO; st.inC = nowC;
      if (minSep < st.minSep) { st.minSep = minSep; st.minSepT = t; }
      const arrived = R.filter((r) => r.arrived).length;
      this.team.minSep.push(isFinite(minSep) ? minSep : NaN); this.team.nAct.push(nAct); this.team.arrived.push(arrived);
      if (R.length && arrived === R.length) { if (st.doneT == null) st.doneT = t; } else st.doneT = null;
      const moving = R.some((r) => !r.arrived && (r.state[3] > 0.02 || Math.abs(r.input[1]) > 0.05));
      st.still = moving || arrived === R.length ? 0 : st.still + P.dt;
      st.deadlock = st.still > 3;
    }

    pairOverlaps() { return this.stats.inO; }
  }
  TC.RobotSim = RobotSim;

  /* ---------- scenarios ---------- */
  function mulberry32(a) {
    return function () {
      a |= 0; a = (a + 0x6d2b79f5) | 0;
      let t = Math.imul(a ^ (a >>> 15), 1 | a);
      t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }
  const R = (i, start, goal) => ({ name: `Robot ${i + 1}`, short: `R${i + 1}`, start, goal });

  TC.ROBOT_SCENARIOS = [
    {
      key: 'circle', label: 'Circle swap', n: 8, nMin: 2, nMax: 24, nStep: 1, tf: 40,
      note: 'Antipodal swap: robots start on a circle and drive to the opposite point, so every pair meets near the centre. Keeping each starboard circle clear turns the crowd into a counter-clockwise roundabout.',
      build: (n) => {
        const rc = Math.max(2.4, 0.4 / Math.sin(PI / Math.max(n, 2)));
        return Array.from({ length: n }, (_, i) => {
          const th = (2 * PI * i) / n;
          return R(i, [rc * cos(th), rc * sin(th)], [-rc * cos(th), -rc * sin(th)]);
        });
      },
    },
    {
      key: 'crossing', label: 'Crossing flows', n: 8, nMin: 2, nMax: 16, nStep: 2, tf: 35,
      note: 'Two perpendicular streams cross: one group drives east, the other north. Robots in the northbound stream see the eastbound robots on their port side and stand on under the paper rule.',
      build: (n) => {
        const m = Math.max(1, Math.round(n / 2)), out = [];
        for (let k = 0; k < m; k++) { const y = (k - (m - 1) / 2) * 0.85; out.push(R(out.length, [-3.2, y], [3.2, y])); }
        for (let k = 0; k < m; k++) { const x = (k - (m - 1) / 2) * 0.85; out.push(R(out.length, [x, -3.2], [x, 3.2])); }
        return out;
      },
    },
    {
      key: 'swap', label: 'Line swap', n: 8, nMin: 2, nMax: 16, nStep: 2, tf: 35,
      note: 'Two facing lines exchange sides; every robot meets its partner exactly head-on (Rule 14). Both turn to starboard and pass port to port.',
      build: (n) => {
        const m = Math.max(1, Math.round(n / 2)), out = [];
        for (let k = 0; k < m; k++) { const y = (k - (m - 1) / 2) * 0.9; out.push(R(out.length, [-3, y], [3, y])); }
        for (let k = 0; k < m; k++) { const y = (k - (m - 1) / 2) * 0.9; out.push(R(out.length, [3, y], [-3, y])); }
        return out;
      },
    },
    {
      key: 'intersection', label: 'Intersection', n: 8, nMin: 4, nMax: 16, nStep: 4, tf: 45,
      note: 'Four queues on the centre lines swap with the opposite queue, so head-on and crossing encounters overlap in the middle.',
      build: (n) => {
        const m = Math.max(1, Math.round(n / 4)), out = [];
        const dirs = [[1, 0], [0, 1], [-1, 0], [0, -1]];
        for (let k = 0; k < m; k++) for (const d of dirs) {
          const r0 = 2.4 + 0.8 * k;
          out.push(R(out.length, [-d[0] * r0, -d[1] * r0], [d[0] * r0, d[1] * r0]));
        }
        return out;
      },
    },
    {
      key: 'random', label: 'Random goals', n: 10, nMin: 2, nMax: 24, nStep: 1, tf: 45, random: true,
      note: 'Stress test: seeded random starts and goals in a 7 m square, at least 0.9 m apart. Deadlocks happen here: a robot can freeze beside a robot already parked on its port beam, with h just below zero and the slack balancing its nominal turn. Press New random goals for another draw.',
      build: (n, seed) => {
        const rnd = mulberry32(seed);
        const pick = (taken) => {
          for (let it = 0; it < 400; it++) {
            const p = [(rnd() - 0.5) * 7, (rnd() - 0.5) * 7];
            if (taken.every((q) => hypot(p[0] - q[0], p[1] - q[1]) > 0.9)) { taken.push(p); return p; }
          }
          const p = [(rnd() - 0.5) * 7, (rnd() - 0.5) * 7]; taken.push(p); return p;
        };
        const S = [], G = [];
        return Array.from({ length: n }, (_, i) => { const s = pick(S); let g = pick(G); return R(i, s, g); });
      },
    },
    {
      key: 'sandbox', label: 'Sandbox', n: 0, nMin: 0, nMax: 0, tf: 120,
      note: 'Empty arena. With Add robot, click the floor for a start and drag to its goal; a plain click sends the robot to the mirror point through the centre.',
      build: () => [],
    },
  ];

  /* arena half-size covering every start and goal */
  TC.arenaHalf = (defs) => {
    let m = 3;
    for (const d of defs) m = Math.max(m, Math.abs(d.start[0]), Math.abs(d.start[1]), Math.abs(d.goal[0]), Math.abs(d.goal[1]));
    return Math.ceil((m + 0.7) * 2) / 2;
  };
})();
