/* SAIL lab-day MMMPC demo: simulation engine.
 * Verbatim copy of the core, canvas renderer and 3D view from playground/mmmpc.html
 * (only its UI script is replaced by labday/mmmpc.html). Re-copy if the research page changes. */
/* MMMPC / TC-CBF playground: simulation core (no DOM; also runs under Node).
 *
 * The paper solves K = 2^M soft-constrained OCPs with acados (SQP-RTI + HPIPM).
 * This file solves the same OCPs with a Gauss-Newton iLQR: identical cost
 * ||x-r||_Q^2 + ||u||_R^2 + rho2*s^2 + rho1*s, s = max(0, -g), box-limited
 * inputs, warm-started every control period. */
(function (root) {
'use strict';

const HALF_PI = Math.PI / 2, TAU = 2 * Math.PI, D2R = Math.PI / 180;
const wrap = a => Math.atan2(Math.sin(a), Math.cos(a));
const clamp = (v, lo, hi) => (v < lo ? lo : (v > hi ? hi : v));

function rngFrom(seed) {
  let s = Math.abs(Math.floor(seed)) % 2147483646 + 1;
  return () => (s = (s * 16807) % 2147483647) / 2147483647;
}

// ------------------------------------------------------------------ cases
const CASES = {
  unicycle: {
    key: 'unicycle', nx: 4, nu: 2, yawIdx: -1, rudIdx: -1,
    sMin: 0.0, sMax: 1.4, vDes: 1.0, wMax: 1.5, aMax: 1.0,
    Rs: 0.30, bumper: 0.05,
    Ts: 0.3, N: 20, dtCtrl: 0.1, dtSim: 0.02,
    alpha: 0.35, eta: 0.25, M: 4, Ng: 3, iters: 2,
    Q: [0.05, 0.05, 2.0, 4.0], P: [0.05, 0.05, 2.0, 4.0], R: [0.5, 0.5],
    rho2: 1e5, rho1: 1e3, gScale: 1, rhoBox: 1e3, rhoRud: 0, mu0: 1e-6,
    range: 9.0, fov: 120 * D2R, goalTol: 0.4,
    world: { xmin: -8, xmax: 8, ymin: -4.5, ymax: 4.5 },
    start: [-6.8, 0, 0, 1.0], goal: [6.8, 0],
    simSpeed: 1, stallT: 4.0, oR: [0.25, 0.45], oV: [0.30, 0.65], stR: [0.30, 0.50],
    dragT: 2.0, count: 12,
  },
  ship: (() => {
    const L = 320, U = 7.97, dmax = 35 * D2R, Rmin = 2.0 * L;
    const Kn = U / (Rmin * dmax), Tn = 2.5 * L / U;
    return {
      key: 'ship', nx: 6, nu: 2, yawIdx: 4, rudIdx: 5,
      L, B: 58, U, Kn, Tn, dmax, ddmax: 3 * D2R, rss: Kn * dmax,
      sMin: 3.0, sMax: 9.0, vDes: U, aMax: 0.02,
      Rs: 500, bumper: 100,
      Ts: 20, N: 30, dtCtrl: 2.0, dtSim: 1.0,
      alpha: 0.3, eta: 0.25, M: 4, Ng: 2, iters: 2,
      Q: [1e-4, 1e-4, 500, 50, 0, 0], P: [1e-4, 1e-4, 500, 50, 0, 0], R: [1e3, 5e4],
      rho2: 1e6, rho1: 1e4, gScale: L, rhoBox: 1e4, rhoRud: 1e7, mu0: 1e-3,
      range: 8000, fov: TAU, goalTol: 600, lookahead: 5 * L,
      world: { xmin: -8000, xmax: 8000, ymin: -5000, ymax: 5000 },
      start: [-7000, 0, 0, U, 0, 0], goal: [7000, 0],
      simSpeed: 40, stallT: 900, oR: [400, 600], oV: [3.0, 6.5], stR: [250, 450],
      dragT: 300, count: 7,
    };
  })(),
};

// ------------------------------------------------------------------ models
function makeModel(c) {
  const m = {
    c, nx: c.nx, nu: c.nu, yawIdx: c.yawIdx, rudIdx: c.rudIdx, gScale: c.gScale,
    sMin: c.sMin, sMax: c.sMax, rhoBox: c.rhoBox, rhoRud: c.rhoRud, dmax: c.dmax || 0,
  };
  if (c.key === 'unicycle') {
    m.uLb = [-c.aMax, -c.wMax]; m.uUb = [c.aMax, c.wMax];
    m.f = (x, u, o) => { o[0] = x[3] * Math.cos(x[2]); o[1] = x[3] * Math.sin(x[2]); o[2] = u[1]; o[3] = u[0]; };
    m.dRds = 1 / c.wMax;
    m.track = (x, r, u, Ts) => {
      u[1] = clamp(2.0 * wrap(r[2] - x[2]), -c.wMax, c.wMax);
      u[0] = clamp(1.5 * (r[3] - x[3]), -c.aMax, c.aMax);
    };
    m.plantClamp = x => { x[3] = clamp(x[3], c.sMin, c.sMax); };
  } else {
    const K = c.Kn, T = c.Tn;
    m.uLb = [-c.aMax, -c.ddmax]; m.uUb = [c.aMax, c.ddmax];
    m.f = (x, u, o) => {
      o[0] = x[3] * Math.cos(x[2]); o[1] = x[3] * Math.sin(x[2]); o[2] = x[4];
      o[3] = u[0]; o[4] = (K * x[5] - x[4]) / T; o[5] = u[1];
    };
    m.dRds = 1 / c.rss;
    m.track = (x, r, u, Ts) => {
      const dc = clamp(1.2 * wrap(r[2] - x[2]) - 40 * x[4], -c.dmax, c.dmax);
      u[1] = clamp((dc - x[5]) / Ts, -c.ddmax, c.ddmax);
      u[0] = clamp(0.01 * (r[3] - x[3]), -c.aMax, c.aMax);
    };
    m.plantClamp = x => { x[3] = clamp(x[3], c.sMin, c.sMax); x[5] = clamp(x[5], -c.dmax, c.dmax); };
  }
  m.Rof = s => (s > 0 ? s : 0) * m.dRds;   // minimum turning radius at speed s
  const k1 = new Float64Array(m.nx), k2 = new Float64Array(m.nx), k3 = new Float64Array(m.nx),
    k4 = new Float64Array(m.nx), xt = new Float64Array(m.nx);
  m.rk4 = (x, u, dt, out) => {   // x and out may alias
    const n = m.nx;
    m.f(x, u, k1); for (let i = 0; i < n; i++) xt[i] = x[i] + 0.5 * dt * k1[i];
    m.f(xt, u, k2); for (let i = 0; i < n; i++) xt[i] = x[i] + 0.5 * dt * k2[i];
    m.f(xt, u, k3); for (let i = 0; i < n; i++) xt[i] = x[i] + dt * k3[i];
    m.f(xt, u, k4);
    for (let i = 0; i < n; i++) out[i] = x[i] + dt / 6 * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]);
  };
  return m;
}

// ------------------------------------------------------------------ barriers
// h for an ego pose (px, py, psi) with turning radius R. rad = o_r + R_s + bumper.
// sig = +1: starboard (right) turning circle, -1: port (left). hp <- dh/d(px,py,psi,R).
function hval(px, py, psi, R, ox, oy, rad, sig, useTC, hp) {
  if (!useTC) {
    const dx = px - ox, dy = py - oy, d = Math.sqrt(dx * dx + dy * dy + 1e-12);
    if (hp) { hp[0] = dx / d; hp[1] = dy / d; hp[2] = 0; hp[3] = 0; }
    return d - rad;
  }
  const a = psi - sig * HALF_PI, ca = Math.cos(a), sa = Math.sin(a);
  const dx = px + R * ca - ox, dy = py + R * sa - oy, d = Math.sqrt(dx * dx + dy * dy + 1e-12);
  if (hp) {
    hp[0] = dx / d; hp[1] = dy / d;
    hp[2] = R * (-dx * sa + dy * ca) / d;
    hp[3] = (dx * ca + dy * sa) / d - 1;
  }
  return d - (rad + R);
}

const HP0 = new Float64Array(4), HP1 = new Float64Array(4);

function boxPen(m, X, off, lx, lxx) {
  const n = m.nx, s = X[off + 3];
  let v = 0;
  if (s > m.sMax || s < m.sMin) {
    const e = s > m.sMax ? s - m.sMax : s - m.sMin;
    v += m.rhoBox * e * e;
    if (lx) { lx[3] += 2 * m.rhoBox * e; lxx[3 * n + 3] += 2 * m.rhoBox; }
  }
  if (m.rudIdx >= 0) {
    const d = X[off + m.rudIdx], e = Math.abs(d) - m.dmax;
    if (e > 0) {
      v += m.rhoRud * e * e;
      if (lx) { lx[m.rudIdx] += 2 * m.rhoRud * e * Math.sign(d); lxx[m.rudIdx * n + m.rudIdx] += 2 * m.rhoRud; }
    }
  }
  return v;
}

// ------------------------------------------------------------------ iLQR
// prob = { ref, ox, oy (N+2 rows x nObs), rad, orad, act, nObs, sig, useTC, alpha }
class ILQR {
  constructor(m, N, Ts) {
    this.m = m; this.N = N; this.Ts = Ts;
    const nx = m.nx, nu = m.nu;
    const F = n => new Float64Array(n);
    this.X = F((N + 1) * nx); this.U = F(N * nu);
    this.Xn = F((N + 1) * nx); this.Un = F(N * nu);
    this.A = F(N * nx * nx); this.B = F(N * nx * nu);
    this.kf = F(N * nu); this.Kf = F(N * nu * nx);
    this.Vx = F(nx); this.Vxx = F(nx * nx); this.lx = F(nx); this.lxx = F(nx * nx);
    this.VA = F(nx * nx); this.VB = F(nx * nu); this.Qx = F(nx); this.Qxx = F(nx * nx);
    this.Qux = F(nu * nx); this.Qu = F(nu); this.Quu = F(4); this.lb = F(2); this.ub = F(2);
    this.z = F(2); this.free = new Uint8Array(2); this.gr = F(nx); this.xs = F(nx); this.xp = F(nx);
    this.ut = F(nu); this.dx = F(nx); this.gx = F(nx); this.gu = F(2);
    this.D = { lx: this.lx, lxx: this.lxx, lu: F(2), luu: F(4), lux: F(2 * nx), A: null, B: null };
    this.valid = false; this.mu = m.c.mu0; this.J = Infinity; this.prob = null;
  }

  stateCost(i, X, off, lx, lxx) {    // tracking + state-box penalty at stage i >= 1
    const m = this.m, n = m.nx, p = this.prob, W = i === this.N ? m.c.P : m.c.Q, r = p.ref, o = i * n;
    let J = 0;
    if (lx) { lx.fill(0); lxx.fill(0); }
    for (let d = 0; d < n; d++) {
      const w = W[d]; if (!w) continue;
      let e = X[off + d] - r[o + d]; if (d === 2) e = wrap(e);
      J += w * e * e;
      if (lx) { lx[d] += 2 * w * e; lxx[d * n + d] += 2 * w; }
    }
    return J + boxPen(m, X, off, lx, lxx);
  }

  // Soft discrete CBF between consecutive predicted states, eq. (dcbf):
  // g = [h(x_{i+1}, o_{i+1}) - (1 - alpha) h(x_i, o_i)] / scale >= -s,  cost rho2 s^2 + rho1 s.
  // With D (derivative accumulators + stage Jacobians A, B) it adds the Gauss-Newton terms.
  cbfCost(i, X, oa, ob, D) {
    const m = this.m, n = m.nx, p = this.prob, c = m.c, no = p.nObs, k = 1 - p.alpha, sc = 1 / m.gScale;
    const s0 = X[oa + 3], s1 = X[ob + 3], R0 = m.Rof(s0), R1 = m.Rof(s1);
    let J = 0;
    for (let j = 0; j < no; j++) {
      if (!p.act[j]) continue;
      const a = i * no + j, b = a + no;
      const h0 = hval(X[oa], X[oa + 1], X[oa + 2], R0, p.ox[a], p.oy[a], p.rad[j], p.sig[j], p.useTC, D ? HP0 : null);
      const h1 = hval(X[ob], X[ob + 1], X[ob + 2], R1, p.ox[b], p.oy[b], p.rad[j], p.sig[j], p.useTC, D ? HP1 : null);
      const g = (h1 - k * h0) * sc;
      if (g >= 0) continue;
      const s = -g;
      J += c.rho2 * s * s + c.rho1 * s;
      if (!D) continue;
      const c1 = -(2 * c.rho2 * s + c.rho1), c2 = 2 * c.rho2, A = D.A, B = D.B, gx = this.gx, gu = this.gu;
      const q0 = HP1[0], q1 = HP1[1], q2 = HP1[2], q3 = s1 > 0 ? HP1[3] * m.dRds : 0;
      for (let col = 0; col < n; col++) gx[col] = (A[col] * q0 + A[n + col] * q1 + A[2 * n + col] * q2 + A[3 * n + col] * q3) * sc;
      gx[0] -= k * HP0[0] * sc; gx[1] -= k * HP0[1] * sc; gx[2] -= k * HP0[2] * sc;
      if (s0 > 0) gx[3] -= k * HP0[3] * m.dRds * sc;
      for (let cc = 0; cc < 2; cc++) gu[cc] = (B[cc] * q0 + B[2 + cc] * q1 + B[4 + cc] * q2 + B[6 + cc] * q3) * sc;
      for (let u = 0; u < n; u++) {
        D.lx[u] += c1 * gx[u];
        for (let v = 0; v < n; v++) D.lxx[u * n + v] += c2 * gx[u] * gx[v];
      }
      for (let cc = 0; cc < 2; cc++) {
        D.lu[cc] += c1 * gu[cc];
        D.luu[cc * 2] += c2 * gu[cc] * gu[0]; D.luu[cc * 2 + 1] += c2 * gu[cc] * gu[1];
        for (let v = 0; v < n; v++) D.lux[cc * n + v] += c2 * gu[cc] * gx[v];
      }
    }
    return J;
  }

  total(X, U) {
    const n = this.m.nx, R = this.m.c.R, N = this.N;
    let J = 0;
    for (let i = 0; i < N; i++) {
      J += R[0] * U[2 * i] * U[2 * i] + R[1] * U[2 * i + 1] * U[2 * i + 1];
      J += this.cbfCost(i, X, i * n, (i + 1) * n, null);
      J += this.stateCost(i + 1, X, (i + 1) * n, null, null);
    }
    return J;
  }

  rollout(x0, U, X) {
    const m = this.m, n = m.nx;
    for (let d = 0; d < n; d++) X[d] = x0[d];
    for (let i = 0; i < this.N; i++)
      m.rk4(X.subarray(i * n, i * n + n), U.subarray(2 * i, 2 * i + 2), this.Ts, X.subarray((i + 1) * n, (i + 2) * n));
  }

  coldStart(x0) {
    const m = this.m, n = m.nx, X = this.X, U = this.U, r = this.prob.ref;
    for (let d = 0; d < n; d++) X[d] = x0[d];
    for (let i = 0; i < this.N; i++) {
      const xi = X.subarray(i * n, i * n + n), ui = U.subarray(2 * i, 2 * i + 2);
      m.track(xi, r.subarray(i * n, i * n + n), ui, this.Ts);
      m.rk4(xi, ui, this.Ts, X.subarray((i + 1) * n, (i + 2) * n));
    }
    this.mu = m.c.mu0;
  }

  linearize() {
    const m = this.m, n = m.nx, N = this.N, X = this.X, U = this.U, xp = this.xp, ut = this.ut, f0 = this.Xn;
    for (let i = 0; i < N; i++) {
      const xi = X.subarray(i * n, i * n + n), ui = U.subarray(2 * i, 2 * i + 2), x1 = X.subarray((i + 1) * n, (i + 2) * n);
      const A = this.A.subarray(i * n * n, (i + 1) * n * n), B = this.B.subarray(i * n * 2, (i + 1) * n * 2);
      for (let d = 0; d < n; d++) {
        for (let e = 0; e < n; e++) xp[e] = xi[e];
        const h = 1e-6 * Math.max(1, Math.abs(xi[d])); xp[d] += h;
        m.rk4(xp, ui, this.Ts, f0);
        for (let e = 0; e < n; e++) A[e * n + d] = (f0[e] - x1[e]) / h;
      }
      for (let c = 0; c < 2; c++) {
        ut[0] = ui[0]; ut[1] = ui[1];
        const h = 1e-6 * Math.max(1e-3, Math.abs(m.uUb[c])); ut[c] += h;
        m.rk4(xi, ut, this.Ts, f0);
        for (let e = 0; e < n; e++) B[e * 2 + c] = (f0[e] - x1[e]) / h;
      }
    }
  }

  backward() {
    const m = this.m, n = m.nx, N = this.N, X = this.X, U = this.U, Rw = m.c.R, mu = this.mu;
    const Vx = this.Vx, Vxx = this.Vxx, lx = this.lx, lxx = this.lxx, VA = this.VA, VB = this.VB;
    const Qx = this.Qx, Qxx = this.Qxx, Qux = this.Qux, Qu = this.Qu, H = this.Quu, z = this.z, fr = this.free;
    const D = this.D, lu = D.lu, luu = D.luu, lux = D.lux;
    this.stateCost(N, X, N * n, Vx, Vxx);
    let d1 = 0, d2 = 0;
    for (let i = N - 1; i >= 0; i--) {
      const A = this.A.subarray(i * n * n, (i + 1) * n * n), B = this.B.subarray(i * n * 2, (i + 1) * n * 2);
      if (i > 0) this.stateCost(i, X, i * n, lx, lxx); else { lx.fill(0); lxx.fill(0); }
      const u0 = U[2 * i], u1 = U[2 * i + 1];
      lu[0] = 2 * Rw[0] * u0; lu[1] = 2 * Rw[1] * u1; luu[0] = 2 * Rw[0]; luu[1] = luu[2] = 0; luu[3] = 2 * Rw[1]; lux.fill(0);
      D.A = A; D.B = B;
      this.cbfCost(i, X, i * n, (i + 1) * n, D);
      for (let a = 0; a < n; a++) {
        for (let b = 0; b < n; b++) { let s = 0; for (let e = 0; e < n; e++) s += Vxx[a * n + e] * A[e * n + b]; VA[a * n + b] = s; }
        for (let c = 0; c < 2; c++) { let s = 0; for (let e = 0; e < n; e++) s += Vxx[a * n + e] * B[e * 2 + c]; VB[a * 2 + c] = s; }
      }
      for (let a = 0; a < n; a++) {
        let s = lx[a]; for (let e = 0; e < n; e++) s += A[e * n + a] * Vx[e]; Qx[a] = s;
        for (let b = 0; b < n; b++) { let t = lxx[a * n + b]; for (let e = 0; e < n; e++) t += A[e * n + a] * VA[e * n + b]; Qxx[a * n + b] = t; }
      }
      for (let c = 0; c < 2; c++) {
        let s = lu[c]; for (let e = 0; e < n; e++) s += B[e * 2 + c] * Vx[e]; Qu[c] = s;
        for (let b = 0; b < n; b++) { let t = lux[c * n + b]; for (let e = 0; e < n; e++) t += B[e * 2 + c] * VA[e * n + b]; Qux[c * n + b] = t; }
        for (let c2 = 0; c2 < 2; c2++) { let t = luu[c * 2 + c2]; for (let e = 0; e < n; e++) t += B[e * 2 + c] * VB[e * 2 + c2]; H[c * 2 + c2] = t; }
      }
      H[0] += mu; H[3] += mu; H[1] = H[2] = 0.5 * (H[1] + H[2]);
      if (H[0] <= 0 || H[0] * H[3] - H[1] * H[1] <= 0) return false;
      this.lb[0] = m.uLb[0] - u0; this.lb[1] = m.uLb[1] - u1; this.ub[0] = m.uUb[0] - u0; this.ub[1] = m.uUb[1] - u1;
      boxQP2(H, Qu, this.lb, this.ub, z, fr);
      const kf = this.kf.subarray(2 * i, 2 * i + 2), K = this.Kf.subarray(i * 2 * n, (i + 1) * 2 * n);
      kf[0] = z[0]; kf[1] = z[1];
      if (fr[0] && fr[1]) {
        const det = H[0] * H[3] - H[1] * H[1];
        for (let b = 0; b < n; b++) {
          K[b] = -(H[3] * Qux[b] - H[1] * Qux[n + b]) / det;
          K[n + b] = -(-H[1] * Qux[b] + H[0] * Qux[n + b]) / det;
        }
      } else {
        for (let c = 0; c < 2; c++)
          for (let b = 0; b < n; b++) K[c * n + b] = fr[c] ? -Qux[c * n + b] / H[c * 3] : 0;
      }
      // value function update
      for (let a = 0; a < n; a++) {
        let s = Qx[a];
        for (let c = 0; c < 2; c++) {
          let Hk = 0; for (let c2 = 0; c2 < 2; c2++) Hk += H[c * 2 + c2] * kf[c2];
          s += K[c * n + a] * (Hk + Qu[c]) + Qux[c * n + a] * kf[c];
        }
        Vx[a] = s;
      }
      for (let a = 0; a < n; a++)
        for (let b = a; b < n; b++) {
          let s = Qxx[a * n + b];
          for (let c = 0; c < 2; c++) {
            let HK = 0; for (let c2 = 0; c2 < 2; c2++) HK += H[c * 2 + c2] * K[c2 * n + b];
            s += K[c * n + a] * HK + K[c * n + a] * Qux[c * n + b] + Qux[c * n + a] * K[c * n + b];
          }
          Vxx[a * n + b] = Vxx[b * n + a] = s;
        }
      d1 += kf[0] * Qu[0] + kf[1] * Qu[1];
      d2 += 0.5 * (kf[0] * (H[0] * kf[0] + H[1] * kf[1]) + kf[1] * (H[2] * kf[0] + H[3] * kf[1]));
    }
    this.dJ = d1 + d2;
    return true;
  }

  forward(x0, al) {
    const m = this.m, n = m.nx, N = this.N, X = this.X, U = this.U, Xn = this.Xn, Un = this.Un, dx = this.dx;
    for (let d = 0; d < n; d++) Xn[d] = x0[d];
    for (let i = 0; i < N; i++) {
      for (let d = 0; d < n; d++) dx[d] = Xn[i * n + d] - X[i * n + d];
      const K = this.Kf.subarray(i * 2 * n, (i + 1) * 2 * n);
      for (let c = 0; c < 2; c++) {
        let u = U[2 * i + c] + al * this.kf[2 * i + c];
        for (let d = 0; d < n; d++) u += K[c * n + d] * dx[d];
        Un[2 * i + c] = clamp(u, m.uLb[c], m.uUb[c]);
      }
      m.rk4(Xn.subarray(i * n, i * n + n), Un.subarray(2 * i, 2 * i + 2), this.Ts, Xn.subarray((i + 1) * n, (i + 2) * n));
    }
    return this.total(Xn, Un);
  }

  // one control period: warm start (fractional shift) + a few GN-iLQR iterations
  solve(x0, iters, tau) {
    const m = this.m, N = this.N, U = this.U;
    let cold = !this.valid;
    if (cold) { this.coldStart(x0); iters = Math.max(iters, 8); }
    else {
      if (tau > 0) for (let i = 0; i < N - 1; i++)
        for (let c = 0; c < 2; c++) U[2 * i + c] = (1 - tau) * U[2 * i + c] + tau * U[2 * i + 2 + c];
      this.rollout(x0, U, this.X);
    }
    let J = this.total(this.X, U);
    for (let it = 0; it < iters; it++) {
      this.linearize();
      if (!this.backward()) { this.mu = Math.min(1e6, Math.max(this.mu * 10, 1e-6)); continue; }
      let ok = false;
      for (let al = 1; al > 0.03; al *= 0.5) {
        const Jn = this.forward(x0, al);
        if (Jn < J) {
          const t1 = this.X; this.X = this.Xn; this.Xn = t1;
          const t2 = this.U; this.U = this.Un; this.Un = t2;
          ok = Jn > J - 1e-7 * Math.abs(J) ? 'flat' : true; J = Jn; break;
        }
      }
      if (ok) this.mu = Math.max(this.m.c.mu0 * 1e-3, this.mu * 0.3);
      else this.mu = Math.min(1e6, Math.max(this.mu * 10, 1e-6));
      if (!ok || ok === 'flat') break;
    }
    this.J = J;
    this.valid = Number.isFinite(J);
    return J;
  }
}

// min 0.5 z'Hz + g'z s.t. lb <= z <= ub (2-D, H positive definite): exact via edges
function boxQP2(H, g, lb, ub, z, fr) {
  const a = H[0], b = H[1], d = H[3], det = a * d - b * b;
  const z0 = -(d * g[0] - b * g[1]) / det, z1 = -(-b * g[0] + a * g[1]) / det;
  if (z0 >= lb[0] && z0 <= ub[0] && z1 >= lb[1] && z1 <= ub[1]) { z[0] = z0; z[1] = z1; fr[0] = fr[1] = 1; return; }
  const obj = (p, q) => 0.5 * (a * p * p + 2 * b * p * q + d * q * q) + g[0] * p + g[1] * q;
  let best = Infinity, p, q, v;
  p = lb[0]; q = clamp(-(g[1] + b * p) / d, lb[1], ub[1]); v = obj(p, q); if (v < best) { best = v; z[0] = p; z[1] = q; }
  p = ub[0]; q = clamp(-(g[1] + b * p) / d, lb[1], ub[1]); v = obj(p, q); if (v < best) { best = v; z[0] = p; z[1] = q; }
  q = lb[1]; p = clamp(-(g[0] + b * q) / a, lb[0], ub[0]); v = obj(p, q); if (v < best) { best = v; z[0] = p; z[1] = q; }
  q = ub[1]; p = clamp(-(g[0] + b * q) / a, lb[0], ub[0]); v = obj(p, q); if (v < best) { best = v; z[0] = p; z[1] = q; }
  const e = 1e-12;
  fr[0] = z[0] > lb[0] + e && z[0] < ub[0] - e ? 1 : 0;
  fr[1] = z[1] > lb[1] + e && z[1] < ub[1] - e ? 1 : 0;
}

// ------------------------------------------------------------------ obstacles
function fold(v, lo, hi) {
  if (hi <= lo) return lo;
  const L = hi - lo; let t = (v - lo) % (2 * L); if (t < 0) t += 2 * L;
  return lo + (t > L ? 2 * L - t : t);
}
function predict(c, o, t, out) {
  if (o.kind === 'static') { out[0] = o.x; out[1] = o.y; return; }
  const x = o.x + o.vx * t, y = o.y + o.vy * t, w = c.world;
  if (o.kind === 'bounce') { out[0] = fold(x, w.xmin + o.r, w.xmax - o.r); out[1] = fold(y, w.ymin + o.r, w.ymax - o.r); }
  else { out[0] = x; out[1] = y; }
}

// Branch = nearest M by surface distance (unicycle demo: forward sector first),
// guard = next Ng with bearing-assigned sides. Branch slots persist across periods.
function decide(c, x, obs, M, Ng, prevBranch) {
  const rows = [];
  for (const o of obs) {
    const dx = o.x - x[0], dy = o.y - x[1], d = Math.hypot(dx, dy) - o.r;
    if (d > c.range) continue;
    const beta = wrap(Math.atan2(dy, dx) - x[2]);
    rows.push({ o, d, beta, sec: Math.abs(beta) <= c.fov / 2 });
  }
  rows.sort((p, q) => p.d - q.d);
  const pri = c.fov < TAU ? rows.filter(r => r.sec).concat(rows.filter(r => !r.sec)) : rows;
  const bset = pri.slice(0, M), bids = new Set(bset.map(r => r.o.id));
  const branch = new Array(M).fill(null), used = new Set();
  (prevBranch || []).forEach((id, k) => {
    if (k < M && id != null && bids.has(id)) { branch[k] = bset.find(r => r.o.id === id); used.add(id); }
  });
  let fill = bset.filter(r => !used.has(r.o.id));
  for (let k = 0; k < M; k++) if (!branch[k]) branch[k] = fill.shift() || null;
  const guard = rows.filter(r => !bids.has(r.o.id)).slice(0, Ng);
  while (guard.length < Ng) guard.push(null);
  const slots = guard.concat(branch);
  return {
    slots, nSensed: rows.length,
    branchIds: branch.map(r => (r ? r.o.id : null)),
    bearing: slots.map(r => (r ? (r.beta > 0 ? 1 : -1) : 1)),
  };
}

// ------------------------------------------------------------------ planner
class Planner {
  constructor(c) { this.c = c; this.m = makeModel(c); this.cfg = null; this.solvers = []; this.prevMode = -1; }

  configure(cfg) {
    const o = this.cfg || {};
    const K = cfg.method === 'mm' ? 2 ** cfg.M : 1;
    if (o.method !== cfg.method || o.M !== cfg.M || o.Ng !== cfg.Ng || o.N !== cfg.N || this.solvers.length !== K) {
      this.solvers = []; for (let k = 0; k < K; k++) this.solvers.push(new ILQR(this.m, cfg.N, this.c.Ts));
      this.prevMode = -1;
    }
    this.cfg = Object.assign({}, cfg); this.K = K;
  }

  reset() { this.solvers.forEach(s => { s.valid = false; }); this.prevMode = -1; }

  // ref: Float64Array((N+1)*nx); dec from decide(); overrides: Map id -> sigma
  plan(x0, ref, dec, overrides) {
    const c = this.c, cfg = this.cfg, N = cfg.N, K = this.K, no = cfg.Ng + cfg.M, t0 = now();
    const ox = new Float64Array((N + 2) * no), oy = new Float64Array((N + 2) * no);
    const rad = new Float64Array(no), orad = new Float64Array(no), act = new Float64Array(no), tmp = [0, 0];
    dec.slots.forEach((r, j) => {
      if (!r) { for (let i = 0; i < N + 2; i++) { ox[i * no + j] = x0[0] - 1e6; oy[i * no + j] = 0; } return; }
      act[j] = 1; orad[j] = r.o.r; rad[j] = r.o.r + c.Rs + c.bumper;
      for (let i = 0; i < N + 2; i++) { predict(c, r.o, i * c.Ts, tmp); ox[i * no + j] = tmp[0]; oy[i * no + j] = tmp[1]; }
    });
    const bear = dec.bearing.map((s, j) => {
      const r = dec.slots[j], ov = r && overrides ? overrides.get(r.o.id) : undefined;
      return ov ? ov : s;
    });
    const tau = cfg.tau == null ? c.dtCtrl / c.Ts : cfg.tau;
    const res = { K, costs: new Float64Array(K), plans: [], sigs: [], viol: new Uint8Array(K), ksel: 0, slots: dec.slots };
    for (let k = 0; k < K; k++) {
      const sig = new Float64Array(no);
      for (let j = 0; j < no; j++) sig[j] = bear[j];
      if (cfg.method === 'mm') for (let b = 0; b < cfg.M; b++) sig[cfg.Ng + b] = (k >> b) & 1 ? 1 : -1;
      const s = this.solvers[k];
      s.prob = { ref, ox, oy, rad, act, nObs: no, sig, useTC: cfg.method !== 'ed', alpha: cfg.alpha };
      let J = s.solve(x0, cfg.iters, tau);
      if (!Number.isFinite(J)) { s.valid = false; J = Infinity; }
      res.costs[k] = J; res.sigs.push(sig); res.plans.push(s.X);
      // a plan that geometrically enters a safety zone is flagged as violating
      let v = 0;
      for (let i = 1; i <= N && !v; i++)
        for (let j = 0; j < no; j++)
          if (act[j] && Math.hypot(s.X[i * c.nx] - ox[i * no + j], s.X[i * c.nx + 1] - oy[i * no + j]) < orad[j] + c.Rs) { v = 1; break; }
      res.viol[k] = v;
    }
    // mode selection with hysteresis (eq. select)
    const fe = []; for (let k = 0; k < K; k++) if (Number.isFinite(res.costs[k])) fe.push(k);
    let ks = this.prevMode >= 0 && this.prevMode < K ? this.prevMode : 0;
    if (fe.length) {
      const srt = fe.map(k => res.costs[k]).sort((a, b) => a - b), cmed = Math.max(srt[(srt.length - 1) >> 1], 1e-9);
      const kh = fe.reduce((a, b) => (res.costs[b] < res.costs[a] ? b : a));
      const prevOk = this.prevMode >= 0 && this.prevMode < K && Number.isFinite(res.costs[this.prevMode]);
      ks = !prevOk || res.costs[kh] + cfg.eta * cmed < res.costs[this.prevMode] ? kh : this.prevMode;
      res.cmed = cmed;
    }
    res.switched = this.prevMode >= 0 && ks !== this.prevMode;
    this.prevMode = ks; res.ksel = ks; res.feasible = fe.length;
    res.u0 = [this.solvers[ks].U[0], this.solvers[ks].U[1]];
    res.ox = ox; res.oy = oy; res.no = no; res.N = N;
    res.tSolve = now() - t0;
    return res;
  }
}
const now = () => (typeof performance !== 'undefined' ? performance.now() : Date.now());

// ------------------------------------------------------------------ reference
function refUnicycle(c, x, goal, N, out) {
  const dx = goal[0] - x[0], dy = goal[1] - x[1], dist = Math.hypot(dx, dy), n = c.nx;
  const ux = dist > 1e-9 ? dx / dist : Math.cos(x[2]), uy = dist > 1e-9 ? dy / dist : Math.sin(x[2]);
  const pg = Math.atan2(uy, ux), psi = x[2] + wrap(pg - x[2]);
  for (let k = 0; k <= N; k++) {
    const s = Math.min(c.vDes * c.Ts * k, dist);
    out[k * n] = x[0] + ux * s; out[k * n + 1] = x[1] + uy * s; out[k * n + 2] = psi;
    out[k * n + 3] = s < dist - 1e-6 ? c.vDes : 0;
  }
}

// lookahead LOS along a waypoint route; a virtual point is propagated at design speed
class LOS {
  constructor(wp, la, acc) { this.wp = wp; this.la = la; this.acc = acc; this.idx = 0; }
  ct(p, i) {
    const a = this.wp[i], b = this.wp[Math.min(i + 1, this.wp.length - 1)], chi = Math.atan2(b[1] - a[1], b[0] - a[0]);
    const dx = p[0] - a[0], dy = p[1] - a[1];
    return { e: -dx * Math.sin(chi) + dy * Math.cos(chi), chi, s: dx * Math.cos(chi) + dy * Math.sin(chi),
      len: Math.hypot(b[0] - a[0], b[1] - a[1]) };
  }
  passed(p, i) {
    const b = this.wp[i + 1];
    if (Math.hypot(p[0] - b[0], p[1] - b[1]) <= this.acc) return true;
    const r = this.ct(p, i); return r.s >= r.len;
  }
  ref(c, x, N, out) {
    const n = c.nx, nseg = this.wp.length - 1;
    while (this.idx < nseg - 1 && this.passed(x, this.idx)) this.idx++;
    let seg = this.idx, px = x[0], py = x[1], prev = x[2];
    for (let k = 0; k <= N; k++) {
      while (seg < nseg - 1 && this.passed([px, py], seg)) seg++;
      const r = this.ct([px, py], seg), pd = wrap(r.chi - Math.atan2(r.e, this.la));
      const psi = prev + wrap(pd - prev); prev = psi;
      out[k * n] = px; out[k * n + 1] = py; out[k * n + 2] = psi; out[k * n + 3] = c.vDes;
      for (let d = 4; d < n; d++) out[k * n + d] = 0;
      px += c.vDes * c.Ts * Math.cos(pd); py += c.vDes * c.Ts * Math.sin(pd);
    }
  }
}

// ------------------------------------------------------------------ scenarios
const SCENARIOS = ['random', 'headon', 'crossing', 'overtake', 'gauntlet'];

function buildScenario(c, type, seed, opt) {
  const rnd = rngFrom(seed), U = (a, b) => a + (b - a) * rnd(), w = c.world;
  const sp = (opt && opt.speedScale) || 1, count = (opt && opt.count) || c.count;
  const obs = [];
  const add = (x, y, r, vx, vy, kind) => obs.push({ x, y, r, vx: vx * sp, vy: vy * sp, kind });
  const start = c.start.slice(), goal = c.goal.slice();
  const farFrom = (x, y, d) => Math.hypot(x - start[0], y - start[1]) > d && Math.hypot(x - goal[0], y - goal[1]) > d;
  if (c.key === 'unicycle') {
    if (type === 'random') {
      let guard = 0;
      while (obs.length < count && guard++ < 5000) {
        const x = U(w.xmin + 2.5, w.xmax - 2.5), y = U(w.ymin + 0.7, w.ymax - 0.7);
        if (!farFrom(x, y, 2.0)) continue;
        const s = U(c.oV[0], c.oV[1]), th = U(-Math.PI, Math.PI);
        add(x, y, U(c.oR[0], c.oR[1]), s * Math.cos(th), s * Math.sin(th), 'bounce');
      }
    } else if (type === 'headon') {
      add(8.0, 0.0, 0.40, -0.50, 0, 'cv');
    } else if (type === 'crossing') {
      const span = (w.ymax + 2) - (w.ymin - 2);
      for (let li = 0; li < 6; li++) {
        const lx = -4.5 + 1.8 * li, d = li % 2 ? -1 : 1, s = U(0.55, 0.85), ph = U(0, span);
        for (let k = 0; k < 4; k++)
          add(lx + U(-0.15, 0.15), w.ymin - 2 + ((ph + k * span / 4) % span), U(0.28, 0.42), 0, d * s, 'wrap');
      }
    } else if (type === 'overtake') {
      add(-3.2, -0.25, 0.55, 0.42, 0, 'cv'); add(-0.4, 0.9, 0.5, 0.32, 0, 'cv'); add(1.8, -1.2, 0.5, 0.36, 0, 'cv');
      add(7.5, 2.6, 0.45, -0.6, 0, 'cv'); add(10.5, -2.8, 0.45, -0.55, 0, 'cv');
    } else if (type === 'gauntlet') {
      let sg = rnd() < 0.5 ? 1 : -1;
      for (let wi = 0; wi < 3; wi++) {
        const wx = 1.5 + wi * 4.75, gy = sg * U(1.8, 2.9), s = U(0.45, 0.6);
        for (let y = w.ymin + 0.42; y < w.ymax - 0.42 + 1e-6; y += 2.05 * 0.42 + 0.12)
          if (Math.abs(y - gy) > 1.9 / 2 + 0.42) add(wx + U(-0.1, 0.1), y, 0.42, -s, 0, 'cv');
        sg = -sg;
      }
    }
  } else {
    if (type === 'random') {
      let guard = 0;
      while (obs.length < count && guard++ < 5000) {
        const x = U(w.xmin, w.xmax), y = U(w.ymin, w.ymax);
        if (Math.hypot(x - start[0], y - start[1]) < 3000) continue;
        const s = U(c.oV[0], c.oV[1]), th = U(-Math.PI, Math.PI);
        add(x, y, U(c.oR[0], c.oR[1]), s * Math.cos(th), s * Math.sin(th), 'wrap');
      }
      for (let k = 0; k < 3; k++) add(U(-4000, 5000), (rnd() < 0.5 ? -1 : 1) * U(500, 1300), U(c.stR[0], c.stR[1]), 0, 0, 'static');
    } else if (type === 'headon') {
      add(6000, 0, 500, -5.0, 0, 'cv');
    } else if (type === 'crossing') {
      [[-2500, -1, 5.0], [0, 1, 4.5], [2500, -1, 4.0], [4800, 1, 3.2]].forEach(([xc, side, s]) => {
        const tc = (xc - start[0]) / c.U, y0 = s * tc * sp;
        add(xc + U(-300, 300), side * y0, U(400, 600), 0, -side * s, 'cv');
      });
    } else if (type === 'overtake') {
      add(-3500, 120, 500, 3.4, 0, 'cv'); add(-200, -250, 450, 3.0, 0, 'cv');
      add(4500, 1900, 500, -5.0, 0, 'cv'); add(9000, 1700, 450, -4.5, 0, 'cv');
      add(1800, -1500, 350, 0, 0, 'static');
    } else if (type === 'gauntlet') {
      let guard = 0;
      while (obs.length < count && guard++ < 5000) {
        const x = U(-4500, 5500), y = U(-1800, 1800), r = U(c.stR[0], c.stR[1]);
        if (obs.some(o => Math.hypot(o.x - x, o.y - y) < o.r + r + 1500)) continue;
        add(x, y, r, 0, 0, 'static');
      }
    }
  }
  obs.forEach((o, i) => { o.id = i + 1; });
  return { type, seed, start, goal, obs, nextId: obs.length + 1 };
}

// ------------------------------------------------------------------ closed loop
class World {
  constructor(c) { this.c = c; this.m = makeModel(c); this.patrol = true; }

  load(scn) {
    const c = this.c;
    this.scn = scn;
    this.x = new Float64Array(c.nx); scn.start.forEach((v, i) => { this.x[i] = v; });
    this.u = [0, 0];
    this.obs = scn.obs.map(o => Object.assign({}, o));
    this.nextId = scn.nextId;
    this.home = [scn.start[0], scn.start[1]];
    this.setGoal(scn.goal[0], scn.goal[1]);
    this.t = 0; this.tNext = 0; this.status = 'run'; this.last = null;
    this.switches = 0; this.reached = 0; this.minClear = Infinity; this.event = null;
    this.trail = []; this.hist = []; this.solveMs = 0;
    this.prevBranch = [];
    this.overrides = new Map();
  }

  setGoal(x, y) {
    this.goal = [x, y];
    this.los = new LOS([[this.x[0], this.x[1]], [x, y]], this.c.lookahead || 1, this.c.goalTol);
    this.best = Math.hypot(x - this.x[0], y - this.x[1]); this.bestT = this.t || 0; this.stalled = false;
    if (this.status === 'goal') this.status = 'run';
  }

  clearance() {
    let mc = Infinity, id = null;
    for (const o of this.obs) {
      const d = Math.hypot(o.x - this.x[0], o.y - this.x[1]) - o.r - this.c.Rs;
      if (d < mc) { mc = d; id = o.id; }
    }
    return { mc, id };
  }

  control(planner, cfg) {
    const c = this.c, N = cfg.N, ref = new Float64Array((N + 1) * c.nx);
    if (c.key === 'unicycle') refUnicycle(c, this.x, this.goal, N, ref); else this.los.ref(c, this.x, N, ref);
    const dec = decide(c, this.x, this.obs, cfg.M, cfg.Ng, this.prevBranch);
    this.prevBranch = dec.branchIds;
    const res = planner.plan(this.x, ref, dec, this.overrides);
    res.ref = ref; res.dec = dec;
    if (res.switched) this.switches++;
    this.u = res.u0; this.last = res; this.solveMs = res.tSolve;
  }

  step(planner, cfg) {
    const c = this.c, dt = c.dtSim;
    if (this.status !== 'run') return;
    if (this.t >= this.tNext - 1e-9) { this.control(planner, cfg); this.tNext += c.dtCtrl; }
    this.m.rk4(this.x, this.u, dt, this.x); this.m.plantClamp(this.x); this.x[2] = wrap(this.x[2]);
    const w = c.world;
    for (const o of this.obs) {
      if (o.kind === 'static') continue;
      o.x += o.vx * dt; o.y += o.vy * dt;
      if (o.kind === 'bounce') {
        if (o.x < w.xmin + o.r || o.x > w.xmax - o.r) { o.x = fold(o.x, w.xmin + o.r, w.xmax - o.r); o.vx = -o.vx; }
        if (o.y < w.ymin + o.r || o.y > w.ymax - o.r) { o.y = fold(o.y, w.ymin + o.r, w.ymax - o.r); o.vy = -o.vy; }
      } else if (o.kind === 'wrap') {
        const mx = (w.xmax - w.xmin) * 0.12, my = (w.ymax - w.ymin) * 0.25;
        if (o.x < w.xmin - mx) o.x += w.xmax - w.xmin + 2 * mx; else if (o.x > w.xmax + mx) o.x -= w.xmax - w.xmin + 2 * mx;
        if (o.y < w.ymin - my) o.y += w.ymax - w.ymin + 2 * my; else if (o.y > w.ymax + my) o.y -= w.ymax - w.ymin + 2 * my;
      }
    }
    this.t += dt;
    const { mc, id } = this.clearance();
    this.minClear = Math.min(this.minClear, mc);
    // collisions never stop the run: flag the contact and report only its onset
    const hit = mc < 0;
    if (hit && !this.contact) this.event = { type: 'collision', t: this.t, id, mc };
    this.contact = hit;
    const dg = Math.hypot(this.goal[0] - this.x[0], this.goal[1] - this.x[1]);
    let arrived = dg < c.goalTol;
    if (!arrived && c.key === 'ship') {   // along-track passing test on the final segment
      const r = this.los.ct(this.x, this.los.wp.length - 2);
      arrived = r.s >= r.len && Math.abs(r.e) < 5 * c.goalTol;
    }
    if (this.status === 'run' && arrived) {
      this.reached++; this.event = { type: 'goal', t: this.t };
      if (this.patrol) { const g = this.home; this.home = this.goal.slice(); this.setGoal(g[0], g[1]); }
      else this.status = 'goal';
    }
    if (dg < this.best * 0.98) { this.best = dg; this.bestT = this.t; this.stalled = false; }
    else if (this.t - this.bestT > c.stallT) this.stalled = true;
    const k = Math.round(this.t / dt);
    if (k % Math.max(1, Math.round((c.dtCtrl / dt))) === 0) {
      this.trail.push([this.x[0], this.x[1], this.x[3]]);
      if (this.trail.length > 600) this.trail.shift();
      this.hist.push({ t: this.t, clr: mc, spd: this.x[3], k: this.last ? this.last.ksel : 0 });
      if (this.hist.length > 900) this.hist.shift();
    }
  }
}

const API = { CASES, SCENARIOS, makeModel, hval, ILQR, Planner, World, decide, predict, buildScenario, refUnicycle, LOS, wrap, clamp, rngFrom };
if (typeof module !== 'undefined' && module.exports) module.exports = API; else root.MMCore = API;
})(typeof window !== 'undefined' ? window : globalThis);

/* Canvas renderer for the playground scene. Reads app state S; never mutates the simulation. */
(function () {
'use strict';
const COL = {
  sea: '#040912', grid: 'rgba(148,163,184,0.06)', gridMajor: 'rgba(148,163,184,0.12)', text: '#dbe5f3', muted: '#93a4bc',
  ego: '#e5eefc', cand: '#0ea5e9', sel: '#f2711c', branch: '#d946ef', guard: '#ca8a04', port: '#ef4444', stbd: '#10b981',
  track: 'rgba(253,224,71,0.55)', goal: '#facc15', ref: 'rgba(229,238,252,0.28)',
};
const HALF_PI = Math.PI / 2;

function niceStep(x) {
  const p = Math.pow(10, Math.floor(Math.log10(x))), f = x / p;
  return (f < 1.5 ? 1 : f < 3.5 ? 2 : f < 7.5 ? 5 : 10) * p;
}

function hull(ctx, x, y, psi, len, beam, fill, stroke) {
  ctx.save(); ctx.translate(x, y); ctx.rotate(-psi);
  const a = len / 2, b = beam / 2;
  ctx.beginPath();
  ctx.moveTo(a, 0); ctx.quadraticCurveTo(a * 0.55, b, a * 0.2, b); ctx.lineTo(-a, b * 0.9);
  ctx.lineTo(-a, -b * 0.9); ctx.lineTo(a * 0.2, -b); ctx.quadraticCurveTo(a * 0.55, -b, a, 0); ctx.closePath();
  ctx.fillStyle = fill; ctx.fill();
  if (stroke) { ctx.strokeStyle = stroke; ctx.lineWidth = 1; ctx.stroke(); }
  ctx.restore();
}

function arrow(ctx, x0, y0, x1, y1, color, w) {
  const a = Math.atan2(y1 - y0, x1 - x0), L = Math.hypot(x1 - x0, y1 - y0);
  if (L < 3) return;
  ctx.strokeStyle = color; ctx.fillStyle = color; ctx.lineWidth = w || 1.5;
  ctx.beginPath(); ctx.moveTo(x0, y0); ctx.lineTo(x1, y1); ctx.stroke();
  const h = Math.min(8, L * 0.45);
  ctx.beginPath(); ctx.moveTo(x1, y1);
  ctx.lineTo(x1 - h * Math.cos(a - 0.45), y1 - h * Math.sin(a - 0.45));
  ctx.lineTo(x1 - h * Math.cos(a + 0.45), y1 - h * Math.sin(a + 0.45)); ctx.closePath(); ctx.fill();
}

function label(ctx, txt, x, y, color, bg) {
  ctx.font = '600 12px "IBM Plex Mono", monospace';
  const w = ctx.measureText(txt).width + 8;
  ctx.fillStyle = bg || 'rgba(4,9,18,0.82)'; ctx.beginPath();
  if (ctx.roundRect) ctx.roundRect(x, y - 9, w, 17, 5); else ctx.rect(x, y - 9, w, 17);
  ctx.fill();
  ctx.fillStyle = color; ctx.textBaseline = 'middle'; ctx.fillText(txt, x + 4, y + 0.5);
}

function drawScene(ctx, S) {
  const { W, H } = S.view, w = S.world, c = S.c, cam = S.cam, L = S.layers;
  const sx = x => W / 2 + (x - cam.cx) * cam.s, sy = y => H / 2 - (y - cam.cy) * cam.s, sl = l => l * cam.s;
  const x = w.x, psi = x[2], last = w.last;
  ctx.fillStyle = COL.sea; ctx.fillRect(0, 0, W, H);

  // grid
  const step = niceStep(70 / cam.s), x0 = cam.cx - W / 2 / cam.s, y0 = cam.cy - H / 2 / cam.s;
  ctx.lineWidth = 1;
  for (let gx = Math.floor(x0 / step) * step; gx < x0 + W / cam.s; gx += step) {
    ctx.strokeStyle = Math.abs(Math.round(gx / step) % 5) === 0 ? COL.gridMajor : COL.grid;
    ctx.beginPath(); ctx.moveTo(Math.round(sx(gx)) + 0.5, 0); ctx.lineTo(Math.round(sx(gx)) + 0.5, H); ctx.stroke();
  }
  for (let gy = Math.floor(y0 / step) * step; gy < y0 + H / cam.s; gy += step) {
    ctx.strokeStyle = Math.abs(Math.round(gy / step) % 5) === 0 ? COL.gridMajor : COL.grid;
    ctx.beginPath(); ctx.moveTo(0, Math.round(sy(gy)) + 0.5); ctx.lineTo(W, Math.round(sy(gy)) + 0.5); ctx.stroke();
  }
  if (c.key === 'unicycle') {   // arena walls (obstacles bounce here)
    const b = c.world;
    ctx.setLineDash([6, 6]); ctx.strokeStyle = 'rgba(148,163,184,0.32)';
    ctx.strokeRect(sx(b.xmin), sy(b.ymax), sl(b.xmax - b.xmin), sl(b.ymax - b.ymin)); ctx.setLineDash([]);
  }

  // constrained slots of the selected mode
  const slotInfo = new Map();
  if (last) {
    const sig = last.sigs[last.ksel], ng = S.cfg.Ng;
    last.slots.forEach((r, j) => {
      if (!r) return;
      // slots are [guard..., branch...]; branch slots hold the nearest obstacles
      const mm = S.cfg.method === 'mm', br = mm && j >= ng;
      const idx = br ? j - ng + 1 : mm ? j + 1 : (j >= ng ? j - ng + 1 : S.cfg.M + j + 1);
      slotInfo.set(r.o.id, { j, sig: sig[j], branch: br, idx });
    });
  }
  const R = S.model.Rof(x[3]);
  const useTC = S.cfg.method !== 'ed';

  // barrier zones: zero-sublevel set of h^sigma for the ego's current heading and speed
  if (L.zones) {
    for (const o of w.obs) {
      const si = slotInfo.get(o.id); if (!si) continue;
      const rad = o.r + c.Rs + c.bumper;
      let cx = o.x, cy = o.y, rr = rad, col = 'rgba(148,163,184,';
      if (useTC) {
        const a = psi - si.sig * HALF_PI;
        cx = o.x - R * Math.cos(a); cy = o.y - R * Math.sin(a); rr = rad + R;
        col = si.sig > 0 ? 'rgba(16,185,129,' : 'rgba(239,68,68,';
      }
      const g = ctx.createRadialGradient(sx(cx), sy(cy), sl(rr) * 0.98, sx(cx), sy(cy), sl(rr) * 1.25 + 6);
      g.addColorStop(0, col + '0.16)'); g.addColorStop(1, col + '0)');
      ctx.fillStyle = g; ctx.beginPath(); ctx.arc(sx(cx), sy(cy), sl(rr) * 1.25 + 6, 0, 2 * Math.PI); ctx.fill();
      ctx.fillStyle = col + '0.13)'; ctx.beginPath(); ctx.arc(sx(cx), sy(cy), sl(rr), 0, 2 * Math.PI); ctx.fill();
      ctx.setLineDash([5, 4]); ctx.strokeStyle = col + '0.75)'; ctx.lineWidth = 1.2; ctx.stroke(); ctx.setLineDash([]);
    }
  }

  // route and goal
  const g = w.goal;
  ctx.setLineDash([3, 6]); ctx.strokeStyle = 'rgba(250,204,21,0.28)'; ctx.lineWidth = 1.2;
  ctx.beginPath(); ctx.moveTo(sx(w.los.wp[0][0]), sy(w.los.wp[0][1])); ctx.lineTo(sx(g[0]), sy(g[1])); ctx.stroke(); ctx.setLineDash([]);
  star(ctx, sx(g[0]), sy(g[1]), 9, COL.goal);
  if (c.key === 'ship') {
    ctx.strokeStyle = 'rgba(250,204,21,0.3)'; ctx.beginPath(); ctx.arc(sx(g[0]), sy(g[1]), sl(c.goalTol), 0, 2 * Math.PI); ctx.stroke();
  }

  // obstacle predicted tracks over the horizon
  const Th = S.cfg.N * c.Ts, tmp = [0, 0];
  if (L.tracks) {
    ctx.setLineDash([2, 5]); ctx.lineWidth = 1.3; ctx.strokeStyle = COL.track;
    for (const o of w.obs) {
      if (o.kind === 'static') continue;
      ctx.beginPath();
      for (let k = 0; k <= 24; k++) { MMCore.predict(c, o, Th * k / 24, tmp); k ? ctx.lineTo(sx(tmp[0]), sy(tmp[1])) : ctx.moveTo(sx(tmp[0]), sy(tmp[1])); }
      ctx.stroke();
      ctx.save(); ctx.setLineDash([2, 3]); ctx.strokeStyle = 'rgba(253,224,71,0.3)';
      ctx.beginPath(); ctx.arc(sx(tmp[0]), sy(tmp[1]), sl(o.r), 0, 2 * Math.PI); ctx.stroke(); ctx.restore();
    }
    ctx.setLineDash([]);
  }

  // ego trail coloured by speed
  const tr = w.trail;
  ctx.lineWidth = 2.2; ctx.lineCap = 'round';
  for (let i = 1; i < tr.length; i++) {
    const f = Math.max(0, Math.min(1, tr[i][2] / c.sMax)), a = 0.15 + 0.6 * i / tr.length;
    ctx.strokeStyle = `rgba(${Math.round(14 + f * 2)},${Math.round(165 + f * 20)},${Math.round(233 - f * 104)},${a})`;
    ctx.beginPath(); ctx.moveTo(sx(tr[i - 1][0]), sy(tr[i - 1][1])); ctx.lineTo(sx(tr[i][0]), sy(tr[i][1])); ctx.stroke();
  }

  // candidate plans (fan) and the chosen plan
  if (last) {
    const n = c.nx, N = last.N;
    const path = X => { ctx.beginPath(); for (let i = 0; i <= N; i++) { const px = sx(X[i * n]), py = sy(X[i * n + 1]); i ? ctx.lineTo(px, py) : ctx.moveTo(px, py); } };
    if (L.ref && last.ref) {
      ctx.setLineDash([1, 5]); ctx.strokeStyle = COL.ref; ctx.lineWidth = 1.5; path(last.ref); ctx.stroke(); ctx.setLineDash([]);
    }
    if (L.fan && last.K > 1) {
      ctx.lineWidth = 1.4;
      for (let k = 0; k < last.K; k++) {
        if (k === last.ksel || !Number.isFinite(last.costs[k])) continue;
        if (last.viol[k]) { ctx.setLineDash([4, 4]); ctx.strokeStyle = 'rgba(239,68,68,0.35)'; }
        else { ctx.setLineDash([]); ctx.strokeStyle = 'rgba(14,165,233,0.42)'; }
        path(last.plans[k]); ctx.stroke();
      }
      ctx.setLineDash([]);
    }
    const Xs = last.plans[last.ksel];
    ctx.strokeStyle = COL.sel; ctx.lineWidth = 3; path(Xs); ctx.stroke();
    ctx.fillStyle = COL.sel;
    for (let i = 1; i <= N; i++) { ctx.beginPath(); ctx.arc(sx(Xs[i * n]), sy(Xs[i * n + 1]), 2.2, 0, 2 * Math.PI); ctx.fill(); }
  }

  // obstacles
  for (const o of w.obs) {
    const ox = sx(o.x), oy = sy(o.y), rr = Math.max(2, sl(o.r));
    ctx.fillStyle = o.kind === 'static' ? 'rgba(148,163,184,0.14)' : 'rgba(148,163,184,0.2)';
    ctx.beginPath(); ctx.arc(ox, oy, rr, 0, 2 * Math.PI); ctx.fill();
    ctx.strokeStyle = 'rgba(203,213,225,0.7)'; ctx.lineWidth = 1.2; ctx.stroke();
    if (c.key === 'unicycle') ped2D(ctx, ox, oy, o, cam.s, w.t);
    else if (o.kind === 'static' && rr > 6) {   // hatch: moored vessel or buoy area
      ctx.save(); ctx.beginPath(); ctx.arc(ox, oy, rr, 0, 2 * Math.PI); ctx.clip();
      ctx.strokeStyle = 'rgba(203,213,225,0.16)'; ctx.lineWidth = 1;
      for (let d = -rr; d < rr; d += 6) { ctx.beginPath(); ctx.moveTo(ox + d, oy - rr); ctx.lineTo(ox + d + 2 * rr, oy + rr); ctx.stroke(); }
      ctx.restore();
    }
    const sp = Math.hypot(o.vx, o.vy);
    if (c.key === 'ship' && o.kind !== 'static') {
      const hl = Math.max(9, sl(o.r * 0.55));
      hull(ctx, ox, oy, Math.atan2(o.vy, o.vx), hl, hl / 5.5, 'rgba(203,213,225,0.85)');
    }
    if (sp > 1e-6) {
      const k = (c.key === 'ship' ? 240 : 1.6) * cam.s;
      arrow(ctx, ox, oy, ox + o.vx * k, oy - o.vy * k, 'rgba(229,238,252,0.75)', 1.4);
    }
    const si = slotInfo.get(o.id);
    if (si) {
      const ring = rr + 5;
      ctx.lineWidth = 2;
      if (si.branch) { ctx.strokeStyle = COL.branch; ctx.setLineDash([]); }
      else { ctx.strokeStyle = COL.guard; ctx.setLineDash([5, 3]); }
      ctx.beginPath(); ctx.arc(ox, oy, ring, 0, 2 * Math.PI); ctx.stroke(); ctx.setLineDash([]);
      if (useTC) {   // passing side: the ego goes by on side sigma of this obstacle
        const a = -(psi - si.sig * HALF_PI);
        ctx.strokeStyle = si.sig > 0 ? COL.stbd : COL.port; ctx.lineWidth = 4;
        ctx.beginPath(); ctx.arc(ox, oy, ring + 4, a - 0.75, a + 0.75); ctx.stroke();
      }
      label(ctx, (si.branch ? 'B' : 'G') + si.idx, ox + ring * 0.72, oy - ring * 0.72 - 6, si.branch ? '#f0abfc' : '#fde68a');
    }
    const ov = w.overrides.get(o.id);
    if (ov) label(ctx, ov > 0 ? 'σ=+1 fixed' : 'σ=−1 fixed', ox - 40, oy + rr + 16, '#04120d', ov > 0 ? COL.stbd : COL.port);
  }

  // turning circles of the ego and clearance segments (TC-CBF view)
  const ex = sx(x[0]), ey = sy(x[1]);
  if (L.circles && R > 0) {
    for (const sg of [1, -1]) {
      const a = psi - sg * HALF_PI, cx = x[0] + R * Math.cos(a), cy = x[1] + R * Math.sin(a);
      const colr = sg > 0 ? COL.stbd : COL.port;
      ctx.strokeStyle = colr; ctx.lineWidth = 1.6; ctx.setLineDash([6, 4]);
      ctx.beginPath(); ctx.arc(sx(cx), sy(cy), sl(R), 0, 2 * Math.PI); ctx.stroke(); ctx.setLineDash([]);
      ctx.beginPath(); ctx.moveTo(sx(cx) - 4, sy(cy)); ctx.lineTo(sx(cx) + 4, sy(cy)); ctx.moveTo(sx(cx), sy(cy) - 4); ctx.lineTo(sx(cx), sy(cy) + 4); ctx.stroke();
    }
    if (useTC && S.pg === 'tccbf') {
      const near = w.obs.filter(o => slotInfo.has(o.id))
        .sort((p, q) => Math.hypot(p.x - x[0], p.y - x[1]) - Math.hypot(q.x - x[0], q.y - x[1])).slice(0, 2);
      for (const o of near) {
        const sg = slotInfo.get(o.id).sig, a = psi - sg * HALF_PI;
        const cx = x[0] + R * Math.cos(a), cy = x[1] + R * Math.sin(a);
        const h = MMCore.hval(x[0], x[1], psi, R, o.x, o.y, o.r + c.Rs + c.bumper, sg, true, null);
        ctx.strokeStyle = h >= 0 ? 'rgba(229,238,252,0.55)' : 'rgba(239,68,68,0.9)'; ctx.lineWidth = 1.2;
        ctx.beginPath(); ctx.moveTo(sx(cx), sy(cy)); ctx.lineTo(sx(o.x), sy(o.y)); ctx.stroke();
        const mx = (sx(cx) + sx(o.x)) / 2, my = (sy(cy) + sy(o.y)) / 2;
        label(ctx, `h${sg > 0 ? '⁺' : '⁻'}=${S.fmtLen(h)}`, mx + 4, my, h >= 0 ? COL.text : '#fecaca');
      }
    }
  }

  // ego vehicle with its safety radius
  ctx.setLineDash([4, 4]); ctx.strokeStyle = 'rgba(56,189,248,0.55)'; ctx.lineWidth = 1.2;
  ctx.beginPath(); ctx.arc(ex, ey, Math.max(3, sl(c.Rs)), 0, 2 * Math.PI); ctx.stroke(); ctx.setLineDash([]);
  if (c.key === 'ship') {
    const len = Math.max(14, sl(c.L)), beam = Math.max(4, sl(c.B));
    hull(ctx, ex, ey, psi, len, beam, COL.ego, '#38bdf8');
  } else {   // wheeled robot seen from above: base, wheels, lidar head, front light bar
    ctx.save(); ctx.translate(ex, ey); ctx.rotate(-psi); ctx.scale(cam.s, cam.s);
    ctx.fillStyle = '#1e293b'; ctx.fillRect(-0.085, 0.225, 0.17, 0.055); ctx.fillRect(-0.085, -0.28, 0.17, 0.055);
    ctx.fillStyle = COL.ego; ctx.beginPath(); ctx.arc(0, 0, 0.265, 0, 2 * Math.PI); ctx.fill();
    ctx.strokeStyle = '#38bdf8'; ctx.lineWidth = 0.03; ctx.stroke();
    ctx.fillStyle = '#1e293b'; ctx.beginPath(); ctx.arc(-0.03, 0, 0.1, 0, 2 * Math.PI); ctx.fill();
    ctx.fillStyle = '#38bdf8'; ctx.fillRect(0.21, -0.11, 0.045, 0.22);
    ctx.restore();
  }

  // add-obstacle drag preview
  const d = S.drag;
  if (d && d.type === 'add') {
    const rr = sl(d.r);
    ctx.setLineDash([4, 3]); ctx.strokeStyle = 'rgba(253,224,71,0.8)'; ctx.lineWidth = 1.4;
    ctx.beginPath(); ctx.arc(sx(d.x), sy(d.y), rr, 0, 2 * Math.PI); ctx.stroke(); ctx.setLineDash([]);
    arrow(ctx, sx(d.x), sy(d.y), sx(d.x2), sy(d.y2), 'rgba(253,224,71,0.9)', 2);
  }

  // scale bar
  const sb = niceStep(110 / cam.s), bw = sb * cam.s, bx = W - bw - 16, by = H - 18;
  ctx.strokeStyle = 'rgba(229,238,252,0.7)'; ctx.lineWidth = 2;
  ctx.beginPath(); ctx.moveTo(bx, by - 5); ctx.lineTo(bx, by); ctx.lineTo(bx + bw, by); ctx.lineTo(bx + bw, by - 5); ctx.stroke();
  ctx.font = '500 12px "IBM Plex Mono", monospace'; ctx.fillStyle = COL.text; ctx.textAlign = 'center'; ctx.textBaseline = 'bottom';
  ctx.fillText(S.fmtLen(sb), bx + bw / 2, by - 6); ctx.textAlign = 'left';
}

// pedestrian seen from above, in metres after scaling; feet and arms alternate with the walk phase
const PED_CLOTH = ['#5b6b7f', '#7a6a8a', '#3f6a8a', '#8b6f5a', '#6d7f6a', '#7c5f5f', '#52606d', '#8a7f6d', '#5f6f8f', '#6b7280'];
const PED_SKIN = ['#e0b899', '#c99a77', '#a87452', '#f1c9a5', '#8d5a3b'];
function ped2D(ctx, x, y, o, s, t) {
  const sp = Math.hypot(o.vx, o.vy), hd = sp > 0.03 ? Math.atan2(o.vy, o.vx) : (o.id * 2.1) % (2 * Math.PI);
  const st = sp > 0.03 ? 0.13 * Math.sin(t * sp * 2 * Math.PI / 1.25 + o.id * 1.7) * Math.min(1, sp / 0.45) : 0;
  const blob = (cx, cy, rx, ry) => { ctx.beginPath(); ctx.ellipse(cx, cy, rx, ry, 0, 0, 2 * Math.PI); ctx.fill(); };
  ctx.save(); ctx.translate(x, y); ctx.rotate(-hd); ctx.scale(s, s);
  ctx.fillStyle = '#1f2937'; blob(0.04 + st, 0.09, 0.08, 0.045); blob(0.04 - st, -0.09, 0.08, 0.045);
  ctx.fillStyle = PED_CLOTH[o.id % PED_CLOTH.length];
  blob(-st * 0.6, 0.245, 0.055, 0.05); blob(st * 0.6, -0.245, 0.055, 0.05); blob(0, 0, 0.12, 0.22);
  ctx.fillStyle = PED_SKIN[(o.id * 7) % PED_SKIN.length]; blob(0.02, 0, 0.1, 0.1);
  ctx.fillStyle = '#17171c'; ctx.beginPath(); ctx.arc(0.0, 0, 0.09, HALF_PI, 3 * HALF_PI); ctx.fill();
  ctx.restore();
}

function star(ctx, x, y, r, color) {
  ctx.save(); ctx.translate(x, y); ctx.beginPath();
  for (let i = 0; i < 10; i++) { const a = -HALF_PI + i * Math.PI / 5, q = i % 2 ? r * 0.45 : r; ctx.lineTo(q * Math.cos(a), q * Math.sin(a)); }
  ctx.closePath(); ctx.fillStyle = color; ctx.shadowColor = 'rgba(250,204,21,0.6)'; ctx.shadowBlur = 10; ctx.fill(); ctx.restore();
}

window.PGRender = { drawScene, niceStep, COL };
})();

/* Three.js views: a plaza with walking pedestrians for the robot case, and open sea with traffic
 * ships for the ship case. The planner's geometry (plans, turning circles, barrier zones, passing
 * sides) is drawn on the floor or the water. Reads the app state S; never mutates the simulation.
 * World (x, y) maps to three (x, h, -y); the robot and every ship face local +x. */
(function () {
'use strict';
const API = { ok: false };
window.PG3D = API;
const T = window.THREE;
if (!T) return;

const HALF_PI = Math.PI / 2, TAU = 2 * Math.PI;
const wrap = a => Math.atan2(Math.sin(a), Math.cos(a));
const clamp = (v, a, b) => (v < a ? a : v > b ? b : v);
const HEX = { sel: 0xf2711c, cand: 0x0ea5e9, viol: 0xef4444, port: 0xef4444, stbd: 0x10b981, branch: 0xd946ef, guard: 0xca8a04, track: 0xfde047, goal: 0xfacc15, accent: 0x38bdf8 };
const CLOTH = [0x5b6b7f, 0x7a6a8a, 0x3f6a8a, 0x8b6f5a, 0x6d7f6a, 0x7c5f5f, 0x52606d, 0x8a7f6d, 0x5f6f8f, 0x6b7280];
const SKIN = [0xe0b899, 0xc99a77, 0xa87452, 0xf1c9a5, 0x8d5a3b];
const PANTS = [0x1f2937, 0x27303f, 0x2f2a26, 0x1e293b, 0x3b3f4a];
const HULLS = [0x3b4a5e, 0x5a3d3d, 0x2f4a3f, 0x4a4a52, 0x5b4a35, 0x34435a];
const BOXES = [0x8b5e3c, 0x3f6a8a, 0x7c5f5f, 0x5b6b7f, 0x6d7f6a, 0xa3824a, 0x6b4f7a];
// overlay heights above the floor or water, in units of the case's style.y
const Z = { wake: 1, zone: 3, disc: 4, edge: 5, ring: 7, arc: 9, route: 10, rs: 11, trail: 12, ref: 15, tc: 16, cand: 20, track: 20, seg: 22, ghost: 22, sel: 30, dots: 40 };
const STYLE = {
  unicycle: { y: 0.001, cand: 0.045, sel: 0.11, stage: 0.13, track: 0.075, trail: 0.05, ref: 0.025, route: 0.02, seg: 0.025, arrow: 0.04,
    ring: [0.07, 0.115, 0.16, 0.24], edge: 0.025, rsW: 0.035, dot: 0.05, halo: 0.75, labelH: 2.0, hLabH: 0.1, look: 0.3,
    goal: [0.35, 1.8, 0.03, 0.12], cone: [0.08, 0.22], near: 0.1, far: 200, fog: [26, 55], bg: 0x040912, zoom: [2.5, 45],
    orbit: { tx: 0, ty: 0, r: 14.5, az: -HALF_PI - 0.28, el: 0.86, track: false }, follow: { r: 7.5, el: 0.5, lead: 1.2 } },
  ship: { y: 0.4, cand: 16, sel: 40, stage: 55, track: 34, trail: 22, ref: 10, route: 10, seg: 12, arrow: 25,
    ring: [35, 65, 90, 135], edge: 14, rsW: 18, dot: 25, halo: 650, labelH: 170, hLabH: 20, look: 45,
    goal: [600, 380, 10, 45], cone: [70, 200], near: 50, far: 90000, fog: [16000, 46000], bg: 0x06101d, zoom: [600, 40000],
    orbit: { tx: 0, ty: 0, r: 9500, az: -HALF_PI - 0.35, el: 0.62, track: true }, follow: { r: 2600, el: 0.3, lead: 500 } },
};

let renderer, host, labelsEl, raycaster, ndc, V, CASES, cur = null, W = 800, H = 450, lastSimT = 0;
const G = {}, worlds = {};
const buf = new Float32Array(2 * 64), trackBuf = new Float32Array(2 * 1200), trailBuf = new Float32Array(2 * 700);

// ------------------------------------------------------------------ helpers
function ringGeo(inner, outer, ranges, k) {
  const pos = [], idx = [];
  for (const [a0, a1] of ranges) {
    const segs = Math.max(2, Math.ceil((a1 - a0) * (k || 20))), base = pos.length / 3;
    for (let s = 0; s <= segs; s++) {
      const a = a0 + (a1 - a0) * s / segs, c = Math.cos(a), sn = Math.sin(a);
      pos.push(inner * c, 0, -inner * sn, outer * c, 0, -outer * sn);
    }
    for (let s = 0; s < segs; s++) { const q = base + 2 * s; idx.push(q, q + 1, q + 2, q + 1, q + 3, q + 2); }
  }
  const g = new T.BufferGeometry();
  g.setAttribute('position', new T.Float32BufferAttribute(pos, 3)); g.setIndex(idx);
  return g;
}
const dashes = (n, duty) => Array.from({ length: n }, (_, i) => [i * TAU / n, (i + duty) * TAU / n]);
function flat(color, opacity, additive) {
  return new T.MeshBasicMaterial({ color, transparent: true, opacity, depthWrite: false, side: T.DoubleSide,
    polygonOffset: true, polygonOffsetFactor: -1, polygonOffsetUnits: -4, blending: additive ? T.AdditiveBlending : T.NormalBlending });
}
function canvasTex(size, draw) {
  const c = document.createElement('canvas'); c.width = c.height = size; draw(c.getContext('2d'), size);
  return new T.CanvasTexture(c);
}
const glowTex = rgb => canvasTex(128, (g, s) => {
  const gr = g.createRadialGradient(s / 2, s / 2, 0, s / 2, s / 2, s / 2);
  gr.addColorStop(0, `rgba(${rgb},1)`); gr.addColorStop(1, `rgba(${rgb},0)`); g.fillStyle = gr; g.fillRect(0, 0, s, s);
});
function gridTex(lineA, borderA) {
  return canvasTex(512, (g, s) => {
    g.strokeStyle = `rgba(148,163,184,${lineA})`; g.lineWidth = 2;
    for (let i = 1; i < 5; i++) { g.beginPath(); g.moveTo(i * s / 5, 0); g.lineTo(i * s / 5, s); g.moveTo(0, i * s / 5); g.lineTo(s, i * s / 5); g.stroke(); }
    g.strokeStyle = `rgba(148,163,184,${borderA})`; g.lineWidth = 3; g.strokeRect(1.5, 1.5, s - 3, s - 3);
  });
}

class Ribbon {   // flat strip along a polyline, lying at height h
  constructor(scene, max, mat, h) {
    this.max = max; this.h = h; this.pos = new Float32Array(max * 6);
    const g = new T.BufferGeometry(), idx = [];
    g.setAttribute('position', new T.BufferAttribute(this.pos, 3));
    for (let i = 0; i < max - 1; i++) { const a = 2 * i; idx.push(a, a + 1, a + 2, a + 1, a + 3, a + 2); }
    g.setIndex(idx); this.g = g;
    this.mesh = new T.Mesh(g, mat); this.mesh.frustumCulled = false; this.mesh.visible = false; scene.add(this.mesh);
  }
  set(p, n, w) {
    n = Math.min(n, this.max); const P = this.pos;
    for (let i = 0; i < n; i++) {
      const a = Math.max(0, i - 1), b = Math.min(n - 1, i + 1);
      let tx = p[2 * b] - p[2 * a], ty = p[2 * b + 1] - p[2 * a + 1]; const L = Math.hypot(tx, ty) || 1;
      tx /= L; ty /= L;
      const nx = -ty * w / 2, ny = tx * w / 2;
      P[6 * i] = p[2 * i] + nx; P[6 * i + 1] = this.h; P[6 * i + 2] = -(p[2 * i + 1] + ny);
      P[6 * i + 3] = p[2 * i] - nx; P[6 * i + 4] = this.h; P[6 * i + 5] = -(p[2 * i + 1] - ny);
    }
    this.g.attributes.position.needsUpdate = true;
    this.g.setDrawRange(0, Math.max(0, (n - 1) * 6)); this.mesh.visible = n > 1;
  }
}
function makeDots(scene, max, color, size) {
  const g = new T.BufferGeometry(), pos = new Float32Array(max * 3);
  g.setAttribute('position', new T.BufferAttribute(pos, 3)); g.setDrawRange(0, 0);
  const m = new T.PointsMaterial({ color, size, sizeAttenuation: true, map: G.dot, alphaTest: 0.4, transparent: true, depthWrite: false });
  const pts = new T.Points(g, m); pts.frustumCulled = false; scene.add(pts);
  return { pts, pos, g, max };
}
function setDots(d, p, n, h) {
  n = Math.min(n, d.max);
  for (let i = 0; i < n; i++) { d.pos[3 * i] = p[2 * i]; d.pos[3 * i + 1] = h; d.pos[3 * i + 2] = -p[2 * i + 1]; }
  d.g.attributes.position.needsUpdate = true; d.g.setDrawRange(0, n);
}

// ------------------------------------------------------------------ agents: shared floor/water decoration
function newAgent(o) { return { grp: new T.Group(), body: new T.Group(), meshes: [], own: [], mats: [], r: o.r, kind: o.kind, ph: (o.id * 1.7) % TAU, hd: Math.atan2(o.vy, o.vx) || o.id * 2.1 }; }
function decorate(wc, p, o) {
  const st = wc.st, r = o.r, R = st.ring, y = st.y, hatch = wc.key === 'ship' && o.kind === 'static';
  const dm = flat(0x94a3b8, hatch ? 0.4 : 0.11); if (hatch) dm.map = G.hatch;
  const disc = new T.Mesh(G.disc, dm); disc.scale.setScalar(r); disc.position.y = Z.disc * y; disc.userData.id = o.id;
  p.grp.add(disc); p.meshes.push(disc); p.mats.push(dm);
  const mk = (geo, m, z) => { p.own.push(geo); p.mats.push(m); const ms = new T.Mesh(geo, m); ms.position.y = z * y; p.grp.add(ms); return ms; };
  mk(ringGeo(r - st.edge, r, [[0, TAU]]), flat(0xcbd5e1, 0.5), Z.edge);
  p.ring = mk(ringGeo(r + R[0], r + R[1], [[0, TAU]]), flat(HEX.branch, 0.95), Z.ring);
  p.ringD = mk(ringGeo(r + R[0], r + R[1], dashes(16, 0.6)), flat(HEX.guard, 0.95), Z.ring);
  p.arc = mk(ringGeo(r + R[2], r + R[3], [[-0.75, 0.75]]), flat(HEX.stbd, 0.95), Z.arc);
  p.lab = document.createElement('div'); p.lab.className = 'lab3d'; labelsEl.appendChild(p.lab);
  p.grp.add(p.body); wc.scene.add(p.grp);
}
function dropAgent(wc, id) {
  const p = wc.agents.get(id); if (!p) return;
  wc.scene.remove(p.grp); p.own.forEach(g => g.dispose()); p.mats.forEach(m => m.dispose()); p.lab.remove(); wc.agents.delete(id);
}

// ------------------------------------------------------------------ plaza (robot case)
function makePed(wc, o) {
  const p = newAgent(o), id = o.id, body = p.body;
  const mat = (c, r) => { const m = new T.MeshStandardMaterial({ color: c, roughness: r }); p.mats.push(m); return m; };
  const mC = mat(CLOTH[id % CLOTH.length], 0.85), mS = mat(SKIN[(id * 7) % SKIN.length], 0.7), mP = mat(PANTS[(id * 3) % PANTS.length], 0.9), mH = mat(0x17171c, 0.95);
  const put = (parent, geo, m, x, yy, z) => {
    const ms = new T.Mesh(geo, m); ms.position.set(x, yy, z); ms.castShadow = true; ms.userData.id = id; parent.add(ms); p.meshes.push(ms); return ms;
  };
  p.legs = []; p.arms = [];
  for (const sd of [-1, 1]) {
    const hip = new T.Group(); hip.position.set(0, 0.86, sd * 0.1); body.add(hip);
    put(hip, G.leg, mP, 0, -0.42, 0); put(hip, G.foot, mP, 0.05, -0.83, 0); p.legs.push(hip);
    const sh = new T.Group(); sh.position.set(0, 1.4, sd * 0.245); body.add(sh);
    put(sh, G.arm, mC, 0, -0.29, 0); put(sh, G.hand, mS, 0, -0.6, 0); p.arms.push(sh);
  }
  put(body, G.torso, mC, 0, 1.15, 0).scale.set(0.62, 1, 1);
  put(body, G.head, mS, 0.01, 1.6, 0); put(body, G.hair, mH, -0.012, 1.615, 0);
  decorate(wc, p, o);
  return p;
}
function walk(p, o, dts, dtWall) {   // walk cycle driven by simulated time
  const sp = Math.hypot(o.vx, o.vy);
  if (sp > 0.03) p.hd += wrap(Math.atan2(o.vy, o.vx) - p.hd) * Math.min(1, 10 * dtWall);
  p.body.rotation.y = p.hd;
  p.ph += dts * sp * TAU / 1.25;
  const a = Math.min(1, sp / 0.45) * 0.5, s1 = Math.sin(p.ph);
  p.legs[0].rotation.z = a * s1; p.legs[1].rotation.z = -a * s1;
  p.arms[0].rotation.z = -0.7 * a * s1; p.arms[1].rotation.z = 0.7 * a * s1;
  p.body.position.y = 0.025 * a * Math.abs(Math.cos(p.ph));
}
function makeRobot() {
  const g = new T.Group();
  const shell = new T.MeshStandardMaterial({ color: 0xe5eefc, roughness: 0.35, metalness: 0.25 });
  const dark = new T.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.6 });
  const glow = new T.MeshStandardMaterial({ color: 0x38bdf8, emissive: 0x38bdf8, emissiveIntensity: 1.3 });
  const add = (geo, mat, x, y, z, shadow) => { const m = new T.Mesh(geo, mat); m.position.set(x, y, z); m.castShadow = !!shadow; g.add(m); return m; };
  add(new T.CylinderGeometry(0.265, 0.285, 0.24, 36), shell, 0, 0.2, 0, true);
  add(new T.CylinderGeometry(0.2, 0.25, 0.06, 36), dark, 0, 0.35, 0, true);
  const skirt = add(new T.TorusGeometry(0.283, 0.016, 8, 56), glow, 0, 0.11, 0); skirt.rotation.x = HALF_PI;
  for (const sd of [-1, 1]) { const wh = add(new T.CylinderGeometry(0.085, 0.085, 0.05, 20), dark, 0, 0.085, sd * 0.255, true); wh.rotation.x = HALF_PI; }
  add(new T.CylinderGeometry(0.04, 0.05, 0.4, 14), shell, -0.03, 0.56, 0, true);
  add(new T.CylinderGeometry(0.1, 0.1, 0.08, 28), dark, -0.03, 0.79, 0, true);
  const lid = add(new T.TorusGeometry(0.1, 0.012, 6, 36), glow, -0.03, 0.79, 0); lid.rotation.x = HALF_PI;
  add(new T.BoxGeometry(0.04, 0.06, 0.22), glow, 0.27, 0.24, 0);
  return g;
}
function buildPlaza(wc) {
  const s = wc.scene, c = wc.c;
  s.add(new T.HemisphereLight(0xc8d8ff, 0x101826, 0.9)); s.add(new T.AmbientLight(0x3a4a66, 0.35));
  const key = new T.DirectionalLight(0xffffff, 0.95);
  key.position.set(-5, 14, 7); key.castShadow = true; key.shadow.mapSize.set(2048, 2048); key.shadow.bias = -0.0006;
  Object.assign(key.shadow.camera, { left: -14, right: 14, top: 11, bottom: -11, near: 1, far: 40 });
  s.add(key); s.add(key.target);
  const tex = canvasTex(512, (g, z) => {
    const u = z / 5;
    for (let i = 0; i < 5; i++) for (let j = 0; j < 5; j++) {
      const v = (i * 7 + j * 13) % 5; g.fillStyle = `rgb(${15 + v},${22 + v},${36 + 2 * v})`; g.fillRect(i * u, j * u, u, u);
    }
    g.strokeStyle = 'rgba(148,163,184,0.17)'; g.lineWidth = 2;
    for (let i = 0; i <= 5; i++) { g.beginPath(); g.moveTo(i * u, 0); g.lineTo(i * u, z); g.moveTo(0, i * u); g.lineTo(z, i * u); g.stroke(); }
    g.strokeStyle = 'rgba(148,163,184,0.32)'; g.lineWidth = 3; g.strokeRect(1.5, 1.5, z - 3, z - 3);
  });
  tex.wrapS = tex.wrapT = T.RepeatWrapping; tex.repeat.set(14, 10); tex.anisotropy = Math.min(8, renderer.capabilities.getMaxAnisotropy());
  const floor = new T.Mesh(new T.PlaneGeometry(70, 50).rotateX(-HALF_PI), new T.MeshStandardMaterial({ map: tex, roughness: 0.92 }));
  floor.receiveShadow = true; s.add(floor);
  const b = c.world, wx = b.xmax - b.xmin, wy = b.ymax - b.ymin, mx = (b.xmin + b.xmax) / 2, my = (b.ymin + b.ymax) / 2;
  const plaza = new T.Mesh(new T.PlaneGeometry(wx, wy).rotateX(-HALF_PI), flat(0x1e3a5f, 0.16)); plaza.position.set(mx, 0.002, -my); s.add(plaza);
  const curbM = new T.MeshStandardMaterial({ color: 0x2b3648, roughness: 0.7, emissive: 0x06202e });
  [[wx + 0.24, 0.1, mx, b.ymin - 0.06], [wx + 0.24, 0.1, mx, b.ymax + 0.06], [0.1, wy + 0.24, b.xmin - 0.06, my], [0.1, wy + 0.24, b.xmax + 0.06, my]]
    .forEach(([sx, sy, x, y]) => { const m = new T.Mesh(new T.BoxGeometry(sx, 0.12, sy), curbM); m.position.set(x, 0.06, -y); m.receiveShadow = true; s.add(m); });
  const postM = new T.MeshStandardMaterial({ color: 0x1f2937, roughness: 0.6 }), bulbM = new T.MeshBasicMaterial({ color: 0xffe2b0 });
  const pool = flat(0xffd6a0, 0.2, true); pool.map = glowTex('255,214,160');
  for (const x of [-9, -3, 3, 9]) {   // lamps on the far side only, so none stands in front of the plaza
    const y = b.ymax + 1.0;
    const p = new T.Mesh(new T.CylinderGeometry(0.045, 0.06, 2.6, 10), postM); p.position.set(x, 1.3, -y); p.castShadow = true; s.add(p);
    const bl = new T.Mesh(new T.SphereGeometry(0.13, 14, 10), bulbM); bl.position.set(x, 2.65, -y); s.add(bl);
    const pl = new T.Mesh(G.disc, pool); pl.scale.setScalar(2.4); pl.position.set(x, 0.003, -y); s.add(pl);
  }
  wc.ego = makeRobot(); s.add(wc.ego);
  wc.makeAgent = o => makePed(wc, o);
  wc.updateAgent = walk;
  wc.updateEgo = (x) => { wc.ego.position.set(x[0], 0, -x[1]); wc.ego.rotation.y = x[2]; };
}

// ------------------------------------------------------------------ sea (ship case)
function hullGeo(L, B, Hh) {
  const s = new T.Shape(), a = L / 2, b = B / 2;
  s.moveTo(a, 0);
  s.quadraticCurveTo(a * 0.8, b, a * 0.55, b);
  s.lineTo(-a * 0.9, b); s.quadraticCurveTo(-a, b, -a, b * 0.62);
  s.lineTo(-a, -b * 0.62); s.quadraticCurveTo(-a, -b, -a * 0.9, -b);
  s.lineTo(a * 0.55, -b); s.quadraticCurveTo(a * 0.8, -b, a, 0);
  return new T.ExtrudeGeometry(s, { depth: Hh, bevelEnabled: false, curveSegments: 10 }).rotateX(-HALF_PI);
}
function shipModel(p, L, B, opt) {
  const g = p.body, a = L / 2, Hh = opt.free, supH = opt.supH, sx = -a + 0.1 * L;
  const M = (color, rough) => { const m = new T.MeshStandardMaterial({ color, roughness: rough || 0.65, metalness: 0.15 }); p.mats.push(m); return m; };
  const add = (geo, mat, x, y, z) => {
    p.own.push(geo); const ms = new T.Mesh(geo, mat); ms.position.set(x, y, z); ms.userData.id = p.id; g.add(ms); p.meshes.push(ms); return ms;
  };
  add(hullGeo(L, B, Hh), [M(opt.deck, 0.85), M(opt.hull)], 0, 0, 0);
  const white = M(0xe5e7eb, 0.5);
  add(new T.BoxGeometry(0.11 * L, supH, 0.8 * B), white, sx, Hh + supH / 2, 0);
  add(new T.BoxGeometry(0.035 * L, 0.07 * supH, 1.08 * B), white, sx + 0.035 * L, Hh + supH * 0.96, 0);
  add(new T.CylinderGeometry(0.02 * L, 0.024 * L, 0.5 * supH, 14), M(opt.funnel), sx - 0.045 * L, Hh + supH * 1.05, 0);
  if (opt.forecastle) add(new T.BoxGeometry(0.08 * L, Hh * 0.35, 0.72 * B), M(opt.deck, 0.85), a - 0.12 * L, Hh * 1.17, 0);
  if (opt.pipe) add(new T.BoxGeometry(0.62 * L, 0.012 * L, 0.05 * B), M(0x9aa5b1), 0.06 * L, Hh + 0.006 * L, 0);
  if (opt.cargo) {
    const n = 5, span = 0.7 * L, x0 = -a + 0.2 * L, bl = span / n * 0.86;
    for (let i = 0; i < n; i++) {
      const hh = opt.boxH * (0.6 + 0.4 * ((i * 37 + p.id) % 5) / 4);
      add(new T.BoxGeometry(bl, hh, 0.86 * B), M(BOXES[(p.id + i * 3) % BOXES.length], 0.8), x0 + (i + 0.5) * span / n, Hh + hh / 2, 0);
    }
  }
  const light = (mat, x, y, z) => { const s = new T.Sprite(mat); s.position.set(x, y, z); s.scale.set(0.014, 0.014, 1); g.add(s); };
  if (opt.lights) {   // sidelights: port red on local -z, starboard green on +z; white masthead
    light(G.lightR, sx + 0.04 * L, Hh + supH * 0.96, -0.56 * B); light(G.lightG, sx + 0.04 * L, Hh + supH * 0.96, 0.56 * B);
    light(G.lightW, a - 0.28 * L, Hh + supH * 1.25, 0);
  } else light(G.lightW, 0, Hh + supH * 1.2, 0);   // anchor light
  if (opt.wake) {
    const wk = new T.Mesh(G.wake, G.wakeMat); wk.position.set(-a, Z.wake * 0.4, 0); wk.scale.set(1, 1, B); g.add(wk); p.wake = wk;
  }
}
function makeShip(wc, o) {
  const p = newAgent(o); p.id = o.id;
  if (o.kind === 'static') {
    const L = clamp(0.55 * o.r, 120, 260), B = L / 5.8;
    shipModel(p, L, B, { free: 0.07 * L, deck: 0x6b7280, hull: 0x4b5563, supH: 0.1 * L, funnel: 0x1f2937 });
  } else {
    const L = clamp(0.62 * o.r, 180, 380), B = L / 6.3;
    shipModel(p, L, B, { free: 0.06 * L, deck: 0x6b7280, hull: HULLS[o.id % HULLS.length], supH: 0.11 * L, funnel: 0x1f2937, cargo: true, boxH: 0.06 * L, lights: true, wake: true });
  }
  decorate(wc, p, o);
  return p;
}
function sail(p, o) {
  const sp = Math.hypot(o.vx, o.vy);
  if (sp > 1e-3) p.hd = Math.atan2(o.vy, o.vx);
  p.body.rotation.y = p.hd;
  if (p.wake) { p.wake.scale.x = 75 * sp; p.wake.visible = sp > 0.2; }
}
function waterNormals() {
  const n = 256, c = document.createElement('canvas'); c.width = c.height = n;
  const g = c.getContext('2d'), img = g.createImageData(n, n), d = img.data;
  const waves = [[2, 3, 1], [5, -2, 0.6], [-3, 7, 0.4], [9, 4, 0.22], [-7, -5, 0.18], [13, -9, 0.1]];
  for (let j = 0; j < n; j++) for (let i = 0; i < n; i++) {
    let hx = 0, hy = 0; const u = i / n, v = j / n;
    for (const [a, b, A] of waves) { const cs = Math.cos(TAU * (a * u + b * v) + 7 * A) * A * TAU; hx += cs * a; hy += cs * b; }
    let nx = -hx * 0.012, ny = -hy * 0.012, nz = 1; const L = Math.hypot(nx, ny, nz); nx /= L; ny /= L; nz /= L;
    const k = 4 * (j * n + i); d[k] = (nx * 0.5 + 0.5) * 255; d[k + 1] = (ny * 0.5 + 0.5) * 255; d[k + 2] = (nz * 0.5 + 0.5) * 255; d[k + 3] = 255;
  }
  g.putImageData(img, 0, 0);
  const t = new T.CanvasTexture(c); t.wrapS = t.wrapT = T.RepeatWrapping; return t;
}
function buildSea(wc) {
  const s = wc.scene, c = wc.c;
  s.add(new T.HemisphereLight(0xbcd2f5, 0x061220, 0.85)); s.add(new T.AmbientLight(0x30425e, 0.4));
  const moon = new T.DirectionalLight(0xdfe9ff, 1.05); moon.position.set(-400, 550, -750); s.add(moon);
  const nm = waterNormals(); nm.repeat.set(150, 116.7); wc.waterTex = nm;
  const water = new T.Mesh(new T.PlaneGeometry(90000, 70000).rotateX(-HALF_PI),
    new T.MeshStandardMaterial({ color: 0x0a2640, roughness: 0.55, metalness: 0.1, normalMap: nm, normalScale: new T.Vector2(0.3, 0.3) }));
  s.add(water);
  const gt = gridTex(0.13, 0.3); gt.wrapS = gt.wrapT = T.RepeatWrapping; gt.repeat.set(18, 14);
  const gm = flat(0xffffff, 0.8); gm.map = gt;
  const grid = new T.Mesh(new T.PlaneGeometry(90000, 70000).rotateX(-HALF_PI), gm); grid.position.y = 0.3; s.add(grid);
  const ego = new T.Group(), e = { id: -1, body: ego, meshes: [], own: [], mats: [] };
  shipModel(e, c.L, c.B, { free: 24, deck: 0x7b8798, hull: 0xdbe5f3, supH: 40, funnel: 0x38bdf8, forecastle: true, pipe: true, lights: true, wake: true });
  wc.ego = ego; wc.egoParts = e; s.add(ego);
  wc.makeAgent = o => makeShip(wc, o);
  wc.updateAgent = sail;
  wc.updateEgo = (x) => {
    ego.position.set(x[0], 0, -x[1]);
    ego.rotation.set(clamp(0.6 * x[3] * x[4], -0.06, 0.06), x[2], 0, 'YXZ');   // heel outward in a turn
    if (e.wake) e.wake.scale.x = 75 * x[3];
  };
}

// ------------------------------------------------------------------ overlays shared by both worlds
function buildOverlays(wc) {
  const s = wc.scene, st = wc.st, y = st.y, c = wc.c, O = wc.ov = {}, dash = wc.key === 'ship' ? G.dashThin : G.dash;
  const halo = flat(HEX.accent, wc.key === 'ship' ? 0.3 : 0.45, true); halo.map = G.halo;
  const glow = new T.Mesh(G.disc, halo); glow.scale.setScalar(st.halo); glow.position.y = Z.disc * y; wc.ego.add(glow);
  O.rs = new T.Mesh(ringGeo(c.Rs, c.Rs + st.rsW, [[0, TAU]]), flat(HEX.accent, 0.9)); s.add(O.rs);
  O.tcS = new T.Mesh(dash, flat(HEX.stbd, 0.95)); O.tcP = new T.Mesh(dash, flat(HEX.port, 0.95));
  O.cS = new T.Mesh(G.disc, flat(HEX.stbd, 0.95)); O.cP = new T.Mesh(G.disc, flat(HEX.port, 0.95));
  O.cS.scale.setScalar(st.dot); O.cP.scale.setScalar(st.dot);
  [O.tcS, O.tcP, O.cS, O.cP].forEach(m => s.add(m));
  O.zones = [];
  for (let i = 0; i < 12; i++) {
    const z = { disc: new T.Mesh(G.disc, flat(HEX.stbd, 0.13)), edge: new T.Mesh(dash, flat(HEX.stbd, 0.8)) };
    s.add(z.disc); s.add(z.edge); O.zones.push(z);
  }
  O.candMat = flat(HEX.cand, 0.6); O.violMat = flat(HEX.viol, 0.45);
  O.cands = []; for (let k = 0; k < 32; k++) O.cands.push(new Ribbon(s, 64, O.candMat, (Z.cand + k * 0.2) * y));
  O.chosen = new Ribbon(s, 64, flat(HEX.sel, 0.95), Z.sel * y); O.stage = makeDots(s, 64, HEX.sel, st.stage);
  O.ref = new Ribbon(s, 64, flat(0xe5eefc, 0.3), Z.ref * y);
  O.trail = new Ribbon(s, 700, flat(0x0ea5e9, 0.35), Z.trail * y);
  O.route = new Ribbon(s, 2, flat(HEX.goal, 0.22), Z.route * y);
  O.track = makeDots(s, 1200, HEX.track, st.track);
  const [gr, colH, colR, topR] = st.goal;
  O.goal = new T.Group();
  const gm = new T.Mesh(ringGeo(gr - 3 * st.edge, gr, wc.key === 'ship' ? dashes(28, 0.6) : [[0, TAU]]), flat(HEX.goal, 0.9)); gm.position.y = Z.ring * y; O.goal.add(gm);
  const gd = new T.Mesh(G.disc, flat(HEX.goal, 0.1)); gd.scale.setScalar(gr); gd.position.y = Z.disc * y; O.goal.add(gd);
  const col = new T.Mesh(new T.CylinderGeometry(colR, colR, colH, 10), new T.MeshBasicMaterial({ color: HEX.goal, transparent: true, opacity: 0.55 }));
  col.position.y = colH / 2; O.goal.add(col);
  const top = new T.Mesh(new T.OctahedronGeometry(topR), new T.MeshBasicMaterial({ color: HEX.goal })); top.position.y = colH + topR; O.goal.add(top);
  s.add(O.goal);
  O.gRing = new T.Mesh(dash, flat(HEX.track, 0.9)); s.add(O.gRing);
  O.gArrow = new Ribbon(s, 2, flat(HEX.track, 0.9), Z.ghost * y);
  O.gCone = new T.Mesh(new T.ConeGeometry(st.cone[0], st.cone[1], 12), new T.MeshBasicMaterial({ color: HEX.track })); s.add(O.gCone);
  O.hSeg = []; O.hLab = [];
  for (let k = 0; k < 2; k++) {
    O.hSeg.push(new Ribbon(s, 2, flat(0xe5eefc, 0.8), Z.seg * y));
    const l = document.createElement('div'); l.className = 'lab3d'; labelsEl.appendChild(l); O.hLab.push(l);
  }
}

function makeWorld(key) {
  const st = STYLE[key], scene = new T.Scene();
  scene.background = new T.Color(st.bg); scene.fog = new T.Fog(st.bg, st.fog[0], st.fog[1]);
  const wc = { key, c: CASES[key], st, scene, camera: new T.PerspectiveCamera(40, W / H, st.near, st.far), agents: new Map(), pick: [] };
  wc.cam = Object.assign({ mode: 'orbit', azOff: 0, snap: st.orbit.track }, st.orbit);
  if (key === 'ship') buildSea(wc); else buildPlaza(wc);
  buildOverlays(wc);
  return wc;
}
function use(key) {
  if (!worlds[key]) worlds[key] = makeWorld(key);
  const wc = worlds[key];
  if (cur !== wc) {
    if (cur) { cur.agents.forEach(p => { p.lab.style.display = 'none'; }); cur.ov.hLab.forEach(l => { l.style.display = 'none'; }); }
    cur = wc; lastSimT = -1;
    wc.camera.aspect = W / H; wc.camera.updateProjectionMatrix();
  }
  return wc;
}

// ------------------------------------------------------------------ camera, labels, picking
function applyCam(wc) {
  const k = wc.cam, ce = Math.cos(k.el), cm = wc.camera;
  cm.position.set(k.tx + k.r * ce * Math.cos(k.az), k.r * Math.sin(k.el), -(k.ty + k.r * ce * Math.sin(k.az)));
  cm.lookAt(k.tx, wc.st.look, -k.ty); cm.updateMatrixWorld();
}
function setLabel(el, txt, cls, x, y, h) {
  if (!txt) { el.style.display = 'none'; return; }
  V.set(x, h, -y).project(cur.camera);
  if (V.z > 1 || Math.abs(V.x) > 1.1 || Math.abs(V.y) > 1.1) { el.style.display = 'none'; return; }
  el.style.display = 'block';
  if (el.textContent !== txt) el.textContent = txt;
  if (el.dataset.c !== cls) { el.className = 'lab3d ' + cls; el.dataset.c = cls; }
  el.style.transform = `translate(${((V.x + 1) / 2 * W).toFixed(1)}px,${((1 - V.y) / 2 * H).toFixed(1)}px) translate(-50%,-100%)`;
}
function setRay(cx, cy) {
  const r = renderer.domElement.getBoundingClientRect();
  ndc.set((cx - r.left) / r.width * 2 - 1, -(cy - r.top) / r.height * 2 + 1);
  raycaster.setFromCamera(ndc, cur.camera);
}
function resetCam(wc) { Object.assign(wc.cam, wc.st.orbit, { azOff: 0, snap: !!wc.st.orbit.track }); }

API.init = function (hostEl, cases) {
  try {
    host = hostEl; labelsEl = hostEl.querySelector('#labels3d'); CASES = cases;
    renderer = new T.WebGLRenderer({ antialias: true });
    if (!renderer.getContext()) return false;
  } catch (e) { return false; }
  renderer.setPixelRatio(Math.min(2, window.devicePixelRatio || 1));
  renderer.shadowMap.enabled = true; renderer.shadowMap.type = T.PCFSoftShadowMap;
  host.insertBefore(renderer.domElement, labelsEl);
  API.canvas = renderer.domElement;
  raycaster = new T.Raycaster(); ndc = new T.Vector2(); V = new T.Vector3();
  G.disc = new T.CircleGeometry(1, 56).rotateX(-HALF_PI);
  G.dash = ringGeo(0.955, 1, dashes(40, 0.55));
  G.dashThin = ringGeo(0.984, 1, dashes(56, 0.55), 40);
  G.leg = new T.CylinderGeometry(0.065, 0.055, 0.8, 8); G.foot = new T.BoxGeometry(0.22, 0.06, 0.1);
  G.arm = new T.CylinderGeometry(0.045, 0.038, 0.58, 8); G.hand = new T.SphereGeometry(0.045, 8, 6);
  G.torso = new T.CylinderGeometry(0.22, 0.17, 0.62, 14); G.head = new T.SphereGeometry(0.105, 16, 12);
  G.hair = new T.SphereGeometry(0.112, 16, 10, 0, TAU, 0, 1.25);
  G.dot = canvasTex(64, (g, s) => { g.fillStyle = '#fff'; g.beginPath(); g.arc(s / 2, s / 2, s / 2 - 2, 0, TAU); g.fill(); });
  G.halo = glowTex('56,189,248');
  G.hatch = canvasTex(128, (g, s) => {
    g.strokeStyle = 'rgba(255,255,255,0.9)'; g.lineWidth = 5;
    for (let d = -s; d < 2 * s; d += 16) { g.beginPath(); g.moveTo(d, 0); g.lineTo(d + s, s); g.stroke(); }
  });
  const spr = rgb => new T.SpriteMaterial({ map: glowTex(rgb), sizeAttenuation: false, depthWrite: false, transparent: true, fog: false, blending: T.AdditiveBlending });
  G.lightR = spr('255,80,80'); G.lightG = spr('70,255,150'); G.lightW = spr('255,250,235');
  // wake: unit strip from the stern (x = 0) to x = -1, widening from 0.5 to 2.2 beams; alpha fades aft
  const wg = new T.BufferGeometry();
  wg.setAttribute('position', new T.Float32BufferAttribute([0, 0, -0.5, 0, 0, 0.5, -1, 0, -2.2, -1, 0, 2.2], 3));
  wg.setAttribute('uv', new T.Float32BufferAttribute([0, 0, 0, 1, 1, 0, 1, 1], 2)); wg.setIndex([0, 1, 2, 1, 3, 2]); G.wake = wg;
  const wt = canvasTex(128, (g, s) => {
    const gr = g.createLinearGradient(0, 0, s, 0); gr.addColorStop(0, 'rgba(255,255,255,0.75)'); gr.addColorStop(1, 'rgba(255,255,255,0)');
    g.fillStyle = gr; g.fillRect(0, 0, s, s);
    g.fillStyle = 'rgba(4,9,18,0.35)'; g.fillRect(0, s * 0.3, s, s * 0.4);
  });
  G.wakeMat = flat(0xffffff, 0.55, true); G.wakeMat.map = wt;
  API.ok = true;
  return true;
};
API.use = key => { if (API.ok) use(key); };
API.resize = (w, h) => {
  if (!API.ok || w < 10) return;
  W = w; H = h; renderer.setSize(w, h, false);
  Object.values(worlds).forEach(wc => { wc.camera.aspect = w / h; wc.camera.updateProjectionMatrix(); });
};
API.setMode = m => {
  if (!cur || m === cur.cam.mode) return;
  if (m === 'follow') Object.assign(cur.cam, { mode: m, azOff: 0, el: cur.st.follow.el, r: cur.st.follow.r, snap: true });
  else { cur.cam.mode = m; resetCam(cur); }
};
API.reset = () => { if (cur) resetCam(cur); };
API.orbit = (dx, dy) => {
  const k = cur.cam;
  if (k.mode === 'follow') k.azOff -= dx * 0.006; else k.az -= dx * 0.006;
  k.el = clamp(k.el + dy * 0.005, 0.1, 1.45);
};
API.pan = (dx, dy) => {
  const k = cur.cam; if (k.mode === 'follow') return;
  const f = k.r * 0.0016, fx = -Math.cos(k.az), fy = -Math.sin(k.az), rx = -Math.sin(k.az), ry = Math.cos(k.az);
  k.track = false; k.tx += -rx * dx * f + fx * dy * f; k.ty += -ry * dx * f + fy * dy * f;
};
API.zoom = dy => { const k = cur.cam, z = cur.st.zoom; k.r = clamp(k.r * Math.exp(dy * 0.0012), z[0], z[1]); };
API.camInfo = () => (cur ? `${cur.cam.mode} · ${cur.cam.r >= 1000 ? (cur.cam.r / 1000).toFixed(1) + ' km' : cur.cam.r.toFixed(1) + ' m'}` : '');
API.pick = (cx, cy) => { setRay(cx, cy); const p = new T.Vector3(); return raycaster.ray.intersectPlane(new T.Plane(new T.Vector3(0, 1, 0), 0), p) ? [p.x, -p.z] : null; };
API.pickObstacle = (cx, cy) => { setRay(cx, cy); const h = raycaster.intersectObjects(cur.pick, false)[0]; return h ? h.object.userData.id : null; };
API.project = (x, y, h) => {   // world point -> client pixel coordinates
  V.set(x, h || 0, -y).project(cur.camera); const r = renderer.domElement.getBoundingClientRect();
  return [r.left + (V.x + 1) / 2 * r.width, r.top + (1 - V.y) / 2 * r.height];
};

// ------------------------------------------------------------------ per-frame update
API.render = function (S, dtWall) {
  if (!API.ok) return;
  const wc = use(S.caseKey), O = wc.ov, st = wc.st, y = st.y;
  const w = S.world, c = S.c, L = S.layers, last = w.last, x = w.x, psi = x[2], n = c.nx;
  const dts = lastSimT < 0 ? 0 : clamp(w.t - lastSimT, 0, wc.key === 'ship' ? 60 : 0.5); lastSimT = w.t;
  const info = new Map(), mm = S.cfg.method === 'mm', useTC = S.cfg.method !== 'ed';
  if (last) {
    const sig = last.sigs[last.ksel], ng = S.cfg.Ng;
    last.slots.forEach((r, j) => {
      if (!r) return;
      const br = mm && j >= ng;
      info.set(r.o.id, { sig: sig[j], br, idx: br ? j - ng + 1 : mm ? j + 1 : (j >= ng ? j - ng + 1 : S.cfg.M + j + 1) });
    });
  }
  // agents (pedestrians or ships) with their zone, constraint ring, passing side and label
  const seen = new Set(); let dirty = false;
  for (const o of w.obs) {
    seen.add(o.id);
    let p = wc.agents.get(o.id);
    if (!p || p.r !== o.r || p.kind !== o.kind) { if (p) dropAgent(wc, o.id); p = wc.makeAgent(o); wc.agents.set(o.id, p); dirty = true; }
    p.grp.position.set(o.x, 0, -o.y);
    wc.updateAgent(p, o, dts, dtWall);
    const si = info.get(o.id), ov = w.overrides.get(o.id);
    p.ring.visible = !!(si && si.br); p.ringD.visible = !!(si && !si.br); p.arc.visible = !!(si && useTC);
    if (si && useTC) { p.arc.material.color.setHex(si.sig > 0 ? HEX.stbd : HEX.port); p.arc.rotation.y = psi - si.sig * HALF_PI; }
    const fix = ov ? (ov > 0 ? 'σ+1 fixed' : 'σ−1 fixed') : '';
    setLabel(p.lab, si ? (si.br ? 'B' : 'G') + si.idx + (fix ? ' · ' + fix : '') : fix, si && si.br ? 'b' : 'g', o.x, o.y, st.labelH);
  }
  for (const id of Array.from(wc.agents.keys())) if (!seen.has(id)) { dropAgent(wc, id); dirty = true; }
  if (dirty) { wc.pick = []; wc.agents.forEach(p => { wc.pick.push(...p.meshes); }); }
  // own vehicle, its safety ring and turning circles
  wc.updateEgo(x);
  O.rs.position.set(x[0], Z.rs * y, -x[1]);
  const R = S.model.Rof(x[3]), showC = L.circles && R > 1e-3;
  for (const sg of [1, -1]) {
    const a = psi - sg * HALF_PI, cx = x[0] + R * Math.cos(a), cy = x[1] + R * Math.sin(a);
    const ring = sg > 0 ? O.tcS : O.tcP, dot = sg > 0 ? O.cS : O.cP;
    ring.visible = dot.visible = showC;
    ring.position.set(cx, Z.tc * y, -cy); ring.scale.setScalar(Math.max(R, 1e-3)); dot.position.set(cx, Z.tc * y, -cy);
  }
  // barrier zones: zero-sublevel sets of h^sigma at the current heading and speed
  let zi = 0;
  if (L.zones) for (const o of w.obs) {
    const si = info.get(o.id); if (!si || zi >= O.zones.length) continue;
    const rad = o.r + c.Rs + c.bumper; let cx = o.x, cy = o.y, rr = rad, col = 0x94a3b8;
    if (useTC) { const a = psi - si.sig * HALF_PI; cx = o.x - R * Math.cos(a); cy = o.y - R * Math.sin(a); rr = rad + R; col = si.sig > 0 ? HEX.stbd : HEX.port; }
    const z = O.zones[zi++];
    z.disc.visible = z.edge.visible = true;
    z.disc.position.set(cx, (Z.zone + zi * 0.1) * y, -cy); z.disc.scale.setScalar(rr); z.disc.material.color.setHex(col);
    z.edge.position.set(cx, (Z.zone + 2) * y, -cy); z.edge.scale.setScalar(rr); z.edge.material.color.setHex(col);
  }
  for (; zi < O.zones.length; zi++) O.zones[zi].disc.visible = O.zones[zi].edge.visible = false;
  // plans
  O.cands.forEach(rb => { rb.mesh.visible = false; }); O.chosen.mesh.visible = false; O.ref.mesh.visible = false; O.stage.g.setDrawRange(0, 0);
  if (last) {
    const N = last.N, fill = X => { for (let i = 0; i <= N; i++) { buf[2 * i] = X[i * n]; buf[2 * i + 1] = X[i * n + 1]; } };
    if (L.fan && last.K > 1) {
      let q = 0;
      for (let k = 0; k < last.K && q < O.cands.length; k++) {
        if (k === last.ksel || !Number.isFinite(last.costs[k])) continue;
        fill(last.plans[k]); const rb = O.cands[q++]; rb.mesh.material = last.viol[k] ? O.violMat : O.candMat; rb.set(buf, N + 1, st.cand);
      }
    }
    fill(last.plans[last.ksel]); O.chosen.set(buf, N + 1, st.sel); setDots(O.stage, buf, N + 1, Z.dots * y);
    if (L.ref && last.ref) { fill(last.ref); O.ref.set(buf, N + 1, st.ref); }
  }
  // predicted tracks of the moving obstacles over the horizon
  let q = 0;
  if (L.tracks) {
    const Th = S.cfg.N * c.Ts, tmp = [0, 0];
    for (const o of w.obs) {
      if (o.kind === 'static') continue;
      for (let k = 1; k <= 12 && q < 1200; k++) { MMCore.predict(c, o, Th * k / 12, tmp); trackBuf[2 * q] = tmp[0]; trackBuf[2 * q + 1] = tmp[1]; q++; }
    }
  }
  setDots(O.track, trackBuf, q, Z.track * y);
  const tr = w.trail, nt = Math.min(tr.length, 700);
  for (let i = 0; i < nt; i++) { const p = tr[tr.length - nt + i]; trailBuf[2 * i] = p[0]; trailBuf[2 * i + 1] = p[1]; }
  O.trail.set(trailBuf, nt, st.trail);
  O.route.set([w.los.wp[0][0], w.los.wp[0][1], w.goal[0], w.goal[1]], 2, st.route);
  O.goal.position.set(w.goal[0], 0, -w.goal[1]);
  // add-obstacle drag preview
  const d = S.drag, adding = !!(d && d.type === 'add');
  O.gRing.visible = O.gCone.visible = adding; O.gArrow.mesh.visible = false;
  if (adding) {
    O.gRing.position.set(d.x, Z.ghost * y, -d.y); O.gRing.scale.setScalar(d.r);
    if (Math.hypot(d.x2 - d.x, d.y2 - d.y) > 0.4 * d.r) {
      O.gArrow.set([d.x, d.y, d.x2, d.y2], 2, st.arrow);
      O.gCone.position.set(d.x2, Z.ghost * y, -d.y2); O.gCone.rotation.set(0, Math.atan2(d.y2 - d.y, d.x2 - d.x), -HALF_PI);
    } else O.gCone.visible = false;
  }
  // water drifts slowly
  if (wc.waterTex) { wc.waterTex.offset.x += dtWall * 0.004; wc.waterTex.offset.y += dtWall * 0.0017; }
  // camera
  const k = wc.cam, f = st.follow;
  if (k.mode === 'follow') {
    const gx = x[0] + f.lead * Math.cos(psi), gy = x[1] + f.lead * Math.sin(psi), kk = k.snap ? 1 : Math.min(1, 5 * dtWall);
    k.tx += (gx - k.tx) * kk; k.ty += (gy - k.ty) * kk;
    k.az += wrap(psi + Math.PI + k.azOff - k.az) * (k.snap ? 1 : Math.min(1, 2.5 * dtWall));
  } else if (k.track) {
    const kk = k.snap ? 1 : Math.min(1, 2.5 * dtWall);
    k.tx += (x[0] - k.tx) * kk; k.ty += (x[1] - k.ty) * kk;
  }
  k.snap = false;
  applyCam(wc);
  // clearance segments from the turning-circle centre (TC-CBF playground)
  for (let j = 0; j < 2; j++) { O.hSeg[j].mesh.visible = false; O.hLab[j].style.display = 'none'; }
  if (showC && useTC && S.pg === 'tccbf') {
    w.obs.filter(o => info.has(o.id)).sort((p, r) => Math.hypot(p.x - x[0], p.y - x[1]) - Math.hypot(r.x - x[0], r.y - x[1])).slice(0, 2)
      .forEach((o, j) => {
        const sg = info.get(o.id).sig, a = psi - sg * HALF_PI, cx = x[0] + R * Math.cos(a), cy = x[1] + R * Math.sin(a);
        const h = MMCore.hval(x[0], x[1], psi, R, o.x, o.y, o.r + c.Rs + c.bumper, sg, true, null);
        O.hSeg[j].mesh.material.color.setHex(h >= 0 ? 0xe5eefc : HEX.viol); O.hSeg[j].set([cx, cy, o.x, o.y], 2, st.seg);
        setLabel(O.hLab[j], `h${sg > 0 ? '⁺' : '⁻'} = ${S.fmtLen(h)}`, h >= 0 ? 'h' : 'bad', (cx + o.x) / 2, (cy + o.y) / 2, st.hLabH);
      });
  }
  renderer.render(wc.scene, wc.camera);
};
})();
