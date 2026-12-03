/* TC-CBF Playground core
 * Vehicle models, turning-circle / Euclidean-distance CBFs and a real-time
 * nonlinear MPC (single shooting, Gauss-Newton with box-projected LM steps).
 * No DOM access: runs in the browser or any JS engine.
 *
 * Formulation follows the paper:
 *   MPC-TCCBF : h_t(x_{i+1}) - (1-a_t) h_t(x_i) >= 0,  h_t = smoothmax(h_tr, h_tl)
 *   MPC-EDCBF : h_e(x_{i+1}) - (1-a_e) h_e(x_i) >= 0,  h_e = hdot + alpha*h
 *   MPC-DC    : d(x_{i+1}) - (o_r + R_s) >= 0
 * Constraints are softened with a large quadratic penalty, as the acados
 * implementation softened them with slack weights.
 */
(function (G) {
  'use strict';

  const wrap = a => Math.atan2(Math.sin(a), Math.cos(a));
  const clamp = (v, lo, hi) => (v < lo ? lo : v > hi ? hi : v);

  /* ------------------------------------------------------------------ */
  /* Vehicle models                                                      */
  /* ------------------------------------------------------------------ */
  // Clearpath Heron ASV, identified hydrodynamic parameters (TCST code)
  const HERON = { M: 37.758, I: 13.35, Xu: 8.9149, Xuu: 11.2101, Nr: 16.9542, Nrrr: 12.8966, Yv: 50, Yvv: 50, Yr: 0, Nv: 0, l: 0.3 };

  const MODELS = {
    unicycle: {
      id: 'unicycle', nx: 4, nu: 2,
      // x = [x, y, psi, u], u = [r, a]
      f(x, u, o) { const v = x[3]; o[0] = v * Math.cos(x[2]); o[1] = v * Math.sin(x[2]); o[2] = u[0]; o[3] = u[1]; },
      kin(x, k) { k.px = x[0]; k.py = x[1]; k.chi = x[2]; k.V = x[3]; },
      surge: x => x[3],
      yawRate: (x, u) => u[0],
      x0: (px, py, psi, P) => [px, py, psi, P.ur],
      ueq: () => [0, 0],
      bounds: P => ({ lb: [-P.rlim, -P.alim], ub: [P.rlim, P.alim] }),
    },
    heron: {
      id: 'heron', nx: 6, nu: 2,
      // x = [x, y, psi, u, v, r], u = [F_left, F_right]  (Fossen 3-DOF)
      f(x, u, o) {
        const H = HERON, psi = x[2], su = x[3], sv = x[4], r = x[5];
        const c = Math.cos(psi), s = Math.sin(psi);
        o[0] = su * c - sv * s;
        o[1] = su * s + sv * c;
        o[2] = r;
        o[3] = ((u[0] + u[1]) - H.Xu * su - H.Xuu * Math.abs(su) * su + H.M * sv * r) / H.M;
        o[4] = (-H.Yv * sv - H.Yvv * Math.abs(sv) * sv - H.Yr * r - H.M * su * r) / H.M;
        o[5] = ((u[1] - u[0]) * H.l - H.Nr * r - H.Nrrr * r * r * r - H.Nv * sv) / H.I;
      },
      // speed over ground and course over ground
      kin(x, k) {
        const su = x[3], sv = x[4];
        k.px = x[0]; k.py = x[1];
        k.V = Math.sqrt(su * su + sv * sv + 1e-12);
        k.chi = k.V > 0.05 ? x[2] + Math.atan2(sv, su) : x[2];
      },
      surge: x => x[3],
      yawRate: x => x[5],
      x0(px, py, psi, P) { return [px, py, psi, P.ur, 0, 0]; },
      ueq(P) { const F = HERON.Xu * P.ur + HERON.Xuu * P.ur * P.ur; return [F / 2, F / 2]; },
      bounds: P => ({ lb: [P.Fmin, P.Fmin], ub: [P.Fmax, P.Fmax] }),
    },
  };

  /* ------------------------------------------------------------------ */
  /* Default parameters                                                  */
  /* ------------------------------------------------------------------ */
  const DEFAULTS = {
    unicycle: {
      N: 10, dt: 0.1, ur: 2.0, Rs: 0.5,
      rlim: 0.3, alim: 1.0, vmin: 0.2, vmax: 3.0,
      W: { cte: 2, psi: 25, u: 100, r: 0 },
      WN: { cte: 2, psi: 25, u: 100, r: 0 },
      Ru: [50, 50], Rd: [5, 5],
      tc: { rmax: 0.3, k: 5, gamma: 0.05 },
      ed: { alpha: 0.5, gamma: 0.05 },
      rho: 1e5, rhoB: 2e3, range: 28, dcN: 40, Mmax: 6, maxIt: 8, ignoreAstern: true,
    },
    heron: {
      N: 20, dt: 0.1, ur: 0.9, Rs: 1.0,
      rlim: 0.2, Fmin: -8, Fmax: 25,
      W: { cte: 1, psi: 3, u: 50, r: 3 },
      WN: { cte: 5, psi: 15, u: 250, r: 15 },
      Ru: [1e-4, 1e-4], Rd: [0.001, 0.001],
      tc: { rmax: 0.2, k: 1, gamma: 0.02 },
      ed: { alpha: 1.0, gamma: 0.015 },
      rho: 1e5, rhoB: 2e3, range: 22, dcN: 50, Mmax: 6, maxIt: 8, ignoreAstern: true,
    },
  };
  const cloneP = P => JSON.parse(JSON.stringify(P));

  /* ------------------------------------------------------------------ */
  /* Barrier functions                                                   */
  /* ------------------------------------------------------------------ */
  function smax(a, b, k) {
    const m = a > b ? a : b;
    return m + Math.log((Math.exp(k * (a - m)) + Math.exp(k * (b - m))) * 0.5) / k;
  }
  // Turning-circle geometry for a kinematic state k (px, py, chi, V)
  function tcGeom(k, rmax) {
    const R = k.V / rmax, s = Math.sin(k.chi), c = Math.cos(k.chi);
    return { R, xr: k.px + R * s, yr: k.py - R * c, xl: k.px - R * s, yl: k.py + R * c };
  }
  // h for controller type at kinematic state k against obstacle (ox, oy, rr = o_r + R_s)
  function hval(type, k, ox, oy, rr, P) {
    if (type === 'TC') {
      const g = tcGeom(k, P.tc.rmax);
      const hr = Math.hypot(g.xr - ox, g.yr - oy) - (rr + g.R);
      const hl = Math.hypot(g.xl - ox, g.yl - oy) - (rr + g.R);
      return smax(hr, hl, P.tc.k);
    }
    const dx = k.px - ox, dy = k.py - oy, d = Math.sqrt(dx * dx + dy * dy) + 1e-9;
    if (type === 'ED') {
      const hd = (dx * k.V * Math.cos(k.chi) + dy * k.V * Math.sin(k.chi)) / d;
      return hd + P.ed.alpha * (d - rr);
    }
    return d - rr; // DC
  }
  function tcParts(k, ox, oy, rr, P) {
    const g = tcGeom(k, P.tc.rmax);
    g.hr = Math.hypot(g.xr - ox, g.yr - oy) - (rr + g.R);
    g.hl = Math.hypot(g.xl - ox, g.yl - oy) - (rr + g.R);
    g.h = smax(g.hr, g.hl, P.tc.k);
    return g;
  }

  /* ------------------------------------------------------------------ */
  /* Linear algebra                                                      */
  /* ------------------------------------------------------------------ */
  // In-place Cholesky of n x n SPD matrix A (row major, lower used). Returns false if not PD.
  function chol(A, n) {
    for (let j = 0; j < n; j++) {
      let s = A[j * n + j];
      for (let k = 0; k < j; k++) s -= A[j * n + k] * A[j * n + k];
      if (!(s > 1e-14)) return false;
      const d = Math.sqrt(s);
      A[j * n + j] = d;
      for (let i = j + 1; i < n; i++) {
        let t = A[i * n + j];
        for (let k = 0; k < j; k++) t -= A[i * n + k] * A[j * n + k];
        A[i * n + j] = t / d;
      }
    }
    return true;
  }
  function cholSolve(L, n, b) {
    for (let i = 0; i < n; i++) { let s = b[i]; for (let k = 0; k < i; k++) s -= L[i * n + k] * b[k]; b[i] = s / L[i * n + i]; }
    for (let i = n - 1; i >= 0; i--) { let s = b[i]; for (let k = i + 1; k < n; k++) s -= L[k * n + i] * b[k]; b[i] = s / L[i * n + i]; }
  }

  /* ------------------------------------------------------------------ */
  /* Agent: one vehicle + its MPC                                        */
  /* ------------------------------------------------------------------ */
  const K1 = new Float64Array(8), K2 = new Float64Array(8), K3 = new Float64Array(8), K4 = new Float64Array(8), XT = new Float64Array(8);
  function rk4(m, x, u, h, out) {
    const nx = m.nx;
    m.f(x, u, K1);
    for (let j = 0; j < nx; j++) XT[j] = x[j] + 0.5 * h * K1[j];
    m.f(XT, u, K2);
    for (let j = 0; j < nx; j++) XT[j] = x[j] + 0.5 * h * K2[j];
    m.f(XT, u, K3);
    for (let j = 0; j < nx; j++) XT[j] = x[j] + h * K3[j];
    m.f(XT, u, K4);
    for (let j = 0; j < nx; j++) out[j] = x[j] + h / 6 * (K1[j] + 2 * K2[j] + 2 * K3[j] + K4[j]);
  }

  class Agent {
    constructor(opt) {
      this.id = opt.id;
      this.ctrl = opt.ctrl;            // 'TC' | 'ED' | 'DC'
      this.model = MODELS[opt.model];
      this.P = opt.P;
      this.x = Float64Array.from(opt.x0);
      this.kin = {};
      this.lam = 1e-3;
      this.sel = [];
      this.alloc();
      this.resetInputs();
      this.setPath(opt.path);
      this.log = { t: [], V: [], h: [], d: [], r: [], cte: [] };
      this.status = 'run';
      this.stats = { ms: 0, it: 0, viol: 0, msSum: 0, nSolve: 0 };
    }
    alloc() {
      const m = this.model, N = this.P.N, nx = m.nx, nu = m.nu, n = N * nu;
      this.N = N; this.n = n;
      this.U = new Float64Array(n); this.Ut = new Float64Array(n);
      this.d = new Float64Array(n); this.g = new Float64Array(n); this.row = new Float64Array(n);
      this.H = new Float64Array(n * n); this.Hf = new Float64Array(n * n);
      this.X = []; this.Xt = []; this.S = [];
      for (let i = 0; i <= N; i++) { this.X.push(new Float64Array(nx)); this.Xt.push(new Float64Array(nx)); this.S.push(new Float64Array(nx * n)); }
      this.A = new Float64Array(nx * nx); this.B = new Float64Array(nx * nu);
      this.xp = new Float64Array(nx); this.fp = new Float64Array(nx); this.up = new Float64Array(nu); this.ui = new Float64Array(nu);
      this.rs = new Float64Array(8); this.rsp = new Float64Array(8); this.Jx = new Float64Array(8 * nx);
      const Mm = this.P.Mmax;
      this.hv = new Float64Array((N + 1) * Mm); this.hg = new Float64Array((N + 1) * Mm * nx);
      this.op = new Float64Array((N + 1) * Mm * 3);
      this.free = new Int32Array(n);
      this.pred = [];
    }
    resetInputs() {
      const ueq = this.model.ueq(this.P), nu = this.model.nu;
      this.ueq = ueq;
      this.uPrev = Float64Array.from(ueq);
      for (let i = 0; i < this.N; i++) for (let m = 0; m < nu; m++) this.U[i * nu + m] = ueq[m];
      const b = this.model.bounds(this.P);
      this.lb = new Float64Array(this.n); this.ub = new Float64Array(this.n);
      for (let i = 0; i < this.N; i++) for (let m = 0; m < nu; m++) { this.lb[i * nu + m] = b.lb[m]; this.ub[i * nu + m] = b.ub[m]; }
    }
    setPath(p) {
      const th = Math.atan2(p.by - p.ay, p.bx - p.ax);
      this.path = { ax: p.ax, ay: p.ay, bx: p.bx, by: p.by, th, L: Math.hypot(p.bx - p.ax, p.by - p.ay), c: Math.cos(th), s: Math.sin(th) };
      this.t0 = null;
      this.acc = { eV: 0, cte: 0, T: 0, dmin: Infinity, ta: null };
      if (this.status === 'arrived') this.status = 'run';
    }
    // reconfigure after parameter change
    reconfig() {
      if (this.P.N !== this.N || this.hv.length !== (this.N + 1) * this.P.Mmax) { this.alloc(); this.resetInputs(); }
      else { const b = this.model.bounds(this.P), nu = this.model.nu; for (let i = 0; i < this.N; i++) for (let m = 0; m < nu; m++) { this.lb[i * nu + m] = b.lb[m]; this.ub[i * nu + m] = b.ub[m]; this.U[i * nu + m] = clamp(this.U[i * nu + m], b.lb[m], b.ub[m]); } }
    }

    /* tracking residuals at state x (weighted). returns count */
    stateRes(x, terminal, out) {
      const P = this.P, W = terminal ? P.WN : P.W, pa = this.path;
      const cte = -(x[0] - pa.ax) * pa.s + (x[1] - pa.ay) * pa.c;
      const eps = wrap(x[2] - pa.th);
      const su = this.model.surge(x);
      out[0] = Math.sqrt(W.cte) * cte;
      out[1] = Math.sqrt(W.psi) * eps;
      out[2] = Math.sqrt(W.u) * (su - P.ur);
      if (this.model.id === 'unicycle') {
        const rb = Math.sqrt(P.rhoB);
        out[3] = rb * Math.min(0, x[3] - P.vmin);
        out[4] = rb * Math.max(0, x[3] - P.vmax);
        return 5;
      }
      const r = x[5];
      out[3] = Math.sqrt(W.r) * r;
      out[4] = Math.sqrt(P.rhoB) * Math.max(0, Math.abs(r) - P.rlim);
      return 5;
    }
    selectObstacles(obs) {
      const P = this.P, m = this.model, k = this.kin;
      m.kin(this.x, k);
      const cand = [];
      const hor = P.N * P.dt;
      for (const o of obs) {
        const rr = o.r + P.Rs;
        const dx = o.x - k.px, dy = o.y - k.py, d = Math.hypot(dx, dy) - rr;
        // relative motion over the horizon
        const rvx = o.vx - k.V * Math.cos(k.chi), rvy = o.vy - k.V * Math.sin(k.chi);
        const dd = d - Math.hypot(rvx, rvy) * hor;
        if (dd > P.range) continue;
        if (P.ignoreAstern && d > 0) {
          // obstacle astern and opening: ignored (as in the paper's overtaking code)
          const brg = Math.abs(wrap(Math.atan2(dy, dx) - k.chi));
          const rdot = (dx * rvx + dy * rvy) / (Math.hypot(dx, dy) + 1e-9);
          if (brg > Math.PI / 2 && rdot > 0) continue;
        }
        cand.push({ o, d });
      }
      cand.sort((a, b) => a.d - b.d);
      this.sel = cand.slice(0, P.Mmax).map(c => c.o);
    }

    /* one residual pass: rollout + residuals (+ Jacobian assembly if jac) */
    pass(U, X, jac) {
      const m = this.model, P = this.P, N = this.N, dt = P.dt, nx = m.nx, nu = m.nu, n = this.n;
      const sel = this.sel, M = sel.length, type = this.ctrl;
      const H = this.H, g = this.g, S = this.S, hv = this.hv, hg = this.hg, op = this.op, a = this.row;
      const kin = this.kin, ui = this.ui, xp = this.xp, fp = this.fp, up = this.up, A = this.A, B = this.B;
      const sr = Math.sqrt(P.rho);
      const gam = type === 'TC' ? P.tc.gamma : type === 'ED' ? P.ed.gamma : 0;
      const decay = type === 'DC' ? 0 : 1 - gam;

      X[0].set(this.x);
      for (let i = 0; i < N; i++) {
        for (let q = 0; q < nu; q++) ui[q] = U[i * nu + q];
        rk4(m, X[i], ui, dt, X[i + 1]);
      }
      let merit = 0;
      if (jac) { H.fill(0); g.fill(0); }

      // barrier values (and gradients) at every node
      for (let i = 0; i <= N; i++) {
        for (let k = 0; k < M; k++) {
          const ox = op[(i * M + k) * 3], oy = op[(i * M + k) * 3 + 1], rr = op[(i * M + k) * 3 + 2];
          m.kin(X[i], kin);
          const h0 = hval(type, kin, ox, oy, rr, P);
          hv[i * M + k] = h0;
          if (jac && i > 0) {
            for (let j = 0; j < nx; j++) {
              xp.set(X[i]);
              const e = 1e-6 * (1 + Math.abs(xp[j]));
              xp[j] += e;
              m.kin(xp, kin);
              hg[(i * M + k) * nx + j] = (hval(type, kin, ox, oy, rr, P) - h0) / e;
            }
          }
        }
      }

      const addRow = (val, ncol) => {
        merit += 0.5 * val * val;
        for (let p = 0; p < ncol; p++) {
          const ap = a[p];
          if (ap === 0) continue;
          g[p] += ap * val;
          const rowp = p * n;
          for (let q = 0; q <= p; q++) H[rowp + q] += ap * a[q];
        }
      };

      for (let i = 0; i < N; i++) {
        const ncol = (i + 1) * nu;
        const S0 = S[i], S1 = S[i + 1];
        if (jac) {
          // sensitivities  S_{i+1} = A_i S_i + B_i E_i
          for (let q = 0; q < nu; q++) ui[q] = U[i * nu + q];
          const xn = X[i + 1];
          for (let j = 0; j < nx; j++) {
            xp.set(X[i]);
            const e = 1e-6 * (1 + Math.abs(xp[j]));
            xp[j] += e;
            rk4(m, xp, ui, dt, fp);
            for (let r = 0; r < nx; r++) A[r * nx + j] = (fp[r] - xn[r]) / e;
          }
          for (let q = 0; q < nu; q++) {
            up.set(ui);
            const e = 1e-6 * (1 + Math.abs(up[q]));
            up[q] += e;
            rk4(m, X[i], up, dt, fp);
            for (let r = 0; r < nx; r++) B[r * nu + q] = (fp[r] - xn[r]) / e;
          }
          const c0 = i * nu;
          for (let r = 0; r < nx; r++) {
            for (let c = 0; c < c0; c++) {
              let s = 0;
              for (let j = 0; j < nx; j++) s += A[r * nx + j] * S0[j * n + c];
              S1[r * n + c] = s;
            }
            for (let q = 0; q < nu; q++) S1[r * n + c0 + q] = B[r * nu + q];
          }
        }

        // tracking residuals on x_{i+1}
        const term = i === N - 1;
        const ns = this.stateRes(X[i + 1], term, this.rs);
        if (jac) {
          for (let j = 0; j < nx; j++) {
            xp.set(X[i + 1]);
            const e = 1e-6 * (1 + Math.abs(xp[j]));
            xp[j] += e;
            this.stateRes(xp, term, this.rsp);
            for (let r = 0; r < ns; r++) this.Jx[r * nx + j] = (this.rsp[r] - this.rs[r]) / e;
          }
        }
        for (let r = 0; r < ns; r++) {
          const val = this.rs[r];
          if (!jac) { merit += 0.5 * val * val; continue; }
          if (val === 0) { let nz = false; for (let j = 0; j < nx; j++) if (this.Jx[r * nx + j] !== 0) { nz = true; break; } if (!nz) continue; }
          for (let c = 0; c < ncol; c++) {
            let s = 0;
            for (let j = 0; j < nx; j++) s += this.Jx[r * nx + j] * S1[j * n + c];
            a[c] = s;
          }
          addRow(val, ncol);
        }

        // input magnitude and rate
        for (let q = 0; q < nu; q++) {
          const p = i * nu + q;
          const sR = Math.sqrt(P.Ru[q]);
          const v1 = sR * (U[p] - this.ueq[q]);
          merit += 0.5 * v1 * v1;
          if (jac) { H[p * n + p] += sR * sR; g[p] += sR * v1; }
          const sD = Math.sqrt(P.Rd[q]) / dt;
          const prev = i > 0 ? U[p - nu] : this.uPrev[q];
          const v2 = sD * (U[p] - prev);
          merit += 0.5 * v2 * v2;
          if (jac) {
            H[p * n + p] += sD * sD; g[p] += sD * v2;
            if (i > 0) { const pq = p - nu; H[pq * n + pq] += sD * sD; H[p * n + pq] -= sD * sD; g[pq] -= sD * v2; }
          }
        }

        // barrier constraints (soft, quadratic penalty)
        for (let k = 0; k < M; k++) {
          const c = hv[(i + 1) * M + k] - decay * hv[i * M + k];
          if (c >= 0) continue;
          const val = sr * c;
          if (!jac) { merit += 0.5 * val * val; continue; }
          const g1 = ((i + 1) * M + k) * nx, g0 = (i * M + k) * nx;
          for (let cc = 0; cc < ncol; cc++) {
            let s = 0;
            for (let j = 0; j < nx; j++) s += hg[g1 + j] * S1[j * n + cc];
            if (i > 0 && decay !== 0) for (let j = 0; j < nx; j++) s -= decay * hg[g0 + j] * S0[j * n + cc];
            a[cc] = sr * s;
          }
          addRow(val, ncol);
        }
      }
      return merit;
    }

    solve(obs) {
      const t0 = (typeof performance !== 'undefined' ? performance : Date).now();
      const P = this.P, N = this.N, dt = P.dt, n = this.n;
      this.selectObstacles(obs);
      const M = this.sel.length;
      for (let i = 0; i <= N; i++) for (let k = 0; k < M; k++) {
        const o = this.sel[k], b = (i * M + k) * 3;
        this.op[b] = o.x + o.vx * i * dt; this.op[b + 1] = o.y + o.vy * i * dt; this.op[b + 2] = o.r + P.Rs;
      }
      let U = this.U, Ut = this.Ut, H = this.H, g = this.g, d = this.d, Hf = this.Hf, lb = this.lb, ub = this.ub, free = this.free;
      let f = this.pass(U, this.X, true);
      let lam = this.lam, it = 0;
      for (; it < P.maxIt; it++) {
        // active set of box bounds
        let nf = 0;
        for (let p = 0; p < n; p++) {
          const atL = U[p] <= lb[p] + 1e-9 && g[p] > 0, atU = U[p] >= ub[p] - 1e-9 && g[p] < 0;
          if (!(atL || atU)) free[nf++] = p;
        }
        if (nf === 0) break;
        let ok = false, tries = 0;
        while (!ok && tries < 6) {
          for (let a = 0; a < nf; a++) {
            const pa = free[a];
            for (let b = 0; b <= a; b++) { const pb = free[b]; Hf[a * nf + b] = pa >= pb ? H[pa * n + pb] : H[pb * n + pa]; }
            Hf[a * nf + a] += lam * (H[pa * n + pa] + 1e-6) + 1e-9;
          }
          if (chol(Hf, nf)) ok = true; else { lam *= 10; tries++; }
        }
        if (!ok) break;
        const rhs = new Float64Array(nf);
        for (let a = 0; a < nf; a++) rhs[a] = -g[free[a]];
        cholSolve(Hf, nf, rhs);
        d.fill(0);
        for (let a = 0; a < nf; a++) d[free[a]] = rhs[a];
        // projected backtracking line search
        let t = 1, acc = false, ft = f, maxStep = 0;
        while (t > 1e-3) {
          let gd = 0; maxStep = 0;
          for (let p = 0; p < n; p++) {
            Ut[p] = clamp(U[p] + t * d[p], lb[p], ub[p]);
            const st = Ut[p] - U[p];
            gd += g[p] * st;
            const as = Math.abs(st) / (ub[p] - lb[p]);
            if (as > maxStep) maxStep = as;
          }
          ft = this.pass(Ut, this.Xt, false);
          if (ft <= f + 1e-4 * gd || ft < f * (1 - 1e-12) && gd < 0) { acc = true; break; }
          t *= 0.5;
        }
        if (acc) {
          U.set(Ut);
          const rel = (f - ft) / (Math.abs(f) + 1e-12);
          lam = Math.max(lam * 0.3, 1e-7);
          f = this.pass(U, this.X, true);
          if (maxStep < 1e-5 || rel < 1e-7) { it++; break; }
        } else {
          lam *= 10;
          if (lam > 1e6) break;
        }
      }
      this.lam = clamp(lam, 1e-7, 1e2);
      // diagnostics: first-step barrier condition
      const decay = this.ctrl === 'DC' ? 0 : 1 - (this.ctrl === 'TC' ? P.tc.gamma : P.ed.gamma);
      let viol = 0;
      for (let i = 0; i < N; i++) for (let k = 0; k < M; k++) {
        const c = this.hv[(i + 1) * M + k] - decay * this.hv[i * M + k];
        if (c < viol) viol = c;
      }
      this.pred = this.X.map(x => [x[0], x[1]]);
      const ms = (typeof performance !== 'undefined' ? performance : Date).now() - t0;
      this.stats.ms = ms; this.stats.it = it; this.stats.viol = viol; this.stats.cost = f; this.stats.M = M;
      this.stats.msSum += ms; this.stats.nSolve++;
      return U.subarray(0, this.model.nu);
    }

    /* barrier value of this controller vs every obstacle at the current state */
    barrierNow(obs) {
      this.model.kin(this.x, this.kin);
      let hmin = Infinity, dmin = Infinity;
      for (const o of obs) {
        const rr = o.r + this.P.Rs;
        const h = hval(this.ctrl, this.kin, o.x, o.y, rr, this.P);
        const d = Math.hypot(this.kin.px - o.x, this.kin.py - o.y) - rr;
        if (h < hmin) hmin = h;
        if (d < dmin) dmin = d;
      }
      return { h: hmin, d: dmin };
    }

    shift() {
      const nu = this.model.nu, N = this.N, U = this.U;
      for (let i = 0; i < N - 1; i++) for (let q = 0; q < nu; q++) U[i * nu + q] = U[(i + 1) * nu + q];
    }
  }

  /* ------------------------------------------------------------------ */
  /* World                                                               */
  /* ------------------------------------------------------------------ */
  class World {
    constructor() { this.t = 0; this.obs = []; this.agents = []; this.dt = 0.1; this.nextId = 1; }
    addObstacle(o) { const ob = Object.assign({ vx: 0, vy: 0, id: this.nextId++ }, o); this.obs.push(ob); return ob; }
    step() {
      const dt = this.dt;
      for (const ag of this.agents) {
        if (ag.status === 'arrived') continue;
        if (ag.t0 === null) ag.t0 = this.t;
        const u = ag.solve(this.obs);
        const uu = Float64Array.from(u);
        ag.uApplied = uu;
        // plant: RK4 with two sub-steps, zero-order hold
        const xn = new Float64Array(ag.model.nx);
        rk4(ag.model, ag.x, uu, dt / 2, xn); ag.x.set(xn);
        rk4(ag.model, ag.x, uu, dt / 2, xn); ag.x.set(xn);
        ag.uPrev.set(uu);
        ag.shift();
      }
      for (const o of this.obs) { o.x += o.vx * dt; o.y += o.vy * dt; }
      this.t += dt;
      for (const ag of this.agents) this.record(ag);
    }
    record(ag) {
      const k = ag.kin; ag.model.kin(ag.x, k);
      const pa = ag.path;
      const cte = -(k.px - pa.ax) * pa.s + (k.py - pa.ay) * pa.c;
      const prog = (k.px - pa.ax) * pa.c + (k.py - pa.ay) * pa.s;
      const bn = ag.barrierNow(this.obs);
      const L = ag.log;
      const su = ag.model.surge(ag.x);
      L.t.push(this.t); L.V.push(su); L.h.push(isFinite(bn.h) ? bn.h : NaN); L.d.push(isFinite(bn.d) ? bn.d : NaN);
      L.r.push(ag.model.id === 'unicycle' ? (ag.uApplied ? ag.uApplied[0] : 0) : ag.x[5]); L.cte.push(cte);
      if (ag.status === 'arrived') return;
      const acc = ag.acc;
      acc.T += this.dt; acc.eV += Math.abs(su - ag.P.ur) * this.dt; acc.cte += Math.abs(cte) * this.dt;
      if (bn.d < acc.dmin) acc.dmin = bn.d;
      let hit = false;
      for (const o of this.obs) if (Math.hypot(k.px - o.x, k.py - o.y) < o.r) hit = true;
      if (hit) ag.collided = true;
      if (prog >= pa.L) { ag.status = 'arrived'; acc.ta = this.t - ag.t0; }
    }
    metrics(ag) {
      const a = ag.acc;
      return {
        ta: a.ta, eV: a.T > 0 ? a.eV / a.T : 0, cte: a.T > 0 ? a.cte / a.T : 0,
        dmin: a.dmin, ms: ag.stats.nSolve ? ag.stats.msSum / ag.stats.nSolve : 0,
        collided: !!ag.collided,
      };
    }
  }

  /* ------------------------------------------------------------------ */
  /* Scenarios                                                           */
  /* ------------------------------------------------------------------ */
  // obstacle rows: [x, y, r, vx, vy]
  const deg = Math.PI / 180;
  const SCENARIOS = {
    unicycle: {
      static: { goal: [40, 0], obs: [[15, 0.01, 2, 0, 0]] },
      headon: { goal: [50, 0], obs: [[30, 0.01, 1, -0.75, 0]] },
      overtaking: { goal: [40, 0], obs: [[10, 0.01, 1, 0.5, 0]] },
      multi: {
        goal: [100, 0], obs: [
          [10, 0.001, 1, 0.5, 0],
          [40, -5, 1, 0.5 * Math.cos(25 * deg), 0.5 * Math.sin(25 * deg)],
          [50, -1.001, 1, 0.65, 0],
          [50, 7, 1, 0.6 * Math.cos(-20 * deg), 0.6 * Math.sin(-20 * deg)],
          [20, 5, 1, 0.8 * Math.cos(-15 * deg), 0.8 * Math.sin(-15 * deg)],
        ],
      },
    },
    heron: {
      static: { goal: [50, 0], obs: [[17, 0.2, 3, 0, 0]] },
      headon: { goal: [50, 0], obs: [[42, 0.4, 3, -0.3, 0]] },
      overtaking: { goal: [50, 0], obs: [[9, 0.05, 3, 0.3, 0]] },
      multi: {
        goal: [70, 0], obs: [
          [14, 0.3, 2.5, 0, 0],
          [34, -16, 2.5, 0.0, 0.42],
          [48, 9, 2.0, -0.12, -0.2],
          [60, -0.4, 2.5, -0.25, 0],
        ],
      },
    },
  };
  function rng(seed) { let s = seed >>> 0 || 1; return () => { s = (s + 0x6D2B79F5) >>> 0; let t = s; t = Math.imul(t ^ (t >>> 15), t | 1); t ^= t + Math.imul(t ^ (t >>> 7), t | 61); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; }; }
  function randomScenario(modelId, count, seed, speedCap) {
    const R = rng(seed), heron = modelId === 'heron';
    const L = heron ? 70 : 70, obs = [];
    let guard = 0;
    while (obs.length < count && guard++ < 500) {
      const r = heron ? 1.5 + R() * 2 : 0.6 + R() * 1.6;
      const x = 12 + R() * (L - 20), y = (R() - 0.5) * (heron ? 30 : 24);
      if (obs.some(o => Math.hypot(o[0] - x, o[1] - y) < o[2] + r + (heron ? 3 : 2))) continue;
      const mv = R() < 0.55, sp = mv ? speedCap * (0.3 + 0.7 * R()) : 0, hd = R() * 2 * Math.PI;
      obs.push([x, y, r, sp * Math.cos(hd), sp * Math.sin(hd)]);
    }
    return { goal: [L, 0], obs };
  }

  G.TCCBF = { MODELS, DEFAULTS, SCENARIOS, HERON, Agent, World, hval, tcParts, tcGeom, smax, randomScenario, cloneP, wrap };
})(typeof window !== 'undefined' ? window : globalThis);
