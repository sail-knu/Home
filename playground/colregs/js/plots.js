/* TCCBF Playground — 2D canvas plots: QP in the (r, a) input plane and own-ship signals */
(function () {
  'use strict';
  const TC = window.TC;
  const FONT = '13px Geist, system-ui, sans-serif';
  const MONO = '12.5px "Geist Mono", ui-monospace, monospace';

  let probe = null;
  TC.readPalette = function () {
    if (!probe) {
      probe = document.createElement('div');
      probe.setAttribute('aria-hidden', 'true');
      probe.style.cssText = 'position:absolute;width:0;height:0;overflow:hidden;visibility:hidden';
      ['ink', 'muted', 'rule', 'accent', 'stbd', 'port', 'panel', 'tint', 'scheme'].forEach((k) => {
        const s = document.createElement('span'); s.dataset.k = k; s.style.color = `var(--${k})`; probe.appendChild(s);
      });
      document.body.appendChild(probe);
    }
    const out = {};
    probe.querySelectorAll('span').forEach((s) => { out[s.dataset.k] = getComputedStyle(s).color; });
    out.dark = /255,\s*255,\s*255/.test(out.scheme);
    return out;
  };

  function fit(cv) {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const w = Math.max(10, cv.clientWidth), h = Math.max(10, cv.clientHeight);
    const W = Math.round(w * dpr), H = Math.round(h * dpr);
    if (cv.width !== W || cv.height !== H) { cv.width = W; cv.height = H; }
    const ctx = cv.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);
    return { ctx, w, h };
  }
  const alpha = (rgb, a) => rgb.replace(/^rgb\(([^)]+)\)$/, `rgba($1, ${a})`).replace(/^rgba\(([^,]+),([^,]+),([^,]+),[^)]+\)$/, `rgba($1,$2,$3, ${a})`);
  function niceStep(range, n) {
    const raw = range / n, p = Math.pow(10, Math.floor(Math.log10(raw))), f = raw / p;
    return (f < 1.5 ? 1 : f < 3 ? 2 : f < 7 ? 5 : 10) * p;
  }
  function clipPoly(poly, val) {
    const out = [], cut = [];
    for (let i = 0; i < poly.length; i++) {
      const A = poly[i], Bp = poly[(i + 1) % poly.length];
      const va = val(A), vb = val(Bp);
      if (va >= 0) out.push(A);
      if ((va >= 0) !== (vb >= 0)) {
        const t = va / (va - vb);
        const q = [A[0] + t * (Bp[0] - A[0]), A[1] + t * (Bp[1] - A[1])];
        out.push(q); cut.push(q);
      }
    }
    return { poly: out, cut };
  }
  const fmtSig = (v, d) => (Math.abs(v) < 1e-12 ? '0' : v.toFixed(d));

  /* ---------- input plane ---------- */
  TC.drawInputPlane = function (cv, sim, pal) {
    const { ctx, w, h } = fit(cv);
    const own = sim.own;
    ctx.font = FONT; ctx.textBaseline = 'middle';
    if (!own || !own.ctl) { ctx.fillStyle = pal.muted; ctx.fillText('No own ship', 12, h / 2); return; }
    const P = sim.P, ctl = own.ctl;
    const ml = 46, mr = 12, mt = 10, mb = 40;
    const pw = w - ml - mr, ph = h - mt - mb;
    const dr = P.rotMax * 1.3, da = P.accMax * 1.3;
    const X = (r) => ml + ((dr - r) / (2 * dr)) * pw;   // port (r > 0) on the left, starboard on the right
    const Y = (a) => mt + ((da - a) / (2 * da)) * ph;
    const rect = [[-dr, -da], [dr, -da], [dr, da], [-dr, da]];   // (r, a)
    const pathPoly = (poly) => { ctx.beginPath(); poly.forEach((p, i) => (i ? ctx.lineTo(X(p[0]), Y(p[1])) : ctx.moveTo(X(p[0]), Y(p[1])))); ctx.closePath(); };

    ctx.save();
    ctx.beginPath(); ctx.rect(ml, mt, pw, ph); ctx.clip();
    ctx.fillStyle = pal.tint; ctx.fillRect(ml, mt, pw, ph);
    // grid
    ctx.strokeStyle = pal.rule; ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(X(0), mt); ctx.lineTo(X(0), mt + ph); ctx.moveTo(ml, Y(0)); ctx.lineTo(ml + pw, Y(0)); ctx.stroke();
    // inadmissible half-planes of active TCCBF rows (slack = 0)
    const rows = ctl.enc.filter((e) => e.active);
    let feas = [[-P.rotMax, -P.accMax], [P.rotMax, -P.accMax], [P.rotMax, P.accMax], [-P.rotMax, P.accMax]];
    for (const e of rows) {
      const q = e.row;
      const g = (p) => -q.Aa * p[1] - q.Ar * p[0] - q.b;     // > 0 → violates
      const ship = sim.ships.find((s) => s.id === e.id);
      const col = ship ? ship.color : pal.port;
      const bad = clipPoly(rect, g);
      if (bad.poly.length > 2) {
        pathPoly(bad.poly); ctx.fillStyle = col; ctx.globalAlpha = 0.16; ctx.fill(); ctx.globalAlpha = 1;
        // hatching
        ctx.save(); pathPoly(bad.poly); ctx.clip();
        ctx.strokeStyle = col; ctx.globalAlpha = 0.28; ctx.lineWidth = 1;
        ctx.beginPath();
        for (let k = -h; k < w + h; k += 9) { ctx.moveTo(k, 0); ctx.lineTo(k + h, h); }
        ctx.stroke(); ctx.restore(); ctx.globalAlpha = 1;
      }
      if (bad.cut.length >= 2) {
        ctx.strokeStyle = col; ctx.lineWidth = 2;
        ctx.beginPath(); ctx.moveTo(X(bad.cut[0][0]), Y(bad.cut[0][1])); ctx.lineTo(X(bad.cut[1][0]), Y(bad.cut[1][1])); ctx.stroke();
      }
      feas = feas.length > 2 ? clipPoly(feas, (p) => -g(p)).poly : feas;
    }
    // input bounds box
    ctx.setLineDash([5, 4]); ctx.strokeStyle = pal.muted; ctx.lineWidth = 1.2;
    ctx.strokeRect(X(P.rotMax), Y(P.accMax), X(-P.rotMax) - X(P.rotMax), Y(-P.accMax) - Y(P.accMax));
    ctx.setLineDash([]);
    // admissible set outline
    if (rows.length && feas.length > 2) { pathPoly(feas); ctx.strokeStyle = pal.stbd; ctx.lineWidth = 2; ctx.stroke(); }
    // cost level sets around the unconstrained minimiser
    const sol = ctl.sol, x0 = ctl.x0, hd = ctl.hd;
    if (sol) {
      let c = 0.5 * (hd[0] * (sol.x[0] - x0[0]) ** 2 + hd[1] * (sol.x[1] - x0[1]) ** 2);
      const cMin = 0.5 * hd[0] * (0.08 * P.accMax) ** 2;
      const touching = c > cMin;
      if (!touching) c = cMin;
      ctx.strokeStyle = pal.muted; ctx.lineWidth = 1;
      [0.5, 1, 1.6].forEach((s, i) => {
        const cc = c * s * s;
        const rx = (Math.sqrt((2 * cc) / hd[1]) / (2 * dr)) * pw, ry = (Math.sqrt((2 * cc) / hd[0]) / (2 * da)) * ph;
        ctx.globalAlpha = i === 1 && touching ? 0.9 : 0.4;
        ctx.setLineDash(i === 1 && touching ? [] : [3, 3]);
        ctx.beginPath(); ctx.ellipse(X(x0[1]), Y(x0[0]), Math.max(rx, 0.5), Math.max(ry, 0.5), 0, 0, Math.PI * 2); ctx.stroke();
      });
      ctx.setLineDash([]); ctx.globalAlpha = 1;
    }
    // points
    const pd = [ctl.pd.acc, ctl.pd.rot];
    const cx = (r) => Math.min(Math.max(X(r), ml + 4), ml + pw - 4), cy = (a) => Math.min(Math.max(Y(a), mt + 4), mt + ph - 4);
    const pdX = cx(pd[1]), pdY = cy(pd[0]);
    const pr = own.preInput;
    ctx.strokeStyle = pal.muted; ctx.lineWidth = 1.5;
    const px = X(pr[1]), py = Y(pr[0]);
    ctx.beginPath(); ctx.moveTo(px - 4, py - 4); ctx.lineTo(px + 4, py + 4); ctx.moveTo(px + 4, py - 4); ctx.lineTo(px - 4, py + 4); ctx.stroke();
    if (sol) {
      const sx = X(sol.x[1]), sy = Y(sol.x[0]);
      const d = Math.hypot(sx - pdX, sy - pdY);
      if (d > 8) {
        ctx.strokeStyle = pal.accent; ctx.fillStyle = pal.accent; ctx.lineWidth = 1.6;
        const ux = (sx - pdX) / d, uy = (sy - pdY) / d;
        ctx.beginPath(); ctx.moveTo(pdX + ux * 6, pdY + uy * 6); ctx.lineTo(sx - ux * 7, sy - uy * 7); ctx.stroke();
        ctx.beginPath(); ctx.moveTo(sx - ux * 6, sy - uy * 6); ctx.lineTo(sx - ux * 13 - uy * 4, sy - uy * 13 + ux * 4); ctx.lineTo(sx - ux * 13 + uy * 4, sy - uy * 13 - ux * 4); ctx.closePath(); ctx.fill();
      }
      ctx.beginPath(); ctx.arc(sx, sy, 5.5, 0, Math.PI * 2);
      ctx.fillStyle = ctl.filterOn ? pal.accent : 'transparent'; ctx.fill();
      ctx.strokeStyle = pal.accent; ctx.lineWidth = 2; ctx.stroke();
      ctx.font = FONT; ctx.fillStyle = pal.ink; ctx.textAlign = sx > ml + pw - 40 ? 'right' : 'left';
      ctx.fillText(ctl.filterOn ? 'QP' : 'QP (off)', sx + (ctx.textAlign === 'right' ? -10 : 10), sy + (sy > pdY ? 12 : -12));
    }
    ctx.beginPath(); ctx.arc(pdX, pdY, 5, 0, Math.PI * 2); ctx.strokeStyle = pal.ink; ctx.lineWidth = 1.8; ctx.stroke();
    ctx.fillStyle = pal.ink; ctx.textAlign = pdX > ml + pw - 40 ? 'right' : 'left';
    ctx.fillText('PD', pdX + (ctx.textAlign === 'right' ? -10 : 10), pdY + (sol && Y(sol.x[0]) > pdY ? -12 : 12));
    ctx.restore();

    // axes
    ctx.font = MONO; ctx.fillStyle = pal.muted; ctx.textBaseline = 'top'; ctx.textAlign = 'center';
    [P.rotMax, 0, -P.rotMax].forEach((r) => ctx.fillText(fmtSig(r, 3), X(r), mt + ph + 5));
    ctx.textAlign = 'right'; ctx.textBaseline = 'middle';
    [P.accMax, 0, -P.accMax].forEach((a) => ctx.fillText(fmtSig(a, 2), ml - 6, Y(a)));
    ctx.font = FONT; ctx.textBaseline = 'top';
    ctx.textAlign = 'left'; ctx.fillStyle = pal.port; ctx.fillText('← port', ml, mt + ph + 22);
    ctx.textAlign = 'right'; ctx.fillStyle = pal.stbd; ctx.fillText('stbd →', ml + pw, mt + ph + 22);
    ctx.textAlign = 'center'; ctx.fillStyle = pal.muted; if (pw > 200) ctx.fillText('r [rad/s]', ml + pw / 2, mt + ph + 22);
    ctx.save(); ctx.translate(12, mt + ph / 2); ctx.rotate(-Math.PI / 2); ctx.textBaseline = 'middle'; ctx.fillText('a [m/s²]', 0, 0); ctx.restore();
  };

  /* ---------- signals ---------- */
  TC.drawSignals = function (cv, sim, pal, opts) {
    opts = opts || {};
    const { ctx, w, h } = fit(cv);
    const Lg = sim.log, P = sim.P, own = sim.own;
    const n = Lg.t.length;
    const ml = 52, mr = 12, mt = 4, mb = 22;
    let t0 = 0, t1 = isFinite(sim.tf) ? sim.tf : Math.max(1500, sim.t);
    if (!isFinite(sim.tf) && sim.t > 1500) { t0 = sim.t - 1500; t1 = sim.t; }
    const pw = w - ml - mr;
    const X = (t) => ml + ((t - t0) / (t1 - t0)) * pw;
    const i0 = Math.max(0, Math.floor(t0 / P.dt)), i1 = n - 1;
    const stride = Math.max(1, Math.floor((i1 - i0) / Math.max(pw, 1)));
    const vd = own ? own.vd : 5;
    const panels = [
      { title: opts.u || 'u', unit: 'm/s', series: [{ a: Lg.u, c: pal.ink }], refs: [{ v: vd, c: pal.muted, dash: [4, 3] }], auto: true, minSpan: 0.25 },
      { title: 'a', unit: 'm/s²', series: [{ a: Lg.aPd, c: pal.muted, dash: [4, 3] }, { a: Lg.a, c: pal.accent }], lim: P.accMax, d: 2 },
      { title: opts.r || 'r', unit: 'rad/s', series: [{ a: Lg.rPd, c: pal.muted, dash: [4, 3] }, { a: Lg.r, c: pal.accent }], lim: P.rotMax, d: 2 },
      { title: 'h̃', unit: 'm, TC clearance', clr: true },
    ];
    if (opts.extra) panels.push(opts.extra);
    if (opts.drop) for (let i = panels.length - 1; i >= 0; i--) if (opts.drop.includes(panels[i].title)) panels.splice(i, 1);
    const gap = 6;
    const ph = (h - mt - mb - gap * (panels.length - 1)) / panels.length;
    ctx.lineJoin = 'round';
    panels.forEach((pn, pi) => {
      const top = mt + pi * (ph + gap), bot = top + ph;
      let lo, hi;
      if (pn.lim) { lo = -pn.lim * 1.25; hi = pn.lim * 1.25; }
      else if (pn.auto) {
        lo = Infinity; hi = -Infinity;
        for (let i = i0; i <= i1; i += stride) { const v = pn.series[0].a[i]; if (v < lo) lo = v; if (v > hi) hi = v; }
        pn.refs.forEach((r) => { lo = Math.min(lo, r.v); hi = Math.max(hi, r.v); });
        if (!isFinite(lo)) { lo = 0; hi = 1; }
        const pad = Math.max(pn.minSpan || 0.25, (hi - lo) * 0.15); lo -= pad; hi += pad;
      } else {
        const D2 = 2 * P.rSafe;
        lo = -0.2 * D2; hi = 1.5 * D2;
        for (let i = i0; i <= i1; i += stride) for (const q of Lg.act[i] || []) { if (q[1] < lo) lo = q[1]; if (q[1] > hi) hi = q[1]; }
        hi = Math.min(hi, 6 * D2); lo = Math.max(lo, -3 * D2);
        const pad = (hi - lo) * 0.08; lo -= pad; hi += pad;
      }
      const Y = (v) => bot - ((v - lo) / (hi - lo)) * ph;
      ctx.fillStyle = pal.tint; ctx.fillRect(ml, top, pw, ph);
      // y ticks: bounds or nice values
      ctx.font = MONO; ctx.fillStyle = pal.muted; ctx.textAlign = 'right'; ctx.textBaseline = 'middle';
      let ticks;
      if (pn.lim) ticks = [-pn.lim, 0, pn.lim];
      let tst = 1;
      if (!pn.lim) { tst = niceStep(hi - lo, 2.2); ticks = []; for (let v = Math.ceil(lo / tst) * tst; v <= hi + 1e-12; v += tst) ticks.push(v); }
      const dAuto = Math.max(0, -Math.floor(Math.log10(tst) + 1e-9));
      ctx.strokeStyle = pal.rule; ctx.lineWidth = 1;
      ticks.forEach((v) => {
        const y = Y(v);
        if (y < top + 3 || y > bot - 3) return;
        ctx.beginPath(); ctx.moveTo(ml, y); ctx.lineTo(ml + pw, y); ctx.stroke();
        ctx.fillText(pn.lim ? fmtSig(v, pn.d + 1) : Math.abs(v) >= 1000 ? (v / 1000).toFixed(1) + 'k' : fmtSig(v, dAuto), ml - 6, y);
      });
      ctx.save(); ctx.beginPath(); ctx.rect(ml, top, pw, ph); ctx.clip();
      if (pn.lim) {
        ctx.strokeStyle = pal.muted; ctx.globalAlpha = 0.6; ctx.setLineDash([2, 3]);
        [pn.lim, -pn.lim].forEach((v) => { ctx.beginPath(); ctx.moveTo(ml, Y(v)); ctx.lineTo(ml + pw, Y(v)); ctx.stroke(); });
        ctx.setLineDash([]); ctx.globalAlpha = 1;
      }
      (pn.refs || []).forEach((r) => { ctx.strokeStyle = r.c; ctx.setLineDash(r.dash); ctx.beginPath(); ctx.moveTo(ml, Y(r.v)); ctx.lineTo(ml + pw, Y(r.v)); ctx.stroke(); ctx.setLineDash([]); });
      if (pn.series) pn.series.forEach((s) => {
        if (!s.a) return;
        ctx.strokeStyle = s.c; ctx.lineWidth = s.dash ? 1.3 : 1.8; ctx.setLineDash(s.dash || []);
        ctx.beginPath();
        for (let i = i0, first = true; i <= i1; i += stride) {
          const x = X(Lg.t[i]), y = Y(s.a[i]);
          if (first) { ctx.moveTo(x, y); first = false; } else ctx.lineTo(x, y);
        }
        ctx.stroke(); ctx.setLineDash([]);
      });
      if (pn.clr) {
        ctx.strokeStyle = pal.port; ctx.setLineDash([5, 4]); ctx.lineWidth = 1.2;
        ctx.beginPath(); ctx.moveTo(ml, Y(0)); ctx.lineTo(ml + pw, Y(0)); ctx.stroke(); ctx.setLineDash([]);
        const col = new Map(sim.ships.map((s) => [s.id, s.color]));
        const last = new Map();
        const paths = new Map();
        for (let i = i0; i <= i1; i += stride) {
          for (const q of Lg.act[i] || []) {
            let arr = paths.get(q[0]); if (!arr) { arr = []; paths.set(q[0], arr); }
            const prev = last.get(q[0]);
            arr.push([X(Lg.t[i]), Y(q[1]), prev == null || i - prev > stride * 1.5]);
            last.set(q[0], i);
          }
        }
        ctx.lineWidth = 1.8;
        for (const [id, arr] of paths) {
          ctx.strokeStyle = col.get(id) || pal.muted;
          ctx.beginPath();
          arr.forEach((p) => (p[2] ? ctx.moveTo(p[0], p[1]) : ctx.lineTo(p[0], p[1])));
          ctx.stroke();
        }
      }
      // now line
      ctx.strokeStyle = pal.accent; ctx.globalAlpha = 0.5; ctx.lineWidth = 1;
      ctx.beginPath(); ctx.moveTo(X(sim.t), top); ctx.lineTo(X(sim.t), bot); ctx.stroke(); ctx.globalAlpha = 1;
      ctx.restore();
      // title
      ctx.font = FONT; ctx.textAlign = 'left'; ctx.textBaseline = 'top';
      const label = pn.title + '  ';
      ctx.fillStyle = pal.ink; ctx.font = '600 13px Geist, system-ui, sans-serif'; ctx.fillText(label, ml + 6, top + 3);
      const lw = ctx.measureText(label).width;
      ctx.font = FONT; ctx.fillStyle = pal.muted; ctx.fillText(pn.unit, ml + 6 + lw, top + 3);
    });
    // time axis
    ctx.font = MONO; ctx.fillStyle = pal.muted; ctx.textAlign = 'center'; ctx.textBaseline = 'top';
    const st = niceStep(t1 - t0, Math.max(2, Math.floor(pw / 90)));
    for (let t = Math.ceil(t0 / st) * st; t <= t1 + 1e-9; t += st) {
      const x = X(t), lbl = t.toFixed(0), half = ctx.measureText(lbl).width / 2;
      ctx.textAlign = x + half > w - 2 ? 'right' : 'center';
      ctx.fillText(lbl, ctx.textAlign === 'right' ? w - 2 : x, h - mb + 5);
    }
    ctx.textAlign = 'left'; ctx.fillText('t [s]', 4, h - mb + 5);
  };
})();
