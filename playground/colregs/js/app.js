/* TCCBF Playground — UI wiring and main loop */
(function () {
  'use strict';
  const TC = window.TC;
  let ROOT = document, ACTIVE = false, raf = 0;   // ROOT: this mode's subtree; ACTIVE: its page is showing
  const $ = (s, r) => (r || ROOT).querySelector(s);
  const $$ = (s, r) => Array.from((r || ROOT).querySelectorAll(s));
  const esc = (s) => String(s).replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
  const nf0 = new Intl.NumberFormat('en-US', { maximumFractionDigits: 0 });
  const m0 = (v) => (isFinite(v) ? nf0.format(v) : '—');
  const colorFor = (i) => (i < TC.PAPER_COLORS.length ? TC.PAPER_COLORS[i] : TC.EXTRA_COLORS[(i - TC.PAPER_COLORS.length) % TC.EXTRA_COLORS.length]);

  const P = TC.defaults();
  const sim = new TC.Sim(P);
  const reduceMotion = window.matchMedia && matchMedia('(prefers-reduced-motion: reduce)').matches;
  const ui = {
    sc: null, defs: [], reciprocal: false, playing: false, finished: false, speed: 60, acc: 0,
    tool: 'inspect', selected: null, cam: 'chase', sceneMode: 'auto',
    show: { circles: true, barriers: true, zones: true, fan: true, plan: true, nominal: true, trails: true, wakes: true, vectors: false, ring: false, labels: true, grid: true },
    horizon: 1200, randomN: 6, seed: 7, newSpeed: 3,
    pred: null, nom: null, predDirty: true, lastPred: 0, predCost: 0, pal: null,
    tTrail: 0, tPlot: 0, tTable: 0, tStatus: 0,
  };

  /* ---------- controls spec ---------- */
  const SL = {
    ctl: [
      { k: 'gamma', l: 'CBF gain', s: 'γ', min: 0.005, max: 0.2, step: 0.005, d: 3 },
      { k: 'rSafe', l: 'Safety radius', s: 'r<sub>s</sub>', min: 200, max: 1000, step: 10, d: 0, u: 'm' },
      { k: 'kTurn', l: 'Turning-circle scale', s: 'k', min: 2, max: 20, step: 0.5, d: 1 },
      { k: 'rotMax', l: 'Max turn rate', s: 'r<sub>max</sub>', min: 0.01, max: 0.1, step: 0.0025, d: 4, u: 'rad/s' },
      { k: 'accMax', l: 'Max acceleration', s: 'a<sub>max</sub>', min: 0.01, max: 0.2, step: 0.005, d: 3, u: 'm/s²' },
    ],
    guid: [
      { k: 'vd', l: 'Own desired speed', s: 'v<sub>d</sub>', min: 1, max: 8, step: 0.1, d: 1, u: 'm/s', own: true },
      { k: 'los', l: 'LOS lookahead', s: 'Δ', min: 500, max: 5000, step: 50, d: 0, u: 'm' },
      { k: 'kpPsi', l: 'Heading gain', s: 'K<sub>ψ</sub>', min: 0.002, max: 0.05, step: 0.001, d: 3 },
      { k: 'kpU', l: 'Speed gain', s: 'K<sub>u</sub>', min: 0.002, max: 0.05, step: 0.001, d: 3 },
    ],
    risk: [
      { k: 'dcpaTh', l: 'DCPA threshold', min: 200, max: 4000, step: 50, d: 0, u: 'm' },
      { k: 'tcpaTh', l: 'TCPA threshold', min: 100, max: 3000, step: 50, d: 0, u: 's' },
      { k: 'distTh', l: 'Range threshold', min: 1000, max: 10000, step: 100, d: 0, u: 'm' },
    ],
    traffic: [
      { k: 'newSpeed', l: 'Speed of added ships', min: 0.5, max: 8, step: 0.1, d: 1, u: 'm/s', ui: true },
      { k: 'randomN', l: 'Random traffic ships', min: 2, max: 14, step: 1, d: 0, ui: true },
    ],
    disp: [{ k: 'horizon', l: 'Prediction horizon', min: 300, max: 2400, step: 60, d: 0, u: 's', ui: true }],
  };
  const WEIGHTS = [
    { k: 'wA', l: 'w<sub>a</sub>', t: 'Tracking weight on acceleration' },
    { k: 'wR', l: 'w<sub>r</sub>', t: 'Tracking weight on turn rate' },
    { k: 'wDA', l: 'w<sub>Δa</sub>', t: 'Rate weight on acceleration' },
    { k: 'wDR', l: 'w<sub>Δr</sub>', t: 'Rate weight on turn rate' },
    { k: 'wS', l: 'w<sub>s</sub>', t: 'Slack weight' },
  ];
  const TOGGLES = [
    { k: 'circles', l: 'Turning circles', d: 'Starboard circle used by the barrier, port circle dashed. R = k·u / r_max', sw: 'stbd' },
    { k: 'barriers', l: 'Barrier rings', d: 'Keep-out radius 2r_s + R for the circle centre, for each active target', sw: 'ring' },
    { k: 'zones', l: 'Safety zones', d: 'r_s disc around every ship, red while two zones overlap', sw: 'zone' },
    { k: 'fan', l: 'Admissible-turn fan', d: 'Constant turn-rate arcs: green satisfies every active barrier now, red violates one', sw: 'fan' },
    { k: 'plan', l: 'Predicted path', d: 'Closed-loop TCCBF rollout, ticks every 2 min, ring at predicted closest approach', sw: 'plan' },
    { k: 'nominal', l: 'Nominal path', d: 'Same rollout with the safety filter off (LOS-PD only)', sw: 'nom' },
    { k: 'trails', l: 'Trails', d: 'Travelled paths, coloured as in the paper figures', sw: 'trail' },
    { k: 'wakes', l: 'Wakes', d: 'Foam ribbons behind each hull', sw: 'wake' },
    { k: 'vectors', l: 'Velocity vectors', d: '6-minute ECDIS-style vectors', sw: 'vec' },
    { k: 'ring', l: 'Encounter range', d: 'Range threshold ring with head-on, port, stern and starboard sectors', sw: 'sect' },
    { k: 'labels', l: 'Labels', d: 'Name, speed and encounter for every ship', sw: 'lbl' },
    { k: 'grid', l: 'Chart grid', d: '1 km lines, 5 km bold', sw: 'grid' },
  ];
  const SPEEDS = [10, 30, 60, 120, 300];

  function sliderHTML(s) {
    const v = s.ui ? ui[s.k] : s.own ? 5 : P[s.k];
    const pct = ((v - s.min) / (s.max - s.min)) * 100;
    return `<div class="sl"><label for="p-${s.k}"><span>${s.l}${s.s ? ` <i>${s.s}</i>` : ''}</span><output id="o-${s.k}">${Number(v).toFixed(s.d)}${s.u ? ' ' + s.u : ''}</output></label>` +
      `<input type="range" id="p-${s.k}" min="${s.min}" max="${s.max}" step="${s.step}" value="${v}" style="--p:${pct}%"></div>`;
  }
  function setFill(inp) { inp.style.setProperty('--p', ((inp.value - inp.min) / (inp.max - inp.min)) * 100 + '%'); }
  function buildControls() {
    for (const key of Object.keys(SL)) { const el = $('#sl-' + key); if (el) el.innerHTML = SL[key].map(sliderHTML).join(''); }
    $('#weights').innerHTML = WEIGHTS.map((w) => `<label class="num" title="${w.t}"><span>${w.l}</span><input type="number" id="w-${w.k}" min="0" step="any" value="${P[w.k]}" inputmode="decimal"></label>`).join('');
    $('#toggles').innerHTML = TOGGLES.map((t) => `<label class="tg"><input type="checkbox" id="t-${t.k}" ${ui.show[t.k] ? 'checked' : ''}><span class="sw" aria-hidden="true"></span><span class="tx"><b>${t.l}</b><small>${t.d}</small></span><span class="swatch sw-${t.sw}" aria-hidden="true"></span></label>`).join('');
    $('#speeds').innerHTML = SPEEDS.map((s) => `<button type="button" class="chip" data-speed="${s}" aria-pressed="${s === ui.speed}">×${s}</button>`).join('');
    $('#scen').innerHTML = TC.SCENARIOS.map((s) => `<button type="button" class="stab" data-sc="${s.key}">${esc(s.label)}</button>`).join('');

    for (const key of Object.keys(SL)) for (const s of SL[key]) {
      const inp = $('#p-' + s.k);
      inp.addEventListener('input', () => {
        const v = parseFloat(inp.value);
        setFill(inp);
        $('#o-' + s.k).textContent = v.toFixed(s.d) + (s.u ? ' ' + s.u : '');
        if (s.ui) ui[s.k] = v;
        else if (s.own) { const o = sim.own; if (o) o.vd = v; const d = ui.defs.find((x) => x.own); if (d) d.vd = v; }
        else P[s.k] = v;
        if (s.k === 'randomN' && ui.sc && ui.sc.random) { clearTimeout(ui._rt); ui._rt = setTimeout(() => loadScenario(ui.sc.key), 250); }
        paramsChanged();
      });
    }
    WEIGHTS.forEach((w) => $('#w-' + w.k).addEventListener('change', (e) => { const v = parseFloat(e.target.value); if (isFinite(v) && v >= 0) { P[w.k] = Math.max(v, 1e-6); paramsChanged(); } else e.target.value = P[w.k]; }));
    TOGGLES.forEach((t) => $('#t-' + t.k).addEventListener('change', (e) => { ui.show[t.k] = e.target.checked; world.show = ui.show; ui.predDirty = true; syncLegend(); }));
    $$('[data-speed]').forEach((b) => b.addEventListener('click', () => { ui.speed = +b.dataset.speed; $$('[data-speed]').forEach((x) => x.setAttribute('aria-pressed', x === b)); }));
    $$('[data-sc]').forEach((b) => b.addEventListener('click', () => loadScenario(b.dataset.sc)));
    $$('[data-cam]').forEach((b) => b.addEventListener('click', () => setCam(b.dataset.cam)));
    $$('[data-tool]').forEach((b) => b.addEventListener('click', () => setTool(b.dataset.tool)));
    $$('[data-scene]').forEach((b) => b.addEventListener('click', () => { ui.sceneMode = b.dataset.scene; $$('[data-scene]').forEach((x) => x.setAttribute('aria-pressed', x === b)); applyTheme(); }));
    $$('[data-filter]').forEach((b) => b.addEventListener('click', () => { P.filter = b.dataset.filter === 'on'; syncSeg('[data-filter]', b); paramsChanged(); }));
    $$('[data-traffic]').forEach((b) => b.addEventListener('click', () => { ui.reciprocal = b.dataset.traffic === 'all'; sim.reciprocal = ui.reciprocal; syncSeg('[data-traffic]', b); sim.updateControls(); paramsChanged(); }));
    $$('.tabs [role=tab]').forEach((b) => b.addEventListener('click', () => {
      $$('.tabs [role=tab]').forEach((x) => x.setAttribute('aria-selected', x === b));
      $$('.pane').forEach((p) => { p.hidden = p.id !== b.getAttribute('aria-controls'); });
    }));
    $('#exactRdot').addEventListener('change', (e) => { P.exactRdot = e.target.checked; paramsChanged(); });
    $('#absBearing').addEventListener('change', (e) => { P.absBearing = e.target.checked; paramsChanged(); });
    $('#latch').addEventListener('change', (e) => { P.latch = e.target.checked; sim.ships.forEach((s) => { s.latch = null; }); paramsChanged(); });
    $('#btnPlay').addEventListener('click', togglePlay);
    $('#btnStep').addEventListener('click', () => stepBy(10));
    $('#btnReset').addEventListener('click', () => loadScenario(ui.sc.key, true));
    $('#btnRandom').addEventListener('click', () => { ui.seed = (ui.seed * 48271) % 2147483647; loadScenario('random'); });
    $('#btnPaper').addEventListener('click', restorePaper);
    $('#btnHome').addEventListener('click', () => setCam(ui.cam));
    $('#encBody').addEventListener('click', (e) => { const tr = e.target.closest('tr[data-id]'); if (tr) select(+tr.dataset.id); });
  }
  function syncSeg(sel, b) { $$(sel).forEach((x) => x.setAttribute('aria-pressed', x === b)); }
  function syncLegend() { $$('.hud-legend [data-k]').forEach((el) => { el.hidden = !ui.show[el.dataset.k]; }); }

  function restorePaper() {
    const d = TC.defaults();
    for (const k of Object.keys(d)) if (k !== 'filter') P[k] = d[k];
    for (const key of ['ctl', 'guid', 'risk']) for (const s of SL[key]) {
      const v = s.own ? 5 : P[s.k];
      $('#p-' + s.k).value = v; setFill($('#p-' + s.k)); $('#o-' + s.k).textContent = Number(v).toFixed(s.d) + (s.u ? ' ' + s.u : '');
      if (s.own) { const o = sim.own; if (o) o.vd = 5; const od = ui.defs.find((x) => x.own); if (od) od.vd = 5; }
    }
    WEIGHTS.forEach((w) => { $('#w-' + w.k).value = P[w.k]; });
    $('#exactRdot').checked = P.exactRdot; $('#absBearing').checked = P.absBearing; $('#latch').checked = P.latch;
    sim.ships.forEach((s) => { s.latch = null; });
    paramsChanged();
  }

  function paramsChanged() {
    sim.updateControls();
    ui.predDirty = true; ui.lastPred = 0;
    const o = sim.own;
    const R = o ? (P.kTurn * o.state[3]) / P.rotMax : 0;
    $('#rReadout').textContent = `R = k·u / r_max = ${m0(R)} m, barrier radius 2r_s + R = ${m0(2 * P.rSafe + R)} m`;
  }

  /* ---------- scenarios ---------- */
  function loadScenario(key, keep) {
    const sc = TC.SCENARIOS.find((s) => s.key === key) || TC.SCENARIOS[0];
    const changed = !ui.sc || ui.sc.key !== sc.key;
    ui.sc = sc;
    if (!keep) {
      const ships = sc.random ? sc.ships(ui.randomN, ui.seed) : sc.ships();
      ui.defs = ships.map((d, i) => ({ ...d, uid: i + 1, color: colorFor(i) }));
      ui.reciprocal = sc.reciprocal;
      const od = ui.defs.find((d) => d.own), vin = $('#p-vd');
      if (od && vin) od.vd = parseFloat(vin.value);
      syncSeg('[data-traffic]', $(`[data-traffic="${ui.reciprocal ? 'all' : 'own'}"]`));
    }
    sim.load(ui.defs.map((d) => ({ ...d, wp: [d.wp[0].slice(), d.wp[1].slice()] })), { tf: sc.tf, reciprocal: ui.reciprocal });
    world.syncShips(sim);
    world.setHome(sc.view);
    if (changed) world.setView(ui.cam, !ui.booted);
    ui.acc = 0; ui.finished = false; ui.pred = ui.nom = null; ui.predDirty = true; ui.lastPred = 0;
    if (ui.selected != null && !sim.ships.some((s) => s.id === ui.selected)) ui.selected = null;
    $$('[data-sc]').forEach((b) => b.setAttribute('aria-pressed', b.dataset.sc === sc.key));
    $('#scNote').textContent = sc.note;
    $('#randomBox').hidden = !sc.random;
    $('#toast').hidden = true;
    world.updateTrails(sim);
    try { if (ACTIVE) history.replaceState(null, '', '#ships/' + sc.key); } catch (e) { /* sandboxed */ }
    paramsChanged();
    refreshPanels(true);
  }

  function addShip(p0, hdg) {
    const uid = Math.max(0, ...ui.defs.map((d) => d.uid)) + 1;
    const nT = ui.defs.filter((d) => !d.own).length + 1;
    const def = {
      name: `Ship ${nT}`, short: `S${nT}`, uid, color: colorFor(uid - 1), vd: ui.newSpeed,
      wp: [[p0.x, p0.y], [p0.x + 40000 * Math.cos(hdg), p0.y + 40000 * Math.sin(hdg)]], spawnT: sim.t,
    };
    ui.defs.push(def);
    sim.spawn({ ...def, wp: [def.wp[0].slice(), def.wp[1].slice()] });
    sim.updateControls(); world.syncShips(sim); world.updateTrails(sim);
    ui.predDirty = true; ui.lastPred = 0; ui.finished = false;
    select(uid);
  }
  function removeShip(id) {
    const s = sim.ships.find((x) => x.id === id);
    if (!s || s.own) return;
    sim.remove(id);
    ui.defs = ui.defs.filter((d) => d.uid !== id);
    if (ui.selected === id) ui.selected = null;
    sim.updateControls(); world.syncShips(sim);
    ui.predDirty = true; ui.lastPred = 0;
    refreshPanels(true);
  }
  function select(id) { ui.selected = id; refreshPanels(true); }

  /* ---------- playback ---------- */
  function setPlaying(on) {
    ui.playing = on && !ui.finished;
    const b = $('#btnPlay');
    b.setAttribute('aria-label', ui.playing ? 'Pause' : 'Play');
    b.classList.toggle('playing', ui.playing);
  }
  function togglePlay() {
    if (ui.finished) { loadScenario(ui.sc.key, true); setPlaying(true); return; }
    setPlaying(!ui.playing);
  }
  function stepBy(n) {
    if (ui.finished) return;
    for (let i = 0; i < n && sim.t < sim.tf; i++) sim.step();
    world.syncShips(sim);
    ui.acc = 0; ui.predDirty = true; ui.lastPred = 0;
    if (sim.t >= sim.tf) finish();
    refreshPanels(true);
  }
  function finish() {
    ui.finished = true; setPlaying(false);
    const st = sim.stats;
    const t = $('#toast');
    t.innerHTML = `<b>Scenario complete</b><span>Closest approach ${m0(st.minSep)} m at t = ${m0(st.minSepT)} s · zone overlaps ${st.breaches} · max cross-track ${m0(st.maxCte)} m</span><button type="button" class="btn small" id="btnReplay">Replay</button>`;
    t.hidden = false;
    $('#btnReplay').addEventListener('click', () => { loadScenario(ui.sc.key, true); setPlaying(true); });
  }

  function setCam(mode, keepTween) {
    ui.cam = mode;
    $$('[data-cam]').forEach((b) => b.setAttribute('aria-pressed', b.dataset.cam === mode));
    world.setView(mode, false);
  }
  function setTool(tool) {
    ui.tool = tool;
    $$('[data-tool]').forEach((b) => b.setAttribute('aria-pressed', b.dataset.tool === tool));
    const hint = $('#toolHint');
    hint.hidden = tool === 'inspect';
    hint.textContent = tool === 'add' ? 'Add ship: click the water to drop a ship aimed at the own ship, or drag to set its heading.' : tool === 'remove' ? 'Remove: click a target ship.' : '';
    world.renderer.domElement.style.cursor = tool === 'add' ? 'crosshair' : '';
  }

  /* ---------- theme ---------- */
  function applyTheme() {
    ui.pal = TC.readPalette();
    const night = ui.sceneMode === 'night' || (ui.sceneMode === 'auto' && ui.pal.dark);
    world.setNight(night);
    refreshPanels(true);
  }

  /* ---------- panels ---------- */
  function refreshPanels(force) {
    drawPlots();
    drawTable();
    drawStatus();
  }
  function drawPlots() {
    if (!ui.pal) ui.pal = TC.readPalette();
    TC.drawInputPlane($('#cvInput'), sim, ui.pal);
    TC.drawSignals($('#cvSig'), sim, ui.pal);
    const o = sim.own;
    const c = o && o.ctl;
    $('#qpInfo').textContent = c ? `${c.enc.filter((e) => e.active).length} barrier row${c.enc.filter((e) => e.active).length === 1 ? '' : 's'} · slack ${c.slack < 1e-6 ? '0' : c.slack.toExponential(1)} · ${c.ms.toFixed(2)} ms` : '';
  }
  function drawTable() {
    const o = sim.own, body = $('#encBody');
    if (!o || !o.ctl) { body.innerHTML = '<tr><td colspan="6" class="empty">No own ship.</td></tr>'; return; }
    const enc = o.ctl.enc.slice().sort((a, b) => a.dist - b.dist);
    if (!enc.length) { body.innerHTML = '<tr><td colspan="6" class="empty">No traffic. Pick Add ship in the Traffic tab and click the water.</td></tr>'; return; }
    const byId = new Map(sim.ships.map((s) => [s.id, s]));
    body.innerHTML = enc.map((e) => {
      const s = byId.get(e.id);
      const E = TC.ENC[e.cls];
      const badge = e.cls > 0 ? `<span class="badge b-${E.key}">${E.label}<em>${E.role}${e.latched ? ' · held' : ''}</em></span>` : `<span class="badge b-none">No risk</span>`;
      const tcpa = e.tcpa < 0 ? 'past' : isFinite(e.tcpa) ? m0(e.tcpa) : '∞';
      const clr = e.active ? `<b class="${e.row.clr < 0 ? 'neg' : ''}">${m0(e.row.clr)}</b>` : `<span class="dim">${m0(e.row.clr)}</span>`;
      return `<tr data-id="${e.id}" class="${ui.selected === e.id ? 'sel' : ''}${e.active ? ' act' : ''}">` +
        `<td><span class="dot" style="background:${esc(s ? s.color : '#888')}"></span>${esc(s ? s.short : e.id)}${e.active ? '<span class="live" title="Barrier active in the QP"></span>' : ''}</td>` +
        `<td>${badge}</td><td class="n">${m0(e.dist)}</td><td class="n">${m0(e.dcpa)}</td><td class="n">${tcpa}</td><td class="n">${clr}</td></tr>`;
    }).join('');
  }
  function drawStatus() {
    const o = sim.own;
    const st = sim.stats;
    const tf = isFinite(sim.tf) ? ` / ${m0(sim.tf)}` : '';
    $('#sTime').textContent = `t ${m0(sim.t)} s`;
    $('#prog').style.width = isFinite(sim.tf) ? `${Math.min(100, (100 * sim.t) / sim.tf)}%` : '0%';
    if (!o) return;
    const psiDeg = ((TC.wrapPi(o.state[2]) * 180) / Math.PI);
    $('#sSpeed').textContent = `${o.state[3].toFixed(2)} m/s`;
    $('#sHdg').textContent = `${((90 - psiDeg + 360) % 360).toFixed(1)}°`;
    $('#sXte').textContent = `${m0(Math.abs(sim.log.cte[sim.log.cte.length - 1] || 0))} m`;
    const sep = sim.log.sep[sim.log.sep.length - 1];
    $('#sSep').textContent = `${m0(sep)} m`;
    $('#sMin').textContent = `${m0(st.minSep)} m`;
    const pr = ui.pred;
    $('#sPred').textContent = pr && isFinite(pr.minSep) ? `${m0(pr.minSep)} m` : '—';
    $('#sPredT').textContent = pr && isFinite(pr.minSep) ? `Predicted, in ${m0(pr.minSepT)} s` : 'Predicted closest';
    const c = o.ctl;
    const nAct = c ? c.enc.filter((e) => e.active).length : 0;
    let state, cls;
    if (st.inBreach) { state = 'Safety zones overlap'; cls = 'bad'; }
    else if (!P.filter) { state = 'Filter off · LOS-PD only'; cls = 'off'; }
    else if (c && c.slack > 1e-6) { state = 'Barrier relaxed by slack'; cls = 'warn'; }
    else if (c && c.actCbf > 0) { state = `Barrier binding · ${c.actCbf} of ${nAct}`; cls = 'on'; }
    else if (nAct > 0) { state = `${nAct} barrier${nAct > 1 ? 's' : ''} watched`; cls = 'watch'; }
    else { state = 'Clear · tracking route'; cls = 'clear'; }
    const pill = $('#sPill');
    pill.textContent = state; pill.className = 'pill ' + cls;
  }

  /* ---------- picking ---------- */
  function pickShip(p) {
    let best = null, bd = 520;
    for (const s of sim.ships) {
      const d = Math.hypot(s.state[0] - p.x, s.state[1] - p.y);
      if (d < bd) { bd = d; best = s; }
    }
    return best;
  }
  function bindPointer() {
    const cv = world.renderer.domElement, view = $('#view');
    let down = null, drag = null;
    view.addEventListener('pointerdown', (e) => {
      if (e.target !== cv) return;
      down = { x: e.clientX, y: e.clientY };
      if (ui.tool === 'add' && e.button === 0) {
        const p = world.pickWater(e.clientX, e.clientY);
        if (p) { drag = { p0: p, p1: p }; world.controls.enabled = false; world.setGhost(p, p, P.rSafe); }
      }
    }, true);
    window.addEventListener('pointermove', (e) => {
      if (!ACTIVE) return;
      if (drag) { const p = world.pickWater(e.clientX, e.clientY); if (p) { drag.p1 = p; world.setGhost(drag.p0, p, P.rSafe); } return; }
      if (e.target === cv && ui.tool !== 'add' && !e.buttons) {
        const p = world.pickWater(e.clientX, e.clientY), s = p && pickShip(p);
        cv.style.cursor = s && !(ui.tool === 'remove' && s.own) ? 'pointer' : '';
      }
    });
    window.addEventListener('pointerup', (e) => {
      if (!ACTIVE) return;
      if (drag) {
        const { p0, p1 } = drag; drag = null; down = null;
        world.setGhost(null); world.controls.enabled = ui.cam !== 'bridge';
        const dx = p1.x - p0.x, dy = p1.y - p0.y;
        let hdg;
        if (Math.hypot(dx, dy) < 200) { const o = sim.own; hdg = o ? Math.atan2(o.state[1] - p0.y, o.state[0] - p0.x) : Math.PI; }
        else hdg = Math.atan2(dy, dx);
        addShip(p0, hdg);
        return;
      }
      if (!down || e.target !== cv) { down = null; return; }
      const moved = Math.hypot(e.clientX - down.x, e.clientY - down.y); down = null;
      if (moved > 6) return;
      const p = world.pickWater(e.clientX, e.clientY);
      const s = p && pickShip(p);
      if (ui.tool === 'remove') { if (s && !s.own) removeShip(s.id); }
      else select(s ? s.id : null);
    });
  }

  /* ---------- prediction ---------- */
  function computePred() {
    const t0 = performance.now();
    const dtR = ui.horizon > 1500 ? 3 : 2;
    const own = sim.own;
    ui.pred = own ? TC.rollout(sim, ui.horizon, dtR, P.filter) : null;
    ui.nom = own && ui.show.nominal && P.filter ? TC.rollout(sim, ui.horizon, dtR, false) : null;
    world.setPrediction(ui.pred, ui.nom, sim);
    ui.predCost = performance.now() - t0;
  }

  /* ---------- loop ---------- */
  let world;
  let last = performance.now();
  function frame(now) {
    const dt = Math.min(0.1, (now - last) / 1000);
    last = now;
    let stepped = 0;
    if (ui.playing && !ui.finished) {
      ui.acc += dt * ui.speed;
      const maxN = 900;
      while (ui.acc >= P.dt && stepped < maxN) {
        sim.step(); ui.acc -= P.dt; stepped++;
        if (sim.t >= sim.tf) { finish(); break; }
      }
      if (stepped >= maxN) ui.acc = 0;
      if (stepped) { world.syncShips(sim); ui.predDirty = true; }
    }
    const interval = ui.playing ? Math.min(250, Math.max(16, ui.predCost * 5)) : 0;
    if (ui.predDirty && now - ui.lastPred >= interval) { computePred(); ui.lastPred = now; ui.predDirty = false; }
    if (ui.show.fan) world.setFan(TC.fan(sim.own, P, 35, 900)); else world.setFan(null);
    if (now - ui.tTrail > 200) { world.updateTrails(sim); ui.tTrail = now; }
    const alpha = ui.playing ? Math.min(1, ui.acc / P.dt) : 1;
    world.show = ui.show;
    world.update(sim, alpha, dt, ui);
    if (stepped || now - ui.tPlot > 400) {
      if (now - ui.tPlot > 90) { drawPlots(); ui.tPlot = now; }
      if (now - ui.tTable > 180) { drawTable(); ui.tTable = now; }
      if (now - ui.tStatus > 90) { drawStatus(); ui.tStatus = now; }
    }
    raf = ACTIVE ? requestAnimationFrame(frame) : 0;
  }

  function boot(key) {
    try {
      world = new TC.World($('#view'), $('#labels'));
    } catch (err) {
      $('#view').classList.add('nogl');
      $('#glError').hidden = false;
      console.error(err);
      return;
    }
    world.show = ui.show;
    buildControls();
    bindPointer();
    syncLegend();
    loadScenario(TC.SCENARIOS.some((s) => s.key === key) ? key : 'paper');
    ui.booted = true;
    applyTheme();
    const themeIfActive = () => { if (ACTIVE) applyTheme(); };
    if (window.matchMedia) matchMedia('(prefers-color-scheme: dark)').addEventListener('change', themeIfActive);
    new MutationObserver(themeIfActive).observe(document.documentElement, { attributes: true, attributeFilter: ['data-theme', 'class'] });
    const ro = new ResizeObserver(() => ACTIVE && refreshPanels(true));
    ro.observe($('#cvInput')); ro.observe($('#cvSig'));
    window.addEventListener('keydown', (e) => {
      if (!ACTIVE) return;
      if (e.target.closest('input, textarea, select')) return;
      if (e.code === 'Space') { e.preventDefault(); togglePlay(); }
      else if (e.key === 'r' || e.key === 'R') loadScenario(ui.sc.key, true);
      else if (e.key === '.') stepBy(10);
      else if (['1', '2', '3', '4'].includes(e.key)) setCam(['chase', 'top', 'overview', 'bridge'][+e.key - 1]);
    });
    setPlaying(!reduceMotion);
    mode.app = TC.app = { sim, ui, world, loadScenario, setCam, setTool, addShip, stepBy, setPlaying };
  }

  /* Mode API used by main.js: both playgrounds share one page, only the visible one runs. */
  const mode = {
    app: null,
    has: (key) => TC.SCENARIOS.some((s) => s.key === key),
    activate(root, key) {
      ACTIVE = true;
      if (ROOT === document) { ROOT = root; boot(key); }
      else {
        if (world) world.resize();
        if (key && mode.has(key) && key !== ui.sc.key) loadScenario(key);
        else if (ui.sc) { try { history.replaceState(null, '', '#ships/' + ui.sc.key); } catch (e) { /* sandboxed */ } }
        if (world) applyTheme();
      }
      if (mode.app) TC.app = mode.app;
      if (world && !raf) raf = requestAnimationFrame((t) => { last = t; frame(t); });
    },
    deactivate() {
      ACTIVE = false;
      if (raf) cancelAnimationFrame(raf);
      raf = 0;
    },
    load(key) { if (world && mode.has(key) && key !== ui.sc.key) loadScenario(key); },
  };
  (TC.modes = TC.modes || {}).ships = mode;
})();
