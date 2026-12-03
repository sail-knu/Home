/* TCCBF Multi-Robot — UI wiring and main loop */
(function () {
  'use strict';
  const TC = window.TC;
  let ROOT = document, ACTIVE = false, raf = 0;   // ROOT: this mode's subtree; ACTIVE: its page is showing
  const $ = (s, r) => (r || ROOT).querySelector(s);
  const $$ = (s, r) => Array.from((r || ROOT).querySelectorAll(s));
  const esc = (s) => String(s).replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
  const f2 = (v) => (isFinite(v) ? v.toFixed(2) : '—');

  const P = TC.robotDefaults();
  const sim = new TC.RobotSim(P);
  const reduceMotion = window.matchMedia && matchMedia('(prefers-reduced-motion: reduce)').matches;
  const ui = {
    sc: null, defs: [], counts: {}, seed: 7, playing: false, finished: false, speed: 1, acc: 0,
    tool: 'inspect', selected: null, cam: 'orbit',
    show: { tcAll: true, circles: true, barriers: true, zones: true, fan: true, plan: true, trails: true, goals: true, labels: true, vectors: false },
    horizon: 5, n: 8, pred: null, predDirty: true, lastPred: 0, predCost: 0, pal: null,
    tTrail: 0, tPlot: 0, tTable: 0, tStatus: 0, doneHold: 0,
  };
  const proxy = () => ({ ships: sim.robots, P, isControlled: () => true });

  const SL = {
    ctl: [
      { k: 'gamma', l: 'CBF gain', s: 'γ', min: 0.2, max: 5, step: 0.1, d: 1 },
      { k: 'rSafe', l: 'Safety radius', s: 'r<sub>s</sub>', min: 0.1, max: 0.5, step: 0.01, d: 2, u: 'm' },
      { k: 'kTurn', l: 'Turning-circle scale', s: 'k', min: 0, max: 4, step: 0.1, d: 1 },
      { k: 'rMin', l: 'Circle radius floor', s: 'R<sub>0</sub>', min: 0, max: 0.5, step: 0.01, d: 2, u: 'm' },
      { k: 'rotMax', l: 'Max turn rate', s: 'ω<sub>max</sub>', min: 0.5, max: 4, step: 0.1, d: 1, u: 'rad/s' },
      { k: 'accMax', l: 'Max acceleration', s: 'a<sub>max</sub>', min: 0.2, max: 2, step: 0.05, d: 2, u: 'm/s²' },
    ],
    guid: [
      { k: 'vMax', l: 'Top speed', s: 'v<sub>max</sub>', min: 0.1, max: 1.2, step: 0.05, d: 2, u: 'm/s' },
      { k: 'los', l: 'LOS lookahead', s: 'Δ', min: 0.1, max: 2, step: 0.05, d: 2, u: 'm' },
      { k: 'kpPsi', l: 'Heading gain', s: 'K<sub>ψ</sub>', min: 0.5, max: 6, step: 0.1, d: 1 },
      { k: 'kpU', l: 'Speed gain', s: 'K<sub>v</sub>', min: 0.5, max: 5, step: 0.1, d: 1 },
      { k: 'kGoal', l: 'Goal approach gain', s: 'k<sub>g</sub>', min: 0.2, max: 3, step: 0.1, d: 1 },
      { k: 'cruise', l: 'Cruise floor', s: 'c', min: 0, max: 1, step: 0.05, d: 2 },
    ],
    risk: [
      { k: 'dcpaTh', l: 'DCPA threshold', min: 0.2, max: 3, step: 0.05, d: 2, u: 'm' },
      { k: 'tcpaTh', l: 'TCPA threshold', min: 1, max: 15, step: 0.5, d: 1, u: 's' },
      { k: 'distTh', l: 'Range threshold', min: 0.5, max: 5, step: 0.1, d: 1, u: 'm' },
    ],
    scen: [{ k: 'n', l: 'Robots', min: 2, max: 24, step: 1, d: 0, ui: true }],
    disp: [{ k: 'horizon', l: 'Prediction horizon', min: 1, max: 12, step: 0.5, d: 1, u: 's', ui: true }],
  };
  const WEIGHTS = [
    { k: 'wA', l: 'w<sub>a</sub>' }, { k: 'wR', l: 'w<sub>ω</sub>' }, { k: 'wDA', l: 'w<sub>Δa</sub>' }, { k: 'wDR', l: 'w<sub>Δω</sub>' }, { k: 'wS', l: 'w<sub>s</sub>' },
  ];
  const TOGGLES = [
    { k: 'tcAll', l: 'Turning circles, all robots', d: 'Each robot\'s starboard circle, R = R₀ + k·v / ω_max', sw: 'stbd' },
    { k: 'circles', l: 'Selected robot\'s circles', d: 'Centre, spoke and the dashed port circle', sw: 'stbd' },
    { k: 'barriers', l: 'Barrier rings', d: 'Keep-out radius 2r_s + R around each neighbour in the selected robot\'s QP', sw: 'ring' },
    { k: 'zones', l: 'Safety discs', d: 'r_s disc around each robot, red while two overlap', sw: 'zone' },
    { k: 'fan', l: 'Admissible-turn fan', d: 'Selected robot\'s constant turn-rate arcs, green if every active barrier holds', sw: 'fan' },
    { k: 'plan', l: 'Predicted paths', d: 'Closed-loop rollout of the whole team over the horizon', sw: 'nom' },
    { k: 'trails', l: 'Trails', d: 'Driven paths', sw: 'trail' },
    { k: 'goals', l: 'Goals and reference lines', d: 'Goal flags and the start-to-goal line the LOS guidance follows', sw: 'lbl' },
    { k: 'labels', l: 'Labels', d: 'Name, speed and state', sw: 'lbl' },
    { k: 'vectors', l: 'Velocity vectors', d: '2-second vectors', sw: 'vec' },
  ];
  const SPEEDS = [0.25, 0.5, 1, 2, 4];

  const fmtV = (s, v) => Number(v).toFixed(s.d) + (s.u ? ' ' + s.u : '');
  function sliderHTML(s) {
    const v = s.ui ? ui[s.k] : P[s.k];
    const pct = ((v - s.min) / (s.max - s.min)) * 100;
    return `<div class="sl"><label for="p-${s.k}"><span>${s.l}${s.s ? ` <i>${s.s}</i>` : ''}</span><output id="o-${s.k}">${fmtV(s, v)}</output></label>` +
      `<input type="range" id="p-${s.k}" min="${s.min}" max="${s.max}" step="${s.step}" value="${v}" style="--p:${pct}%"></div>`;
  }
  const setFill = (inp) => inp.style.setProperty('--p', ((inp.value - inp.min) / (inp.max - inp.min)) * 100 + '%');
  function setSlider(k, v) {
    const inp = $('#p-' + k); if (!inp) return;
    const s = Object.values(SL).flat().find((x) => x.k === k);
    inp.value = v; setFill(inp); $('#o-' + k).textContent = fmtV(s, v);
  }
  const syncSeg = (sel, b) => $$(sel).forEach((x) => x.setAttribute('aria-pressed', x === b));

  function buildControls() {
    for (const key of Object.keys(SL)) { const el = $('#sl-' + key); if (el) el.innerHTML = SL[key].map(sliderHTML).join(''); }
    $('#weights').innerHTML = WEIGHTS.map((w) => `<label class="num"><span>${w.l}</span><input type="number" id="w-${w.k}" min="0" step="any" value="${P[w.k]}" inputmode="decimal"></label>`).join('');
    $('#toggles').innerHTML = TOGGLES.map((t) => `<label class="tg"><input type="checkbox" id="t-${t.k}" ${ui.show[t.k] ? 'checked' : ''}><span class="sw" aria-hidden="true"></span><span class="tx"><b>${t.l}</b><small>${t.d}</small></span><span class="swatch lab sw-${t.sw}" aria-hidden="true"></span></label>`).join('');
    $('#speeds').innerHTML = SPEEDS.map((s) => `<button type="button" class="chip" data-speed="${s}" aria-pressed="${s === ui.speed}">×${s}</button>`).join('');
    $('#scen').innerHTML = TC.ROBOT_SCENARIOS.map((s) => `<button type="button" class="stab" data-sc="${s.key}">${esc(s.label)}</button>`).join('');

    for (const key of Object.keys(SL)) for (const s of SL[key]) {
      const inp = $('#p-' + s.k);
      inp.addEventListener('input', () => {
        const v = parseFloat(inp.value);
        setFill(inp); $('#o-' + s.k).textContent = fmtV(s, v);
        if (s.ui) ui[s.k] = v; else P[s.k] = v;
        if (s.k === 'n') { ui.counts[ui.sc.key] = v; clearTimeout(ui._nt); ui._nt = setTimeout(() => loadScenario(ui.sc.key), 200); return; }
        paramsChanged();
      });
    }
    WEIGHTS.forEach((w) => $('#w-' + w.k).addEventListener('change', (e) => { const v = parseFloat(e.target.value); if (isFinite(v) && v >= 0) { P[w.k] = Math.max(v, 1e-6); paramsChanged(); } else e.target.value = P[w.k]; }));
    TOGGLES.forEach((t) => $('#t-' + t.k).addEventListener('change', (e) => { ui.show[t.k] = e.target.checked; world.show = ui.show; ui.predDirty = true; syncLegend(); }));
    $$('[data-speed]').forEach((b) => b.addEventListener('click', () => { ui.speed = +b.dataset.speed; syncSeg('[data-speed]', b); }));
    $$('[data-sc]').forEach((b) => b.addEventListener('click', () => loadScenario(b.dataset.sc)));
    $$('[data-cam]').forEach((b) => b.addEventListener('click', () => setCam(b.dataset.cam)));
    $$('[data-tool]').forEach((b) => b.addEventListener('click', () => setTool(b.dataset.tool)));
    $$('[data-filter]').forEach((b) => b.addEventListener('click', () => { P.filter = b.dataset.filter === 'on'; syncSeg('[data-filter]', b); paramsChanged(); }));
    $$('[data-side]').forEach((b) => b.addEventListener('click', () => { P.sideRule = b.dataset.side; syncSeg('[data-side]', b); paramsChanged(); }));
    $$('.tabs [role=tab]').forEach((b) => b.addEventListener('click', () => {
      $$('.tabs [role=tab]').forEach((x) => x.setAttribute('aria-selected', x === b));
      $$('.pane').forEach((p) => { p.hidden = p.id !== b.getAttribute('aria-controls'); });
    }));
    $('#aheadOnly').addEventListener('change', (e) => { P.aheadOnly = e.target.checked; paramsChanged(); });
    $('#latch').addEventListener('change', (e) => { P.latch = e.target.checked; sim.robots.forEach((r) => { r.latch = null; }); paramsChanged(); });
    $('#exactRdot').addEventListener('change', (e) => { P.exactRdot = e.target.checked; paramsChanged(); });
    $('#btnPlay').addEventListener('click', togglePlay);
    $('#btnStep').addEventListener('click', () => stepBy(10));
    $('#btnReset').addEventListener('click', () => loadScenario(ui.sc.key, true));
    $('#btnRandom').addEventListener('click', () => { ui.seed = (ui.seed * 48271) % 2147483647; loadScenario('random'); });
    $('#btnDefaults').addEventListener('click', restoreDefaults);
    $('#btnHome').addEventListener('click', () => setCam(ui.cam));
    $('#btnBench').addEventListener('click', runBenchmark);
    $('#robBody').addEventListener('click', (e) => { const tr = e.target.closest('tr[data-id]'); if (tr) select(+tr.dataset.id); });
  }
  function syncLegend() { $$('.hud-legend [data-k]').forEach((el) => { el.hidden = !ui.show[el.dataset.k]; }); }

  function restoreDefaults() {
    const d = TC.robotDefaults();
    for (const k of Object.keys(d)) if (k !== 'filter') P[k] = d[k];
    for (const key of ['ctl', 'guid', 'risk']) for (const s of SL[key]) setSlider(s.k, P[s.k]);
    WEIGHTS.forEach((w) => { $('#w-' + w.k).value = P[w.k]; });
    $('#aheadOnly').checked = P.aheadOnly; $('#latch').checked = P.latch; $('#exactRdot').checked = P.exactRdot;
    syncSeg('[data-side]', $(`[data-side="${P.sideRule}"]`));
    sim.robots.forEach((r) => { r.latch = null; });
    paramsChanged();
  }
  function paramsChanged() {
    sim.updateControls();
    ui.predDirty = true; ui.lastPred = 0;
    const Rmax = P.rMin + (P.kTurn * P.vMax) / P.rotMax;
    $('#rReadout').textContent = `R = R0 + k·v / ω_max: ${P.rMin.toFixed(2)} m stopped, ${Rmax.toFixed(2)} m at v_max. Barrier radius up to ${(2 * P.rSafe + Rmax).toFixed(2)} m.`;
  }

  /* ---------- scenarios ---------- */
  function loadScenario(key, keep) {
    const sc = TC.ROBOT_SCENARIOS.find((s) => s.key === key) || TC.ROBOT_SCENARIOS[0];
    const changed = !ui.sc || ui.sc.key !== sc.key;
    ui.sc = sc;
    if (!keep) {
      const n = ui.counts[sc.key] != null ? ui.counts[sc.key] : sc.n;
      ui.defs = sc.build(n, ui.seed).map((d, i) => ({ ...d, uid: i + 1, color: TC.robotColor(i) }));
    }
    const nIn = $('#p-n'), nBox = $('#sl-scen');
    nBox.hidden = !sc.nMax;
    if (sc.nMax) {
      nIn.min = sc.nMin; nIn.max = sc.nMax; nIn.step = sc.nStep;
      const n = ui.counts[sc.key] != null ? ui.counts[sc.key] : sc.n;
      ui.n = n; setSlider('n', n);
    }
    world.clearRobots();
    sim.load(ui.defs.map((d) => ({ ...d, start: d.start.slice(), goal: d.goal.slice() })), { tf: sc.tf });
    world.syncRobots(sim);
    world.setArena(TC.arenaHalf(ui.defs.length ? ui.defs : [{ start: [0, 0], goal: [0, 0] }]));
    if (changed) world.setView(ui.cam, !ui.booted);
    if (!sim.robots.some((r) => r.id === ui.selected)) ui.selected = sim.robots.length ? sim.robots[0].id : null;
    ui.acc = 0; ui.finished = false; ui.doneHold = 0; ui.pred = null; ui.predDirty = true; ui.lastPred = 0;
    $$('[data-sc]').forEach((b) => b.setAttribute('aria-pressed', b.dataset.sc === sc.key));
    $('#scNote').textContent = sc.note;
    $('#randomBox').hidden = !sc.random;
    $('#toast').hidden = true;
    world.updateTrails(sim);
    try { if (ACTIVE) history.replaceState(null, '', '#robots/' + sc.key); } catch (e) { /* sandboxed */ }
    paramsChanged();
    refreshPanels();
  }
  function addRobot(p0, p1) {
    const uid = Math.max(0, ...ui.defs.map((d) => d.uid)) + 1;
    const goal = Math.hypot(p1.x - p0.x, p1.y - p0.y) < 0.3 ? [-p0.x, -p0.y] : [p1.x, p1.y];
    const def = { name: `Robot ${uid}`, short: `R${uid}`, uid, color: TC.robotColor(uid - 1), start: [p0.x, p0.y], goal, spawnT: sim.t };
    ui.defs.push(def);
    sim.spawn({ ...def, start: def.start.slice(), goal: def.goal.slice() });
    sim.updateControls(); world.syncRobots(sim); world.updateTrails(sim);
    const half = TC.arenaHalf(ui.defs);
    if (half > world.home.half) world.setArena(half);
    ui.finished = false; ui.predDirty = true; ui.lastPred = 0;
    select(uid);
  }
  function removeRobot(id) {
    sim.remove(id);
    ui.defs = ui.defs.filter((d) => d.uid !== id);
    if (ui.selected === id) ui.selected = sim.robots.length ? sim.robots[0].id : null;
    sim.updateControls(); world.syncRobots(sim);
    ui.predDirty = true; ui.lastPred = 0;
    refreshPanels();
  }
  function select(id) { ui.selected = id; ui.predDirty = true; refreshPanels(); }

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
    world.syncRobots(sim); ui.acc = 0; ui.predDirty = true; ui.lastPred = 0;
    refreshPanels();
  }
  function summary() {
    const st = sim.stats, R = sim.robots, n = R.length;
    const arrived = R.filter((r) => r.arrived).length;
    const ratio = R.reduce((a, r) => a + r.pathLen, 0) / Math.max(1e-9, R.reduce((a, r) => a + r.straight, 0));
    return { st, n, arrived, ratio };
  }
  function finish() {
    ui.finished = true; setPlaying(false);
    const { st, n, arrived, ratio } = summary();
    const head = st.doneT != null ? `All ${n} robots arrived in ${st.doneT.toFixed(1)} s` : `Stopped at ${sim.t.toFixed(0)} s: ${arrived} of ${n} arrived${st.deadlock ? ', deadlock' : ''}`;
    const t = $('#toast');
    t.innerHTML = `<b>${esc(head)}</b><span>closest pair ${f2(st.minSep)} m (2r<sub>s</sub> = ${(2 * P.rSafe).toFixed(2)} m) · disc overlaps ${st.overlaps} · contacts ${st.contacts} · paths ×${ratio.toFixed(2)} the straight lines</span><button type="button" class="btn small" id="btnReplay">Replay</button>`;
    t.hidden = false;
    $('#btnReplay').addEventListener('click', () => { loadScenario(ui.sc.key, true); setPlaying(true); });
  }
  function setCam(mode) {
    ui.cam = mode;
    $$('[data-cam]').forEach((b) => b.setAttribute('aria-pressed', b.dataset.cam === mode));
    world.setView(mode, false);
  }
  function setTool(tool) {
    ui.tool = tool;
    $$('[data-tool]').forEach((b) => b.setAttribute('aria-pressed', b.dataset.tool === tool));
    const hint = $('#toolHint');
    hint.hidden = tool === 'inspect';
    hint.textContent = tool === 'add' ? 'Add robot: press on the floor for its start and drag to its goal. A plain click sends it through the centre.' : tool === 'remove' ? 'Remove: click a robot.' : '';
    world.renderer.domElement.style.cursor = tool === 'add' ? 'crosshair' : '';
  }

  /* ---------- panels ---------- */
  const selRobot = () => sim.robots.find((r) => r.id === ui.selected) || null;
  function refreshPanels() { drawPlots(); drawTable(); drawStatus(); }
  function drawPlots() {
    if (!ui.pal) ui.pal = TC.readPalette();
    const r = selRobot();
    TC.drawInputPlane($('#cvInput'), { own: r, ships: sim.robots, P }, ui.pal);
    if (r) {
      TC.drawSignals($('#cvSig'), { log: r.log, P, tf: sim.tf, t: sim.t, own: r, ships: sim.robots }, ui.pal, {
        u: 'v', r: 'ω', drop: ['a'],
        extra: { title: 'd_min', unit: 'm, team closest pair', series: [{ a: sim.team.minSep, c: ui.pal.ink }], refs: [{ v: 2 * P.rSafe, c: ui.pal.port, dash: [5, 4] }], auto: true, minSpan: 0.2 },
      });
    } else { const c = $('#cvSig'); c.getContext('2d').clearRect(0, 0, c.width, c.height); }
    $('#sigTitle').textContent = r ? `${r.short} signals` : 'Signals';
    const c = r && r.ctl;
    const nAct = c ? c.enc.filter((e) => e.active).length : 0;
    $('#qpInfo').textContent = c ? `${r.short} · ${nAct} row${nAct === 1 ? '' : 's'} · slack ${c.slack < 1e-6 ? '0' : c.slack.toExponential(1)}` : '';
  }
  function statusOf(r) {
    if (r.arrived) return ['Arrived', 'b-so'];
    if (r.ctl && r.ctl.actCbf > 0) return ['Avoiding', 'b-ho'];
    if (r.ctl && r.ctl.enc.some((e) => e.active)) return ['Watching', 'b-gw'];
    if (r.state[3] < 0.02 && sim.t > 1) return ['Stopped', 'b-none'];
    return ['Tracking', 'b-none'];
  }
  function drawTable() {
    const body = $('#robBody');
    if (!sim.robots.length) { body.innerHTML = '<tr><td colspan="6" class="empty">No robots. Pick Add robot in the Team tab, then press and drag on the floor.</td></tr>'; return; }
    body.innerHTML = sim.robots.map((r) => {
      const [st, cls] = statusOf(r);
      let near = Infinity;
      for (const o of sim.robots) if (o !== r) near = Math.min(near, Math.hypot(o.state[0] - r.state[0], o.state[1] - r.state[1]));
      const dg = Math.hypot(r.goal[0] - r.state[0], r.goal[1] - r.state[1]);
      const rows = r.ctl ? r.ctl.enc.filter((e) => e.active).length : 0;
      return `<tr data-id="${r.id}" class="${ui.selected === r.id ? 'sel' : ''}"><td><span class="dot" style="background:${esc(r.color)}"></span>${esc(r.short)}</td>` +
        `<td><span class="badge ${cls}">${st}</span></td><td class="n">${r.state[3].toFixed(2)}</td><td class="n">${dg.toFixed(2)}</td>` +
        `<td class="n${near < 2 * P.rSafe ? ' neg' : ''}">${f2(near)}</td><td class="n">${rows}</td></tr>`;
    }).join('');
  }
  function drawStatus() {
    const st = sim.stats, n = sim.robots.length;
    const arrived = sim.robots.filter((r) => r.arrived).length;
    $('#sTime').textContent = `t ${sim.t.toFixed(1)} s`;
    $('#prog').style.width = `${Math.min(100, (100 * sim.t) / sim.tf)}%`;
    $('#sArr').textContent = `${arrived} / ${n}`;
    const sep = sim.team.minSep[sim.team.minSep.length - 1];
    $('#sSep').textContent = `${f2(sep)} m`;
    $('#sMin').textContent = `${f2(st.minSep)} m`;
    const avoiding = sim.robots.filter((r) => r.ctl && r.ctl.actCbf > 0).length;
    $('#sAvoid').textContent = `${avoiding} robot${avoiding === 1 ? '' : 's'}`;
    $('#sOv').textContent = String(st.overlaps);
    $('#sCt').textContent = String(st.contacts);
    let state, cls;
    if (!n) { state = 'No robots'; cls = 'off'; }
    else if (st.inC.size) { state = 'Robots in contact'; cls = 'bad'; }
    else if (st.deadlock) { state = 'Deadlock · no progress'; cls = 'bad'; }
    else if (st.inO.size) { state = 'Safety discs overlap'; cls = 'warn'; }
    else if (st.doneT != null) { state = 'All robots arrived'; cls = 'watch'; }
    else if (!P.filter) { state = 'Filter off · nominal only'; cls = 'off'; }
    else if (avoiding) { state = `${avoiding} avoiding`; cls = 'on'; }
    else { state = 'Tracking goals'; cls = 'clear'; }
    const pill = $('#sPill'); pill.textContent = state; pill.className = 'pill ' + cls;
  }

  /* ---------- benchmark ---------- */
  function runBenchmark() {
    const btn = $('#btnBench'), table = $('#bench'), body = table.querySelector('tbody');
    btn.disabled = true; btn.textContent = 'Running…'; body.innerHTML = ''; table.hidden = false;
    const jobs = [];
    for (const sc of TC.ROBOT_SCENARIOS) if (sc.n) for (const rule of ['all', 'colregs']) jobs.push([sc, rule]);
    const step = () => {
      const job = jobs.shift();
      if (!job) { btn.disabled = false; btn.textContent = 'Run all scenarios'; return; }
      const [sc, rule] = job;
      const Q = Object.assign({}, P, { sideRule: rule });
      const n = ui.counts[sc.key] != null ? ui.counts[sc.key] : sc.n;
      const s = new TC.RobotSim(Q);
      s.load(sc.build(n, ui.seed).map((d, i) => ({ ...d, uid: i + 1 })), { tf: sc.tf });
      while (s.t < s.tf && s.stats.doneT == null && !(s.stats.deadlock && s.stats.still > 6)) s.step();
      const a = s.robots.filter((r) => r.arrived).length;
      const tr = document.createElement('tr');
      tr.innerHTML = `<td>${esc(sc.label)} · ${n}</td><td>${rule === 'all' ? 'every risky' : 'COLREGs'}</td><td>${a}/${n}${s.stats.deadlock ? ' · deadlock' : ''}</td><td class="n">${s.stats.doneT != null ? s.stats.doneT.toFixed(1) : '—'}</td><td class="n">${f2(s.stats.minSep)}</td><td class="n${s.stats.contacts ? ' neg' : ''}">${s.stats.contacts}</td>`;
      body.appendChild(tr);
      setTimeout(step, 0);
    };
    setTimeout(step, 30);
  }

  /* ---------- picking ---------- */
  function pickRobot(p) {
    let best = null, bd = 0.35;
    for (const r of sim.robots) { const d = Math.hypot(r.state[0] - p.x, r.state[1] - p.y); if (d < bd) { bd = d; best = r; } }
    return best;
  }
  function bindPointer() {
    const cv = world.renderer.domElement, view = $('#view');
    let down = null, drag = null;
    view.addEventListener('pointerdown', (e) => {
      if (e.target !== cv) return;
      down = { x: e.clientX, y: e.clientY };
      if (ui.tool === 'add' && e.button === 0) {
        const p = world.pickFloor(e.clientX, e.clientY);
        if (p) { drag = { p0: p, p1: p }; world.controls.enabled = false; world.setGhost(p, p, P.rSafe); }
      }
    }, true);
    window.addEventListener('pointermove', (e) => {
      if (!ACTIVE) return;
      if (drag) { const p = world.pickFloor(e.clientX, e.clientY); if (p) { drag.p1 = p; world.setGhost(drag.p0, p, P.rSafe); } return; }
      if (e.target === cv && ui.tool !== 'add' && !e.buttons) { const p = world.pickFloor(e.clientX, e.clientY); cv.style.cursor = p && pickRobot(p) ? 'pointer' : ''; }
    });
    window.addEventListener('pointerup', (e) => {
      if (!ACTIVE) return;
      if (drag) {
        const { p0, p1 } = drag; drag = null; down = null;
        world.setGhost(null); world.controls.enabled = ui.cam !== 'eye';
        addRobot(p0, p1);
        return;
      }
      if (!down || e.target !== cv) { down = null; return; }
      const moved = Math.hypot(e.clientX - down.x, e.clientY - down.y); down = null;
      if (moved > 6) return;
      const p = world.pickFloor(e.clientX, e.clientY), r = p && pickRobot(p);
      if (ui.tool === 'remove') { if (r) removeRobot(r.id); }
      else if (r) select(r.id);
    });
  }

  /* ---------- loop ---------- */
  function computePred() {
    const t0 = performance.now();
    ui.pred = ui.show.plan && sim.robots.length ? TC.rollout(proxy(), ui.horizon, 0.1, P.filter) : null;
    world.setPrediction(ui.pred, sim, ui.selected);
    ui.predCost = performance.now() - t0;
  }
  let world, last = performance.now();
  function frame(now) {
    const dt = Math.min(0.1, (now - last) / 1000);
    last = now;
    let stepped = 0;
    if (ui.playing && !ui.finished) {
      ui.acc += dt * ui.speed;
      while (ui.acc >= P.dt && stepped < 400) {
        sim.step(); ui.acc -= P.dt; stepped++;
        if (sim.t >= sim.tf) { finish(); break; }
      }
      if (stepped >= 400) ui.acc = 0;
      if (stepped) { world.syncRobots(sim); ui.predDirty = true; }
      if (sim.stats.doneT != null && !ui.finished) { ui.doneHold += dt * ui.speed; if (ui.doneHold > 1.5) finish(); }
      if (sim.stats.deadlock && sim.stats.still > 8 && !ui.finished) finish();
    }
    const interval = ui.playing ? Math.min(250, Math.max(30, ui.predCost * 6)) : 0;
    if (ui.predDirty && now - ui.lastPred >= interval) { computePred(); ui.lastPred = now; ui.predDirty = false; }
    const sel = selRobot();
    world.setFan(ui.show.fan && sel ? TC.fan(sel, P, 31, 3, 0.1, 0.08) : null);
    if (now - ui.tTrail > 120) { world.updateTrails(sim); ui.tTrail = now; }
    world.show = ui.show;
    world.update(sim, ui.playing ? Math.min(1, ui.acc / P.dt) : 1, dt, ui);
    if (stepped || now - ui.tPlot > 400) {
      if (now - ui.tPlot > 90) { drawPlots(); ui.tPlot = now; }
      if (now - ui.tTable > 180) { drawTable(); ui.tTable = now; }
      if (now - ui.tStatus > 90) { drawStatus(); ui.tStatus = now; }
    }
    raf = ACTIVE ? requestAnimationFrame(frame) : 0;
  }
  function applyTheme() {
    ui.pal = TC.readPalette();
    world.setDark(ui.pal.dark);
    refreshPanels();
  }
  function boot(key) {
    try { world = new TC.RobotWorld($('#view'), $('#labels')); }
    catch (err) { $('#glError').hidden = false; console.error(err); return; }
    world.show = ui.show;
    buildControls(); bindPointer(); syncLegend();
    loadScenario(TC.ROBOT_SCENARIOS.some((s) => s.key === key) ? key : 'circle');
    ui.booted = true;
    applyTheme();
    const themeIfActive = () => { if (ACTIVE) applyTheme(); };
    if (window.matchMedia) matchMedia('(prefers-color-scheme: dark)').addEventListener('change', themeIfActive);
    new MutationObserver(themeIfActive).observe(document.documentElement, { attributes: true, attributeFilter: ['data-theme', 'class'] });
    const ro = new ResizeObserver(() => ACTIVE && refreshPanels());
    ro.observe($('#cvInput')); ro.observe($('#cvSig'));
    window.addEventListener('keydown', (e) => {
      if (!ACTIVE) return;
      if (e.target.closest('input, textarea, select')) return;
      if (e.code === 'Space') { e.preventDefault(); togglePlay(); }
      else if (e.key === 'r' || e.key === 'R') loadScenario(ui.sc.key, true);
      else if (e.key === '.') stepBy(10);
      else if (['1', '2', '3', '4'].includes(e.key)) setCam(['orbit', 'top', 'follow', 'eye'][+e.key - 1]);
    });
    setPlaying(!reduceMotion);
    mode.app = TC.app = { sim, ui, world, loadScenario, setCam, setTool, addRobot, stepBy, setPlaying, select, runBenchmark };
  }

  /* Mode API used by main.js: both playgrounds share one page, only the visible one runs. */
  const mode = {
    app: null,
    has: (key) => TC.ROBOT_SCENARIOS.some((s) => s.key === key),
    activate(root, key) {
      ACTIVE = true;
      if (ROOT === document) { ROOT = root; boot(key); }
      else {
        if (world) world.resize();
        if (key && mode.has(key) && key !== ui.sc.key) loadScenario(key);
        else if (ui.sc) { try { history.replaceState(null, '', '#robots/' + ui.sc.key); } catch (e) { /* sandboxed */ } }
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
  (TC.modes = TC.modes || {}).robots = mode;
})();
