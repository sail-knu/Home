/* TCCBF Playground — one page, two playgrounds (ships, mobile robots).
   Only the visible playground's subtree is in the document and only its loop runs;
   the other keeps its state in memory and resumes where it stopped. */
(function () {
  'use strict';
  const TC = window.TC;
  const shell = document.querySelector('.shell');
  const roots = { ships: shell.querySelector('[data-mode-root="ships"]') };
  const TITLES = { ships: 'TCCBF Playground', robots: 'TCCBF Playground · Robots' };
  let current = null;

  function rootFor(m) {
    if (!roots[m]) roots[m] = document.importNode(document.getElementById('tpl-' + m).content, true).firstElementChild;
    return roots[m];
  }

  // #ships/paper, #robots/swap, #robots; a bare scenario key picks the playground that has it
  function parse() {
    let h = (location.hash || '').replace(/^#/, '');
    try { h = decodeURIComponent(h); } catch (e) { /* keep raw */ }
    const [a, b] = h.split('/');
    if (a === 'ships' || a === 'robots') return { mode: a, key: b };
    if (TC.modes.ships.has(a)) return { mode: 'ships', key: a };
    if (TC.modes.robots.has(a)) return { mode: 'robots', key: a };
    return { mode: 'ships' };
  }

  function show(m, key) {
    if (m === current) { if (key) TC.modes[m].load(key); return; }
    const hadFocus = document.activeElement && document.activeElement.closest && document.activeElement.closest('.pages [data-mode]');
    if (current) { TC.modes[current].deactivate(); roots[current].remove(); }
    const root = rootFor(m);
    shell.appendChild(root);
    current = m;
    document.documentElement.dataset.playground = m;
    document.title = TITLES[m];
    TC.modes[m].activate(root, key);
    if (hadFocus) { const b = root.querySelector('.pages [data-mode="' + m + '"]'); if (b) b.focus(); }
  }

  shell.addEventListener('click', (e) => {
    const b = e.target.closest('.pages [data-mode]');
    if (b) show(b.dataset.mode);
  });
  window.addEventListener('hashchange', () => { const r = parse(); show(r.mode, r.key); });

  function start() {
    const r = parse();
    roots.ships.remove();
    show(r.mode, r.key);
  }
  if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', start); else start();
})();
