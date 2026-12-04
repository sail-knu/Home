/* Shared lab-day controls: paint the filled part of every .ui-range slider (WebKit has no
   ::-webkit-slider progress pseudo-element, so the track gradient reads --fill). Pages that set a
   slider's value from script can call window.LabdayUI.paint(input) afterwards. */
(function () {
  'use strict';
  // framed in the lab slide deck (src "...?slide"): html.in-slide lets labday.css show the paper chip
  // inside the scene, which the demo pages and the two-up page leave out
  if (/[?&]slide(?:[=&]|$)/.test(location.search)) document.documentElement.classList.add('in-slide');
  function paint(r) { r.style.setProperty('--fill', ((r.value - r.min) / ((r.max - r.min) || 1)) * 100 + '%'); }
  function paintAll() { document.querySelectorAll('input.ui-range').forEach(paint); }
  document.addEventListener('input', e => { if (e.target.matches && e.target.matches('input.ui-range')) paint(e.target); });
  if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', paintAll); else paintAll();
  window.LabdayUI = { paint, paintAll };
})();
