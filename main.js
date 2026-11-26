/**
 * main.js: wires the page together.
 *
 *   GraphEditor   (graph-editor.js, global)  morphology graph -> config JSON
 *   generateMJCF  (mjcf-generator.js)        config JSON -> MJCF XML
 *   MuJoCoViewer  (viewer.js, global)        MJCF -> 3D scene + PD simulation
 *   ControlPanel  (control-panel.js)         joint sliders / PD settings
 *
 * Flow: edit graph -> (live, or Generate) -> buildModel() -> viewer + sliders.
 */

import { ControlPanel } from './control-panel.js';
import { generateMJCF, getDefaultPDParams, parseMJCFLite, poseViolations } from './mjcf-generator.js';

const RANDOM_MODEL_TRIES = 40;   // resample until collision-free, keep the best of these
const LOG_MAX_LINES = 300;

const $ = (id) => document.getElementById(id);

// ---------------------------------------------------------------------------
// Debug log (status bar "Log" button)
// ---------------------------------------------------------------------------
const logContent = $('log-content');

function log(msg, level = 'info') {
  const line = document.createElement('div');
  line.className = `log-line log-${level}`;
  line.textContent = `[${new Date().toLocaleTimeString()}] ${msg}`;
  logContent.appendChild(line);
  while (logContent.childElementCount > LOG_MAX_LINES) logContent.firstElementChild.remove();
  logContent.scrollTop = logContent.scrollHeight;
  (level === 'error' ? console.error : level === 'warn' ? console.warn : console.log)(msg);
}

/** Small inline check mark (a glyph like ✔ can render as a colour emoji). */
function checkIcon() {
  const svg = document.createElementNS('http://www.w3.org/2000/svg', 'svg');
  svg.setAttribute('viewBox', '0 0 16 16');
  svg.setAttribute('fill', 'none');
  svg.setAttribute('stroke', 'currentColor');
  svg.setAttribute('stroke-width', '2');
  svg.setAttribute('stroke-linecap', 'round');
  svg.setAttribute('stroke-linejoin', 'round');
  const path = document.createElementNS('http://www.w3.org/2000/svg', 'path');
  path.setAttribute('d', 'M3.5 8.5l3 3 6-7');
  svg.appendChild(path);
  return svg;
}

/** Model state for the viewer HUD dot: none | loaded | error. */
function setModelState(state) {
  $('status-model').textContent = `Model: ${state === 'none' ? 'not loaded' : state}`;
  const hud = $('viewer-hud');
  if (hud) hud.dataset.model = state;
}

$('log-toggle').addEventListener('click', (e) => {
  const open = $('log-panel').classList.toggle('hidden') === false;
  e.currentTarget.setAttribute('aria-expanded', String(open));
});

// ---------------------------------------------------------------------------
// Loading overlay (covers the demo card only)
// ---------------------------------------------------------------------------
function hideLoading() {
  const overlay = $('loading-overlay');
  overlay.classList.add('fade-out');
  setTimeout(() => overlay.remove(), 400);
}

function showLoadError(title, detail) {
  const overlay = $('loading-overlay');
  if (!overlay) return;
  const box = document.createElement('div');
  box.className = 'load-error';
  const t = document.createElement('div');
  t.className = 'load-error-title';
  t.textContent = title;
  const d = document.createElement('div');
  d.className = 'load-error-detail';
  d.textContent = detail;
  const retry = document.createElement('button');
  retry.type = 'button';
  retry.textContent = 'Retry';
  retry.addEventListener('click', () => location.reload());
  box.append(t, d, retry);
  overlay.replaceChildren(box);
}

// ---------------------------------------------------------------------------
// Generate button: idle / loading / success / error / stale
// ---------------------------------------------------------------------------
class GenerateButton {
  constructor() {
    this.btn = $('generate-btn');
    this.label = this.btn.querySelector('.generate-label');
    this.icon = this.btn.querySelector('.generate-icon');
    this.status = $('generate-status');
    this._timer = null;
  }

  _set(cls, label, icon, statusText, statusCls) {
    clearTimeout(this._timer);
    this.btn.classList.remove('state-loading', 'state-success', 'is-stale');
    if (cls) this.btn.classList.add(cls);
    this.btn.disabled = cls === 'state-loading';
    this.label.textContent = label;
    this.icon.replaceChildren();
    if (icon) this.icon.append(icon);
    if (statusText !== undefined) {
      this.status.textContent = statusText;
      this.status.className = 'generate-status' + (statusCls ? ` ${statusCls}` : '');
    }
  }

  loading() {
    const spinner = document.createElement('span');
    spinner.className = 'btn-spinner';
    this._set('state-loading', 'Generating…', spinner, '');
  }

  /** `flash`: briefly show "Model Loaded!" (explicit clicks, not live edits). */
  success(message, statusCls = 'status-success', flash = true) {
    if (!flash) return this._set(null, 'Generate Model', null, message, statusCls);
    this._set('state-success', 'Model Loaded!', checkIcon(), message, statusCls);
    this._timer = setTimeout(() => this._set(null, 'Generate Model', null), 1500);
  }

  error(message) { this._set(null, 'Generate Model', null, message || 'Error', 'status-error'); }

  stale() {
    this._set('is-stale', 'Generate Model', null, 'Graph changed — press Generate', 'status-warn');
  }
}

// ---------------------------------------------------------------------------
// Main
// ---------------------------------------------------------------------------
async function main() {
  const viewer = new MuJoCoViewer($('viewer-container'));
  await viewer.init();
  const editor = new GraphEditor($('graph-container'));   // also creates the model buttons
  const panel = new ControlPanel($('panel-container'), viewer);
  panel.startMonitoring();
  const genBtn = new GenerateButton();
  const liveToggle = $('live-update-toggle');
  log('Viewer, graph editor and control panel ready');

  /** Graph config -> MJCF -> viewer + sliders. Throws on failure. */
  async function buildModel(cfg) {
    const t0 = performance.now();
    await viewer.loadModel(generateMJCF(cfg), getDefaultPDParams(cfg));
    panel.updateForModel();
    const n = viewer.getJointCount();
    const ms = performance.now() - t0;
    $('status-joints').textContent = `Joints: ${n}`;
    setModelState('loaded');
    return { n, ms };
  }

  let pendingBuild = 0;   // rAF id of a scheduled live rebuild

  async function generateModel({ flash = true, note = '', noteCls } = {}) {
    cancelAnimationFrame(pendingBuild);
    pendingBuild = 0;
    if (flash) genBtn.loading();
    try {
      const { n, ms } = await buildModel(editor.getMorphology());
      genBtn.success(`${n} joints${note}`, noteCls, flash);
      log(`Model built: ${n} joints in ${ms.toFixed(1)} ms${note}`);
    } catch (err) {
      genBtn.error(err.message);
      setModelState('error');
      log(`Model generation failed: ${err.message}`, 'error');
    }
  }

  // Live update: rebuild at most once per frame while the graph is being edited.
  editor.onMorphologyChange(() => {
    if (!liveToggle.checked) { genBtn.stale(); return; }
    if (!pendingBuild) pendingBuild = requestAnimationFrame(() => generateModel({ flash: false }));
  });
  liveToggle.addEventListener('change', () => {
    if (liveToggle.checked && genBtn.btn.classList.contains('is-stale')) generateModel({ flash: false });
  });

  function resetModel() {
    log('Resetting to the default morphology');
    editor.resetMorphology();
    generateModel();
  }

  /** Sample morphologies until one is collision-free at rest (keep the best). */
  function randomModel() {
    const t0 = performance.now();
    let best = null, bestScore = Infinity, tries = 0;
    while (tries < RANDOM_MODEL_TRIES && bestScore > 0) {
      tries++;
      const cfg = editor.sampleRandomMorphology();
      let score;
      try {
        score = poseViolations(parseMJCFLite(generateMJCF(cfg)));   // no DOM: ~2x faster than MJCFParser
      } catch (err) {
        score = Infinity;
      }
      if (score < bestScore) { bestScore = score; best = cfg; }
    }
    if (!best) best = editor.sampleRandomMorphology();
    const ms = (performance.now() - t0).toFixed(0);
    if (bestScore === 0) {
      log(`Random morphology: collision-free and above the table (sample ${tries}, ${ms} ms)`);
    } else {
      log(`Random morphology: no clean sample in ${tries} tries; using the best (${bestScore} violation${bestScore === 1 ? '' : 's'})`, 'warn');
    }
    editor.setMorphology(best);
    generateModel(bestScore === 0 ? {} : { note: ` · ${bestScore} collision${bestScore === 1 ? '' : 's'}`, noteCls: 'status-warn' });
  }

  genBtn.btn.addEventListener('click', () => generateModel());
  $('reset-view-btn').addEventListener('click', () => viewer.resetView());

  // Canvas-drawn parts follow the page theme (theme.js fires this on every change).
  const sceneBg = () => getComputedStyle($('viewer-container')).getPropertyValue('--scene-bg').trim();
  document.addEventListener('morphbench:theme', () => {
    viewer.setBackground(sceneBg());
    editor.applyTheme();
  });
  $('reset-model-btn').addEventListener('click', resetModel);
  $('random-model-btn').addEventListener('click', randomModel);

  // Keyboard shortcuts (ignored while typing in a field or with modifiers held).
  const shortcuts = {
    g: () => generateModel(),
    m: randomModel,
    p: () => panel.randomPose(),
    0: () => panel.resetPose(),
    v: () => viewer.resetView(),
  };
  document.addEventListener('keydown', (e) => {
    if (e.ctrlKey || e.metaKey || e.altKey || e.repeat || window.isTypingTarget(e.target)) return; // helper from graph-editor.js
    const action = shortcuts[e.key.toLowerCase()];
    if (action) { e.preventDefault(); action(); }
  });

  // Status bar FPS = frames actually drawn per second ("idle" when nothing moves).
  let lastRenders = 0;
  setInterval(() => {
    const drawn = viewer.stats.renders - lastRenders;
    lastRenders = viewer.stats.renders;
    $('status-fps').textContent = drawn > 0 ? `FPS: ${drawn}` : 'FPS: idle';
  }, 1000);

  // Handles for quick experiments from the browser console, e.g.
  //   morphbench.editor.setMorphology({...}); morphbench.viewer.setAllTargetPositions([...])
  window.morphbench = { viewer, editor, panel, generateModel, generateMJCF, poseViolations };

  window.__morphbenchReady = true;
  await generateModel({ flash: false });
  hideLoading();
}

// Respect "reduce motion": no autoplaying hero video.
if (window.matchMedia('(prefers-reduced-motion: reduce)').matches) {
  const video = $('hero-video');
  if (video) { video.removeAttribute('autoplay'); video.pause(); }
}

main().catch((err) => {
  window.__morphbenchReady = true;   // we are reporting it; stop the HTML failsafe
  console.error('Fatal init error:', err);
  showLoadError('The interactive demo could not start', err.message || String(err));
});
