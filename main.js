/**
 * main.js: wires the page together.
 *
 *   LynxCanvas    (lynx-canvas.js)     modules, chain, inspector -> builder config
 *   generateMJCF  (mjcf-generator.js)  config -> MJCF through the real Lynx builder
 *   MuJoCoViewer  (viewer.js, global)  MJCF -> 3D scene + joint motion
 *   ServoController (lynx-servo.js)    the measured servo response that moves the joints
 *   ControlPanel  (control-panel.js)   joint sliders, speed limit
 *
 * Flow: every edit -> (debounced) build -> viewer + sliders, and the result
 * (builder error located on a module, contacts at rest) back onto the canvas.
 */

import { ControlPanel } from './control-panel.js';
import {
  generateMJCF, describeMorphology, locateBuildError, collisionReport, poseViolations,
  parseMJCFLite, LAB_DESCRIPTION,
} from './mjcf-generator.js';
import { LynxCanvas } from './lynx-canvas.js';
import { ServoController } from './lynx-servo.js';

const BUILD_DEBOUNCE_MS = 120;
const RANDOM_BUDGET_MS = 600;     // sampling time for a clean random arm
const LOG_MAX_LINES = 300;

const $ = (id) => document.getElementById(id);

// ---------------------------------------------------------------------------
// Debug log (HUD "Log" button)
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

/** Model state for the viewer HUD dot: none | loaded | error. */
function setModelState(state, text) {
  $('status-model').textContent = text || `Model: ${state === 'none' ? 'not loaded' : state}`;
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
// Random arm: MorphBench's design space (lynx2/morph/sampler.py): 4-6 joints,
// random joint / tube bits, catalogue rotations, straight or 45° bent tubes;
// kept only if it builds and is clean at rest (as the sampler's is_valid).
// ---------------------------------------------------------------------------
const ROTATIONS = [-180, -120, -90, -60, 0, 60, 90, 120, 180];
function sampleGenome() {
  const ri = (k) => Math.floor(Math.random() * k);
  const n = 4 + ri(3);
  const cfg = {
    num_joints: n,
    genotype_joints: Array.from({ length: 5 }, (_, i) => (i < n - 1 ? ri(2) : 0)),
    genotype_tube: Array.from({ length: 5 }, (_, i) => (i < n - 1 ? ri(2) : 0)),
    rotation_angles: Array.from({ length: 6 }, (_, i) => (i < n ? ROTATIONS[ri(ROTATIONS.length)] : 0)),
    dual_point_distance: LAB_DESCRIPTION.dual_point_distance,
  };
  for (let k = 1; k < n; k++) {
    if (!cfg.genotype_tube[k - 1]) continue;
    const bent = ri(2);
    cfg[`l${k}_end_point_pos`] = bent ? [0, 0.1, 0.2] : [0, 0, 0.2805];
    cfg[`l${k}_end_point_theta`] = bent ? 45 : 0;
  }
  return cfg;
}

// ---------------------------------------------------------------------------
// Main
// ---------------------------------------------------------------------------
async function main() {
  const viewer = new MuJoCoViewer($('viewer-container'));
  await viewer.init();
  const panel = new ControlPanel($('panel-container'), viewer);
  panel.startMonitoring();

  let timer = 0, building = false, queued = null, lastMs = 0;

  const canvas = new LynxCanvas({ bar: $('studio-bar'), pane: $('canvas-pane') }, {
    onChange: (cfg) => schedule(cfg),
    onRandom: () => randomArm(),
    mjcf: (cfg) => { try { return generateMJCF(cfg); } catch (err) { log(`Export failed: ${err.message}`, 'error'); return null; } },
    onJointHover: (j) => viewer.highlightJoint(j ? j - 1 : null),   // its axis and turning direction in 3D
  });

  function schedule(cfg) {
    clearTimeout(timer);
    timer = setTimeout(() => build(cfg), BUILD_DEBOUNCE_MS);
  }

  /** Config -> MJCF -> viewer; the result goes back to the canvas. Newest config wins. */
  async function build(cfg) {
    if (building) { queued = cfg; return; }
    building = true;
    const t0 = performance.now();
    try {
      let xml;
      try {
        xml = generateMJCF(cfg);
      } catch (err) {
        const where = locateBuildError(describeMorphology(cfg)) || { kind: 'arm', index: 0, message: err.message };
        canvas.setBuildState({ status: 'error', error: where });
        setModelState('error', 'Model: build error');
        log(`Builder: ${where.message} (${where.kind}${where.index ? ' ' + where.index : ''}); the 3D view keeps the last good arm`, 'error');
        return;
      }
      const loaded = await viewer.loadModel(xml, (n) => new ServoController(n));
      if (loaded === false) return;
      viewer.highlightJoint(canvas._hlJ ? canvas._hlJ - 1 : null);   // keep the highlight across rebuilds
      panel.updateForModel();
      const collisions = collisionReport(viewer.model);
      lastMs = performance.now() - t0;
      canvas.setBuildState({ status: 'ok', ms: lastMs, collisions });
      const n = viewer.getJointCount();
      $('status-joints').textContent = `Joints: ${n}`;
      setModelState('loaded');
      const c = collisions.pairs.length + (collisions.below.length ? 1 : 0);
      log(`Built ${n} joints in ${lastMs.toFixed(0)} ms${c ? `, ${c} contact${c === 1 ? '' : 's'} at rest` : ', clean at rest'}`, c ? 'warn' : 'info');
    } catch (err) {
      canvas.setBuildState({ status: 'error', error: { kind: 'arm', index: 0, message: err.message } });
      setModelState('error', 'Model: load error');
      log(`Model load failed: ${err.message}`, 'error');
    } finally {
      building = false;
      if (queued) { const next = queued; queued = null; build(next); }
    }
  }

  /** A random catalogue-style arm that builds and is clean at rest. */
  function randomArm() {
    const t0 = performance.now();
    let tries = 0, pick = null;
    while (performance.now() - t0 < RANDOM_BUDGET_MS) {
      tries++;
      const cfg = sampleGenome();
      try {
        if (poseViolations(parseMJCFLite(generateMJCF(cfg))) === 0) { pick = cfg; break; }
      } catch (err) { /* does not build: resample */ }
    }
    const ms = (performance.now() - t0).toFixed(0);
    if (!pick) {
      log(`Random arm: no clean sample in ${tries} tries (${ms} ms); kept the current arm`, 'warn');
      return;
    }
    log(`Random arm: clean at rest after ${tries} sample${tries === 1 ? '' : 's'} (${ms} ms)`);
    canvas.loadConfig(pick, 'Random arm');
  }

  $('reset-view-btn').addEventListener('click', () => viewer.resetView());

  // Canvas-drawn parts follow the page theme (theme.js fires this on every change).
  const sceneBg = () => getComputedStyle($('viewer-container')).getPropertyValue('--scene-bg').trim();
  document.addEventListener('morphbench:theme', () => viewer.setBackground(sceneBg()));

  // Page-level shortcuts (the canvas handles A, T, I, arrows, Del, Esc, undo/redo).
  const shortcuts = {
    m: randomArm,
    p: () => panel.randomPose(),
    0: () => panel.resetPose(),
    v: () => viewer.resetView(),
  };
  document.addEventListener('keydown', (e) => {
    if (e.ctrlKey || e.metaKey || e.altKey || e.repeat || isTyping(e.target)) return;
    const action = shortcuts[e.key.toLowerCase()];
    if (action) { e.preventDefault(); action(); }
  });

  // HUD FPS = frames actually drawn per second ("idle" when nothing moves).
  let lastRenders = 0;
  setInterval(() => {
    const drawn = viewer.stats.renders - lastRenders;
    lastRenders = viewer.stats.renders;
    $('status-fps').textContent = drawn > 0 ? `FPS: ${drawn}` : 'FPS: idle';
  }, 1000);

  // Handles for experiments from the console, e.g. morphbench.canvas.loadConfig({...}, 'Mine')
  window.morphbench = { viewer, canvas, panel, generateMJCF, collisionReport, build };

  window.__morphbenchReady = true;
  await build(canvas.config());
  log('Viewer, canvas and joint panel ready');
  hideLoading();
}

function isTyping(el) {
  if (!el) return false;
  if (el.isContentEditable || el.tagName === 'TEXTAREA' || el.tagName === 'SELECT') return true;
  return el.tagName === 'INPUT' && !/^(checkbox|radio|range|button|submit)$/.test(el.type);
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
