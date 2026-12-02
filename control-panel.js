/* ============================================================
   Lynx Control Panel: per-joint target sliders + servo settings
   ============================================================ */

import { poseViolations } from './mjcf-generator.js';

const RANDOM_POSE_TRIES = 20;
const SPEED_MAX = 90;           // deg/s, the fastest servo's limit: the slider's end means "no extra limit"
const PATH_CHECK_STEP = 0.2;    // rad of joint travel between collision checks along a motion

export class ControlPanel {
  /**
   * @param {HTMLElement} containerElement
   * @param {MuJoCoViewer} viewer
   */
  constructor(containerElement, viewer) {
    this._container = containerElement;
    this._viewer = viewer;
    this._monitoring = false;
    this._rows = [];        // per joint: { slider, value, fill, min, max, shownTarget, shownActual, errClass }

    this._build();
    viewer.onFrame((moved) => this._onFrame(moved));
  }

  /* ---------------------------------------------------------- */
  /*  Public API                                                 */
  /* ---------------------------------------------------------- */

  /** Rebuild the slider rows for the viewer's current model (its controller is new: the speed limit carries over). */
  updateForModel() {
    this._rows = [];
    this._jointList.replaceChildren();
    const count = this._viewer.getJointCount();
    if (count === 0) {
      this._jointList.appendChild(this._emptyState());
      return;
    }
    const names = this._viewer.getJointNames();
    const ranges = this._viewer.getJointRanges();
    for (let i = 0; i < count; i++) {
      const [min, max] = ranges[i] || [-Math.PI, Math.PI];
      this._createJointRow(i, names[i] || `joint_${i}`, min, max);
    }
    this._viewer.controller.speedLimit = this._speedLimit;
  }

  /** Start/stop mirroring the simulation state into the rows. */
  startMonitoring() { this._monitoring = true; }
  stopMonitoring() { this._monitoring = false; }

  /** All targets and positions back to 0. */
  resetPose() {
    this._viewer.reset();
    this._rows.forEach((r) => this._showTarget(r, 0));
  }

  /**
   * Move to a random target pose whose whole motion stays free of tube
   * self-collisions and above the table (best of RANDOM_POSE_TRIES samples).
   */
  randomPose() {
    const count = this._viewer.getJointCount();
    if (count === 0) return;

    const ranges = this._viewer.getJointRanges();
    const model = this._viewer.model;

    const sample = () => ranges.map(([lo, hi]) => lo + Math.random() * (hi - lo));

    let best = null, bestScore = Infinity;
    for (let t = 0; t < RANDOM_POSE_TRIES && bestScore > 0; t++) {
      const cand = sample();
      const score = model ? motionViolations(model, this._viewer.controller.predict(cand, PATH_CHECK_STEP), bestScore) : 0;
      if (score < bestScore) { bestScore = score; best = cand; }
    }

    best.forEach((v, i) => this._rows[i] && this._showTarget(this._rows[i], v));
    this._viewer.setAllTargetPositions(best);
  }

  /* ---------------------------------------------------------- */
  /*  DOM                                                        */
  /* ---------------------------------------------------------- */

  _build() {
    this._container.replaceChildren();
    this._container.classList.add('lynx-control-panel');

    const toolbar = el('div', 'cp-toolbar');
    toolbar.appendChild(el('span', 'cp-toolbar-title', 'Joint Control'));
    toolbar.appendChild(this._button('Reset', 'cp-btn cp-btn-reset', 'All joints back to 0 (0)', () => this.resetPose()));
    toolbar.appendChild(this._button('Random Pose', 'cp-btn cp-btn-random', 'Collision-free random pose (P)', () => this.randomPose()));
    this._container.appendChild(toolbar);

    this._jointList = el('div', 'cp-joint-list');
    this._jointList.appendChild(this._emptyState());
    this._container.appendChild(this._jointList);

    this._buildAdvanced();
  }

  _emptyState() {
    return el('div', 'cp-empty', 'No joints — generate a model first');
  }

  _button(label, cls, title, onClick) {
    const btn = el('button', cls, label);
    btn.type = 'button';
    btn.title = title;
    btn.addEventListener('click', onClick);
    return btn;
  }

  _createJointRow(index, name, min, max) {
    const row = el('div', 'cp-joint-row');
    const main = el('div', 'cp-joint-main');

    // "J1" matches the node labels in the graph editor; the MJCF name is in the tooltip.
    const label = el('label', 'cp-joint-label', `J${index + 1}`);
    label.title = name;
    label.htmlFor = `cp-slider-${index}`;
    main.appendChild(label);

    const slider = document.createElement('input');
    slider.type = 'range';
    slider.id = `cp-slider-${index}`;
    slider.className = 'cp-slider';
    slider.min = min;
    slider.max = max;
    slider.step = 0.01;
    slider.value = 0;
    main.appendChild(slider);

    const value = el('span', 'cp-value', '0.00');
    value.title = 'Target (rad)';
    main.appendChild(value);
    row.appendChild(main);

    // Bar = actual position within the joint range; colour = tracking error.
    const bar = el('div', 'cp-progress-wrap');
    const fill = el('div', 'cp-progress-fill cp-err-low');
    bar.appendChild(fill);
    row.appendChild(bar);
    this._jointList.appendChild(row);

    const r = { slider, value, fill, bar, min, max, shownTarget: 0, shownActual: NaN, errClass: 'cp-err-low' };
    slider.addEventListener('input', () => {
      const v = parseFloat(slider.value);
      r.shownTarget = v;
      value.textContent = v.toFixed(2);
      this._viewer.setTargetPosition(index, v);
    });
    this._rows.push(r);
  }

  /** Show a target that was set programmatically (reset / random / external). */
  _showTarget(r, v) {
    r.shownTarget = v;
    r.slider.value = v;   // the browser snaps this to the slider step; shownTarget keeps the exact value
    r.value.textContent = v.toFixed(2);
  }

  /* ---------------------------------------------------------- */
  /*  Servo settings (kept across model rebuilds)                */
  /* ---------------------------------------------------------- */

  _buildAdvanced() {
    const toggle = el('button', 'cp-advanced-toggle');
    toggle.type = 'button';
    toggle.setAttribute('aria-expanded', 'false');
    this._advArrow = el('span', 'cp-advanced-arrow');   // chevron drawn in CSS
    this._advArrow.setAttribute('aria-hidden', 'true');
    toggle.append(this._advArrow, ' Servo settings');
    toggle.addEventListener('click', () => {
      const open = this._advBody.classList.toggle('cp-visible');
      this._advArrow.classList.toggle('cp-expanded', open);
      toggle.setAttribute('aria-expanded', String(open));
    });
    this._container.appendChild(toggle);

    this._advBody = el('div', 'cp-advanced-body');
    this._advBody.appendChild(el('p', 'cp-adv-note',
      'Measured servo response (lynx-hw-v2): a short delay, then a steady ramp up and down. Motion only, no load or contact.'));
    const row = el('div', 'cp-adv-row');
    const lbl = el('label', 'cp-adv-label', 'Max speed (°/s)');
    lbl.htmlFor = 'cp-adv-speed';
    lbl.title = 'Applies from the next move; each servo also keeps its own maximum';
    this._speed = document.createElement('input');
    Object.assign(this._speed, { type: 'range', id: 'cp-adv-speed', className: 'cp-adv-slider', min: 5, max: SPEED_MAX, step: 5, value: SPEED_MAX });
    this._speedOut = el('span', 'cp-adv-value');
    this._speed.addEventListener('input', () => this._setSpeed(Number(this._speed.value)));
    row.append(lbl, this._speed, this._speedOut);
    this._advBody.appendChild(row);
    this._advBody.appendChild(this._button('Servo maximum', 'cp-adv-apply', 'Each servo at its own maximum speed', () => this._setSpeed(SPEED_MAX)));
    this._container.appendChild(this._advBody);
    this._setSpeed(SPEED_MAX);
  }

  /** The speed limit sent with every following target; SPEED_MAX sends none. */
  _setSpeed(v) {
    this._speed.value = v;
    this._speedLimit = v >= SPEED_MAX ? NaN : v;
    this._speedOut.textContent = v >= SPEED_MAX ? 'max' : String(v);
    if (this._viewer.controller) this._viewer.controller.speedLimit = this._speedLimit;
  }

  /* ---------------------------------------------------------- */
  /*  Per-frame mirror of the simulation (viewer frame hook)     */
  /* ---------------------------------------------------------- */

  _onFrame() {
    if (!this._monitoring) return;
    const qpos = this._viewer.qpos, target = this._viewer.qtarget;
    if (!qpos || this._rows.length !== qpos.length) return;

    for (let i = 0; i < this._rows.length; i++) {
      const r = this._rows[i];
      const actual = qpos[i];

      if (!(Math.abs(actual - r.shownActual) <= 0.001)) {   // also true for the initial NaN
        r.shownActual = actual;
        const pct = r.max > r.min ? ((actual - r.min) / (r.max - r.min)) * 100 : 50;
        r.fill.style.width = Math.max(0, Math.min(100, pct)).toFixed(1) + '%';
        r.bar.title = `Actual ${actual.toFixed(2)} rad`;
      }

      const err = Math.abs(target[i] - actual);
      const errClass = err < 0.05 ? 'cp-err-low' : err < 0.2 ? 'cp-err-mid' : 'cp-err-high';
      if (errClass !== r.errClass) {
        r.fill.classList.replace(r.errClass, errClass);
        r.errClass = errClass;
      }

      // Target changed by someone else (e.g. a future script): mirror it once.
      if (target[i] !== r.shownTarget) this._showTarget(r, target[i]);
    }
  }
}

/* ============================================================
   Helpers
   ============================================================ */

function el(tag, cls, text) {
  const e = document.createElement(tag);
  if (cls) e.className = cls;
  if (text !== undefined) e.textContent = text;
  return e;
}

/**
 * Violations (see poseViolations) summed over `poses`, the poses the servos will pass through
 * (ServoController.predict). Stops counting at `giveUpAt` (a candidate that cannot beat the best so far).
 */
function motionViolations(model, poses, giveUpAt = Infinity) {
  let v = 0;
  // Check the goal pose first: it is the likeliest to fail, so bad samples bail out early.
  for (const pose of [poses[poses.length - 1], ...poses.slice(0, -1)]) {
    if (v >= giveUpAt) break;
    try {
      v += poseViolations(model, pose);
    } catch (e) {
      /* never block motion on a check failure */
    }
  }
  return v;
}
