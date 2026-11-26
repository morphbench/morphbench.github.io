/* ============================================================
   Lynx Control Panel: per-joint target sliders + PD settings
   ============================================================ */

import { poseViolations } from './mjcf-generator.js';

const RANDOM_POSE_TRIES = 20;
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
    this._overrides = {};   // PD settings the user changed; re-applied to every new model

    this._build();
    viewer.onFrame((moved) => this._onFrame(moved));
  }

  /* ---------------------------------------------------------- */
  /*  Public API                                                 */
  /* ---------------------------------------------------------- */

  /** Rebuild the slider rows (and PD settings) for the viewer's current model. */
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
    this._applyOverrides();
    this._syncAdvancedFromViewer();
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
    const start = this._viewer.getCurrentPositions();

    const sample = () => ranges.map(([lo, hi]) => lo + Math.random() * (hi - lo));

    let best = null, bestScore = Infinity;
    for (let t = 0; t < RANDOM_POSE_TRIES && bestScore > 0; t++) {
      const cand = sample();
      const score = model ? motionViolations(model, start, cand, bestScore) : 0;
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
  /*  Advanced PD settings (live; kept across model rebuilds)    */
  /* ---------------------------------------------------------- */

  _buildAdvanced() {
    const toggle = el('button', 'cp-advanced-toggle');
    toggle.type = 'button';
    toggle.setAttribute('aria-expanded', 'false');
    this._advArrow = el('span', 'cp-advanced-arrow');   // chevron drawn in CSS
    this._advArrow.setAttribute('aria-hidden', 'true');
    toggle.append(this._advArrow, ' PD settings');
    toggle.addEventListener('click', () => {
      const open = this._advBody.classList.toggle('cp-visible');
      this._advArrow.classList.toggle('cp-expanded', open);
      toggle.setAttribute('aria-expanded', String(open));
    });
    this._container.appendChild(toggle);

    this._advBody = el('div', 'cp-advanced-body');
    this._adv = {
      kp:     this._advSliderRow('kp', 'Kp (all joints)', 100, 2000, 1),
      kd:     this._advSliderRow('kd', 'Kd (all joints)', 10, 200, 1),
      maxVel: this._advSliderRow('maxVel', 'Max vel (rad/s)', 0.5, 5.0, 0.1),
      maxAcc: this._advSliderRow('maxAcc', 'Max acc (rad/s²)', 2.0, 20.0, 0.5),
    };
    const defaults = this._button('Model defaults', 'cp-adv-apply', 'Forget the changes above and use the per-motor defaults', () => {
      this._overrides = {};
      this._viewer.restoreDefaultPD();
      this._syncAdvancedFromViewer();
    });
    this._advBody.appendChild(defaults);
    this._container.appendChild(this._advBody);
  }

  _advSliderRow(key, label, min, max, step) {
    const row = el('div', 'cp-adv-row');
    const id = `cp-adv-${key}`;
    const lbl = el('label', 'cp-adv-label', label);
    lbl.htmlFor = id;
    const slider = document.createElement('input');
    Object.assign(slider, { type: 'range', id, className: 'cp-adv-slider', min, max, step });
    const out = el('span', 'cp-adv-value');
    const digits = step < 1 ? 1 : 0;
    const show = (v) => { out.textContent = Number(v).toFixed(digits); };
    slider.addEventListener('input', () => {
      const v = parseFloat(slider.value);
      show(v);
      this._overrides[key] = v;
      this._applyOverrides();
    });
    row.append(lbl, slider, out);
    this._advBody.appendChild(row);
    return { slider, show };
  }

  /** Push the user's PD overrides into the running controller. */
  _applyOverrides() {
    const o = this._overrides;
    const n = this._viewer.getJointCount();
    if (n === 0) return;
    this._viewer.setPDGains(
      o.kp !== undefined ? new Array(n).fill(o.kp) : null,
      o.kd !== undefined ? new Array(n).fill(o.kd) : null,
    );
    this._viewer.setLimits(null, o.maxVel, o.maxAcc);
  }

  /** Show the controller's actual values (joint 1's gains; the defaults are uniform). */
  _syncAdvancedFromViewer() {
    const s = this._viewer.getPDSettings();
    if (!s) return;
    const set = (ctl, v) => { ctl.slider.value = v; ctl.show(v); };
    set(this._adv.kp, s.kp[0]);
    set(this._adv.kd, s.kd[0]);
    set(this._adv.maxVel, s.maxVelocity);
    set(this._adv.maxAcc, s.maxAcceleration);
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

      if (Math.abs(actual - r.shownActual) > 0.001) {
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
 * Violations (see poseViolations) summed along the motion start -> goal.
 * The PD controller moves every joint at the same velocity/acceleration
 * limit, so joints with a short way to go arrive early: at travel d along the
 * motion, joint i sits at start_i + clamp(goal_i - start_i, -d, d). Checked
 * every PATH_CHECK_STEP rad of the longest joint travel. Stops counting at
 * `giveUpAt` (a candidate that cannot beat the best so far).
 */
function motionViolations(model, start, goal, giveUpAt = Infinity) {
  const delta = goal.map((g, i) => g - (start[i] || 0));
  const longest = Math.max(...delta.map(Math.abs));
  const steps = Math.max(1, Math.ceil(longest / PATH_CHECK_STEP));
  // Check the goal pose first: it is the likeliest to fail, so bad samples bail out early.
  const order = [steps];
  for (let s = 1; s < steps; s++) order.push(s);
  let v = 0;
  for (const s of order) {
    if (v >= giveUpAt) break;
    const d = (s / steps) * longest;
    const pose = delta.map((dl, i) => (start[i] || 0) + Math.max(-d, Math.min(d, dl)));
    try {
      v += poseViolations(model, pose);
    } catch (e) {
      /* never block motion on a check failure */
    }
  }
  return v;
}
