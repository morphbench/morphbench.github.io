/**
 * lynx-servo.js: the measured response of the Lynx servos (lynx-hw-v2).
 *
 * LynxJointSim is LynxRobotics-v2's lynx2.ident.model.JointSim (ported in MuJoCode's lynx-servo.js, unchanged):
 * dead time, then a trapezoidal ramp toward the latest target. Units: s and deg.
 * tools/check_servo.mjs checks it against samples from the Python class.
 *
 * ServoController drives one LynxJointSim per joint. The models are the lab arm's, by servo id, as in
 * lynx2.sim: joint k of any arm uses servo k - 1. The page's motion is kinematic: no gravity, load or contact.
 */

import { LYNX_TEMPLATE } from './lynx-template.js';

const DEG = 180 / Math.PI;

export class LynxJointSim {
  constructor(m, q0, t0 = 0, dt = 0.001) {
    Object.assign(this, { m, dt, t: t0, q: q0, v: 0, target: q0, received: q0, v_lim: m.v_max, pending: [], braking: false });
  }

  /** A frame reaches the servo at `t`: kind 'D' (target, speed limit or NaN) or 'H' (hold). */
  command(t, kind, target = 0, sd = NaN) {
    this.advance(t);
    if (kind === 'D') this.received = target;
    let at = t + (kind === 'H' ? this.m.hold_delay_s : Math.abs(this.v) > 0.5 ? this.m.dead_time_moving_s : this.m.dead_time_s);
    if (this.pending.length) at = Math.max(at, this.pending[this.pending.length - 1][0]);
    this.pending.push([at, kind, target, sd]);
  }

  advance(t) {
    const { m, dt } = this;
    while (this.t + dt <= t + 1e-12) {
      this.t += dt;
      while (this.pending.length && this.pending[0][0] <= this.t) {
        const [, kind, target, sd] = this.pending.shift();
        if (kind === 'H') this.braking = true;
        else if (Math.abs(target - this.target) > 1e-6 || this.braking) {   // a repeated target is ignored, speed included
          this.braking = false;
          this.target = target;
          this.v_lim = Number.isNaN(sd) ? m.v_max : Math.min(m.v_max, m.sd_gain * sd);
        }
      }
      let v = this.v, want, rate;
      if (this.braking) { want = 0; rate = m.hold_decel; } else {
        const err = this.target - this.q, stop = (err < 0 ? -1 : 1) * Math.sqrt(2 * m.decel * Math.abs(err));
        want = Math.min(this.v_lim, Math.max(-this.v_lim, stop));
        rate = Math.abs(want) > Math.abs(v) && want * v >= 0 ? m.accel : m.decel;
      }
      v += Math.min(rate * dt, Math.max(-rate * dt, want - v));
      this.q += v * dt;
      this.v = v;
      if (this.braking && v === 0) { this.braking = false; this.target = this.q; }
    }
  }

  clone() {
    const c = Object.assign(new LynxJointSim(this.m, this.q), this);
    c.pending = this.pending.map((e) => [...e]);
    return c;
  }
}

/** The controller the viewer runs: targets and positions in rad, aligned with the joints. */
export class ServoController {
  constructor(n, models = LYNX_TEMPLATE.servo.lab) {
    if (n > models.length) throw new Error(`No measured servo for joint ${models.length + 1}`);
    this.n = n;
    this.models = models.slice(0, n);
    this.speedLimit = NaN;               // deg/s sent with the next target; NaN: each servo's own maximum
    this.qpos = new Float64Array(n);
    this.target = new Float64Array(n);
    this.reset();
  }

  reset() {
    this.t = 0;
    this.qpos.fill(0);
    this.target.fill(0);
    this.sims = this.models.map((m) => new LynxJointSim(m, 0));
  }

  setTarget(i, rad) {
    this.target[i] = rad;
    this.sims[i].command(this.t, 'D', rad * DEG, this.speedLimit);
  }

  /** Advance by `dt` seconds. */
  step(dt) {
    this.t += dt;
    for (let i = 0; i < this.n; i++) {
      this.sims[i].advance(this.t);
      this.qpos[i] = this.sims[i].q / DEG;
    }
  }

  /** The poses (rad) the arm would pass through to `goal` from its current state, one per `maxStep` rad of travel. */
  predict(goal, maxStep) {
    const sims = this.sims.map((s) => s.clone());
    sims.forEach((s, i) => s.command(this.t, 'D', goal[i] * DEG, this.speedLimit));
    const pose = () => sims.map((s) => s.q / DEG);
    const poses = [];
    let last = pose();
    for (let t = this.t; t < this.t + 60;) {
      t += 0.005;
      for (const s of sims) s.advance(t);
      const q = pose();
      if (q.some((x, i) => Math.abs(x - last[i]) >= maxStep)) { poses.push(q); last = q; }
      if (sims.every((s) => !s.pending.length && Math.abs(s.v) < 0.5 && Math.abs(s.target - s.q) < 0.01)) break;
    }
    poses.push(goal.slice());
    return poses;
  }
}
