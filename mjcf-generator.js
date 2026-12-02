/**
 * mjcf-generator.js
 *
 * Lynx morphology config  ->  MuJoCo MJCF, through the real Lynx builder.
 *
 *   lynx-morphology.js  buildLynxChain: MuJoCode's browser port of
 *                       LynxRobotics-v2 lynx2.morph build_xml (joints, Bezier
 *                       tubes with clamp meshes, collision geoms, actuators).
 *   lynx-template.js    the lab arm's scene, base and tool XML (the lynx-hw-v2
 *                       push stick), the lab description (defaults for every
 *                       builder key) and the lab calibration's joint limits;
 *                       names its hardware version and source commit.
 *
 * generateMJCF() does what MuJoCode's applyLynxMorphology does with a chain:
 * EE body at the chain's end frame, chain under lynx_base, actuators replaced,
 * then refineLynxVisuals (official joint shells/caps over the lynxg1_joint*
 * geoms, physical housing cylinders hidden, tubes in the lynx_tube material).
 * Two site additions, both outside the builder: joint ranges from the lab
 * calibration by joint index (the sliders need ranges), and a tube keeps its
 * own rgba when the config sets tube_colors for it (the editor's colour field).
 *
 * The config uses the builder's own keys (num_joints, genotype_joints,
 * genotype_tube, rotation_angles, l{k}_end_point_pos, l{k}_end_point_theta,
 * l{k}_dual_point_distance | dual_point_distance, tube_colors, ...). Missing
 * keys come from the lab description; nothing else is renamed or converted.
 *
 * Also here: locating a builder error on a joint / link, and a cheap rest-pose
 * collision check on the generated collision geoms (MuJoCo's pair filter,
 * boolean GJK on the exact cylinders and boxes).
 *
 * Runs in the browser and in Node (no DOM).
 */

import { buildLynxChain } from './lynx-morphology.js';
import { LYNX_TEMPLATE } from './lynx-template.js';

export const MAX_JOINTS = 6;
export const MIN_JOINTS = 1;
/** Height of the table top = lynx_base origin. */
export const TABLE_TOP_Z = 0.61801;
/** Lab calibration (deg) by joint index; see LYNX_TEMPLATE.jointLimitsSource. */
export const JOINT_LIMITS_DEG = LYNX_TEMPLATE.jointLimitsDeg;
export const JOINT_LIMITS_SOURCE = LYNX_TEMPLATE.jointLimitsSource;
export const LAB_DESCRIPTION = LYNX_TEMPLATE.labDescription;
export const MESH_NAME = 'clamp_0226';
/** { profile, repository, commit, pushTool }: the hardware version every generated arm has. */
export const HARDWARE = LYNX_TEMPLATE.hardware;

const clone = (x) => JSON.parse(JSON.stringify(x));

/**
 * Servo size class of joint j (1-based) in an n-joint arm, exactly as the
 * builder picks it: J1-2 massive, J3-4 standard, J5-6 lite; a 3-joint arm
 * uses lite for J2 and J3.
 */
export function jointClass(j, n) {
  if (n === 3 && j > 1) return 'lite';
  return j <= 2 ? 'massive' : j <= 4 ? 'standard' : 'lite';
}

/** The builder's per-class motor defaults (lynx-morphology.js), overridden by motor_{cls}_* keys. */
const MOTOR_DEFAULTS = {
  massive: { armature: 10, damping: 0.1, frictionloss: 50, max_torque: 200, mass: 0.5 },
  standard: { armature: 2, damping: 0.1, frictionloss: 15, max_torque: 75, mass: 0.3 },
  lite: { armature: 1, damping: 0.05, frictionloss: 5, max_torque: 20, mass: 0.2 },
};
export function motorFor(cls, desc = LAB_DESCRIPTION) {
  const out = {};
  for (const [k, v] of Object.entries(MOTOR_DEFAULTS[cls])) out[k] = desc[`motor_${cls}_${k}`] ?? v;
  return out;
}

/** Builder description: the lab arm's description with the config's keys on top. */
export function describeMorphology(cfg = {}) {
  const d = clone(LAB_DESCRIPTION);
  for (const [k, v] of Object.entries(cfg)) {
    if (v === undefined || v === null) continue;
    if (k === 'tube_colors' && Array.isArray(v)) {
      // Per-link override: unset entries keep the lab value.
      d.tube_colors = (d.tube_colors || []).slice();
      v.forEach((c, i) => { if (Array.isArray(c)) d.tube_colors[i] = c.slice(); });
      continue;
    }
    d[k] = clone(v);
  }
  return d;
}

/**
 * Where a builder error comes from. The builder walks the chain joint by
 * joint (joint j, then tube j), so the first joint count at which it throws
 * names the module: a rotation error is joint k, a tube error is link k-1.
 * @returns {{ kind: 'joint'|'link'|'arm', index: number, message: string } | null}
 */
export function locateBuildError(desc) {
  try { buildLynxChain(desc, MESH_NAME); return null; } catch (err) {
    const message = err.message || String(err);
    const n = Number(desc.num_joints);
    if (!Number.isInteger(n) || n < MIN_JOINTS || n > MAX_JOINTS) return { kind: 'arm', index: 0, message };
    for (let k = 1; k <= n; k++) {
      try { buildLynxChain({ ...desc, num_joints: k }, MESH_NAME); } catch (e) {
        const msg = e.message || String(e);
        if (/tube/i.test(msg) && k > 1) return { kind: 'link', index: k - 1, message: msg };
        return { kind: 'joint', index: k, message: msg };
      }
    }
    // Truncated chains all build: the last tube only exists in the full arm.
    return { kind: 'link', index: n - 1, message };
  }
}

// ---------------------------------------------------------------------------
// A tiny tag rewriter for the builder's XML (self-closing geoms / joints and
// nested bodies, double-quoted attributes, no text content).
// ---------------------------------------------------------------------------

const TAG_RE = /<(\/?)([A-Za-z_][\w:.-]*)((?:\s+[\w:./-]+\s*=\s*"[^"]*")*)\s*(\/?)>/g;
const ATTR_RE = /([\w:./-]+)\s*=\s*"([^"]*)"/g;

function parseAttrs(text) {
  const a = {};
  for (const m of text.matchAll(ATTR_RE)) a[m[1]] = m[2];
  return a;
}
const attrString = (a) => Object.entries(a).map(([k, v]) => ` ${k}="${v}"`).join('');

/**
 * MuJoCode refineLynxVisuals for the chain XML (the base part is already in
 * the template), plus the site's per-tube colour. Shells/caps are appended at
 * the end of their parent body, as MuJoCode does.
 */
function refineChain(xml, customTubeRgba) {
  const out = [];
  const stack = [];   // open bodies: { name, extra: [] }
  let last = 0;
  for (const m of xml.matchAll(TAG_RE)) {
    out.push(xml.slice(last, m.index));
    last = m.index + m[0].length;
    const [, closing, tag, attrText, selfClosing] = m;
    if (tag === 'body' && closing) {
      const b = stack.pop();
      out.push(b.extra.join(''), '</body>');
      continue;
    }
    if (tag === 'body') {
      stack.push({ name: parseAttrs(attrText).name || '', extra: [] });
      out.push(m[0]);
      if (selfClosing) stack.pop();
      continue;
    }
    if (tag !== 'geom') { out.push(m[0]); continue; }
    const a = parseAttrs(attrText);
    const parent = stack[stack.length - 1] || { name: '', extra: [] };
    const name = a.name || '';
    if (name.startsWith('lynxg1_joint')) {
      const [radius, half] = a.size.split(/\s+/).map(Number);
      const kind = radius > 0.05 ? 'massive' : half > 0.047 ? 'lite' : 'standard';
      let q = (a.quat || '1 0 0 0').split(/\s+/).map(Number);
      if (parent.name.endsWith('_fixed')) q = [-q[2], -q[3], q[0], q[1]];
      for (const part of ['shell', 'cap']) {
        parent.extra.push(`<geom${attrString({
          name: `official_${name.slice(7)}_${part}`, type: 'mesh', mesh: `lynx_official_${kind}_${part}`,
          pos: a.pos || '0 0 0', quat: q.join(' '), mass: 0, contype: 0, conaffinity: 0, group: 1,
          material: part === 'cap' ? 'lynx_cap' : 'lynx_metal',
        })}/>`);
      }
    }
    if (parent.name.startsWith('joint') && (a.contype || '0') === '0' && !name.startsWith('official_')) a.rgba = '0 0 0 0';
    const tube = /^lynx_tube(\d+)_seg_\d+_visual$/.exec(name);
    if (tube) {
      const custom = customTubeRgba[Number(tube[1]) - 1];
      if (custom) a.rgba = custom.join(' ');
      else { delete a.rgba; a.material = 'lynx_tube'; }
    }
    out.push(`<geom${attrString(a)}/>`);
  }
  out.push(xml.slice(last));
  return out.join('');
}

/** limited="true" range="..." (rad) on jointK_joint from the lab calibration. */
function applyJointLimits(xml) {
  return xml.replace(/<joint name="joint(\d+)_joint"/g, (s, k) => {
    const lim = JOINT_LIMITS_DEG[Number(k) - 1];
    if (!lim) return s;
    const r = lim.map((v) => (v * Math.PI / 180).toFixed(6)).join(' ');
    return `${s} limited="true" range="${r}"`;
  });
}

/** The hardware label as MuJoCo custom text (readable from the compiled model). */
function hardwareXml() {
  const text = { hardware_profile: HARDWARE.profile, hardware_repository: HARDWARE.repository, hardware_commit: HARDWARE.commit };
  return `  <custom>${Object.entries(text).map(([name, data]) => `<text name="${name}" data="${data}"/>`).join('')}</custom>\n`;
}

/**
 * Full MJCF of a morphology on the lab table. Mesh files are referenced as
 * assets/lynx/*.stl. Throws the builder's error unchanged.
 * @returns {string}
 */
export function generateMJCF(cfg) {
  const desc = describeMorphology(cfg);
  const chain = buildLynxChain(desc, MESH_NAME);
  const ee = LYNX_TEMPLATE.ee.replace(
    /^<body name="ee_cylinder" pos="[^"]*" quat="[^"]*">/,
    `<body name="ee_cylinder" pos="${chain.endPosition.join(' ')}" quat="${chain.endQuaternion.join(' ')}">`,
  );
  const custom = Array.isArray(cfg.tube_colors) ? cfg.tube_colors.map((c) => (Array.isArray(c) ? c : null)) : [];
  const body = applyJointLimits(refineChain(chain.prefix + ee + chain.suffix, custom));
  const tail = LYNX_TEMPLATE.tail.replace(/<\/mujoco>\s*$/, `${hardwareXml()}</mujoco>`);
  return LYNX_TEMPLATE.head + body + LYNX_TEMPLATE.mid + chain.actuators + tail;
}

/** Per-joint PD gains / torque limits of the generated position actuators. */
export function getDefaultPDParams(cfg) {
  const { actuators } = buildLynxChain(describeMorphology(cfg), MESH_NAME);
  const kp = [], kd = [], effortLimit = [];
  for (const m of actuators.matchAll(/<position ([^>]*)\/>/g)) {
    const a = parseAttrs(m[1]);
    kp.push(Number(a.kp));
    kd.push(Number(a.kv));
    effortLimit.push(Number(a.forcerange.split(/\s+/)[1]));
  }
  return { kp, kd, effort_limit: effortLimit, max_velocity: 2.0, max_acceleration: 10.0 };
}

// ---------------------------------------------------------------------------
// Parse without a DOM: { bodies, joints, geoms } in the shape viewer.js
// MJCFParser.parse returns (the fields the checks use).
// ---------------------------------------------------------------------------

export function parseMJCFLite(xml) {
  const nums = (s) => (s ? s.trim().split(/\s+/).map(Number) : null);
  const src = xml.slice(xml.indexOf('<worldbody'), xml.indexOf('</worldbody>'));
  const bodies = [], joints = [], geoms = [];
  const stack = ['__worldbody__'];
  for (const m of src.matchAll(TAG_RE)) {
    const [, closing, tag, attrText, selfClosing] = m;
    if (tag === 'worldbody') continue;
    if (tag === 'body') {
      if (closing) { stack.pop(); continue; }
      const a = parseAttrs(attrText);
      const name = a.name || `body_${bodies.length}`;
      bodies.push({ name, parent: stack[stack.length - 1], pos: nums(a.pos), quat: nums(a.quat) });
      if (!selfClosing) stack.push(name);
      continue;
    }
    const a = parseAttrs(attrText);
    const body = stack[stack.length - 1];
    if (tag === 'joint') {
      joints.push({ name: a.name, body, type: a.type || 'hinge', axis: nums(a.axis) || [0, 0, 1], pos: nums(a.pos), range: nums(a.range) || [-Math.PI, Math.PI] });
    } else if (tag === 'geom') {
      geoms.push({
        name: a.name || '', body, type: a.type || 'sphere', size: nums(a.size) || [0.01], pos: nums(a.pos) || [0, 0, 0],
        quat: nums(a.quat), group: parseInt(a.group || '0', 10),
        contype: a.contype !== undefined ? parseInt(a.contype, 10) : 1,
        conaffinity: a.conaffinity !== undefined ? parseInt(a.conaffinity, 10) : 1,
        margin: a.margin !== undefined ? parseFloat(a.margin) : 0,
      });
    }
  }
  return { bodies, joints, geoms };
}

// ---------------------------------------------------------------------------
// Collision check of a pose on the generated collision geoms.
//   pairs:   MuJoCo's rules: contype/conaffinity bitmasks, never inside one
//            weld (rigid group), never between a weld and its parent weld
//            unless that parent is the world;
//   contact: distance below the larger margin, boolean GJK on the exact
//            convex shapes (cylinders, boxes);
//   tubes:   the ~98 interior collision cylinders of a tube are merged into
//            chords of TUBE_MERGE (the curve is smooth); end clamps stay exact.
// ---------------------------------------------------------------------------

const TUBE_MERGE = 7;
const TUBE_COLLISION_RE = /^lynx_tube(\d+)_seg_(\d+)_collision$/;

const vadd = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const vsub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const vmul = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
const vdot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const vcross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const vlen = (a) => Math.sqrt(vdot(a, a));
function qmul(a, b) {
  return [
    a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
    a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
    a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
  ];
}
const qnorm = (q) => { const n = Math.hypot(...q) || 1; return q.map((x) => x / n); };
const qrot = (q, v) => qmul(qmul(q, [0, ...v]), [q[0], -q[1], -q[2], -q[3]]).slice(1);
const qaxis = (ax, t) => { const n = vlen(ax) || 1, s = Math.sin(t / 2); return [Math.cos(t / 2), ax[0] / n * s, ax[1] / n * s, ax[2] / n * s]; };

const prepared = new WeakMap();

function prepare(model) {
  let p = prepared.get(model);
  if (p) return p;
  const index = new Map([['__worldbody__', 0]]);
  const bodies = [{ name: '__worldbody__', parent: -1, pos: [0, 0, 0], quat: [1, 0, 0, 0], joint: -1 }];
  for (const b of model.bodies) {
    index.set(b.name, bodies.length);
    bodies.push({ name: b.name, parent: index.get(b.parent) ?? 0, pos: b.pos || [0, 0, 0], quat: b.quat ? qnorm(b.quat) : [1, 0, 0, 0], joint: -1 });
  }
  model.joints.forEach((j, i) => { const b = index.get(j.body); if (b !== undefined && j.type === 'hinge') bodies[b].joint = i; });
  const weld = bodies.map(() => 0);
  for (let i = 1; i < bodies.length; i++) weld[i] = bodies[i].joint >= 0 ? i : weld[bodies[i].parent];
  const parentWeld = (w) => (w === 0 ? 0 : weld[bodies[w].parent]);
  const base = index.get('lynx_base') ?? 0;
  const isArm = bodies.map((_, i) => { for (let k = i; k > 0; k = bodies[k].parent) if (k === base) return i !== base; return false; });

  const shapes = [], runs = new Map();
  for (const g of model.geoms) {
    if (!(g.contype || g.conaffinity)) continue;
    const b = index.get(g.body) ?? 0;
    const common = { body: b, weld: weld[b], arm: isArm[b], contype: g.contype, conaffinity: g.conaffinity, margin: g.margin || 0, name: g.name };
    const q = g.quat ? qnorm(g.quat) : [1, 0, 0, 0];
    if (g.type === 'cylinder' || g.type === 'capsule') {
      const ax = qrot(q, [0, 0, g.size[1]]);
      const s = { ...common, kind: g.type === 'capsule' ? 'cap' : 'cyl', a: vsub(g.pos, ax), b: vadd(g.pos, ax), r: g.size[0] };
      const t = TUBE_COLLISION_RE.exec(g.name);
      if (t) { if (!runs.has(b)) runs.set(b, []); runs.get(b).push({ ...s, seg: Number(t[2]) }); } else shapes.push(s);
    } else if (g.type === 'box') {
      shapes.push({ ...common, kind: 'box', c: g.pos, ax: [qrot(q, [1, 0, 0]), qrot(q, [0, 1, 0]), qrot(q, [0, 0, 1])], e: g.size.slice(0, 3) });
    } else if (g.type === 'sphere') {
      shapes.push({ ...common, kind: 'cap', a: g.pos, b: g.pos, r: g.size[0] });
    } else if (g.type === 'plane') {
      shapes.push({ ...common, kind: 'plane', c: g.pos, n: qrot(q, [0, 0, 1]) });
    }
    // Meshes carry no collision here (the builder's are visual only).
  }
  for (const segs of runs.values()) {
    segs.sort((x, y) => x.seg - y.seg);
    const last = segs.length - 1;
    shapes.push(segs[0], segs[last]);
    for (let i = 1; i < last; i += TUBE_MERGE) {
      const j = Math.min(last - 1, i + TUBE_MERGE - 1);
      shapes.push({ ...segs[i], b: segs[j].b });
    }
  }
  const pairs = [];
  for (let i = 0; i < shapes.length; i++) {
    for (let j = i + 1; j < shapes.length; j++) {
      const s = shapes[i], t = shapes[j];
      if (!s.arm && !t.arm) continue;
      if (!((s.contype & t.conaffinity) || (t.contype & s.conaffinity))) continue;
      if (s.weld === t.weld) continue;
      if (s.weld && t.weld && (s.weld === parentWeld(t.weld) || t.weld === parentWeld(s.weld))) continue;
      pairs.push([i, j]);
    }
  }
  p = { bodies, shapes, pairs, isArm };
  prepared.set(model, p);
  return p;
}

function kinematics(model, prep, q) {
  const { bodies } = prep;
  const P = [[0, 0, 0]], Q = [[1, 0, 0, 0]];
  for (let i = 1; i < bodies.length; i++) {
    const b = bodies[i];
    let pos = b.pos, quat = b.quat;
    const angle = b.joint >= 0 && q ? q[b.joint] || 0 : 0;
    if (angle) {
      const j = model.joints[b.joint], r = qaxis(j.axis, angle), jp = j.pos || [0, 0, 0];
      pos = vadd(pos, qrot(quat, vsub(jp, qrot(r, jp))));
      quat = qmul(quat, r);
    }
    P[i] = vadd(P[b.parent], qrot(Q[b.parent], pos));
    Q[i] = qmul(Q[b.parent], quat);
  }
  return { P, Q };
}

function placed(s, P, Q) {
  const p = P[s.body], q = Q[s.body];
  if (s.kind === 'plane') return { s, kind: 'plane', c: vadd(p, qrot(q, s.c)), n: qrot(q, s.n), R: Infinity };
  if (s.kind === 'box') return { s, kind: 'box', c: vadd(p, qrot(q, s.c)), ax: s.ax.map((v) => qrot(q, v)), e: s.e, R: vlen(s.e) };
  const a = vadd(p, qrot(q, s.a)), b = vadd(p, qrot(q, s.b));
  const h = vlen(vsub(b, a)) / 2, u = h > 1e-12 ? vmul(vsub(b, a), 1 / (2 * h)) : [0, 0, 1];
  return { s, kind: s.kind, c: vmul(vadd(a, b), 0.5), u, h, r: s.r, R: s.kind === 'cap' ? h + s.r : Math.hypot(h, s.r) };
}

function support(w, d) {
  if (w.kind === 'box') {
    let p = w.c;
    for (let i = 0; i < 3; i++) p = vadd(p, vmul(w.ax[i], vdot(d, w.ax[i]) >= 0 ? w.e[i] : -w.e[i]));
    return p;
  }
  const du = vdot(d, w.u);
  const p = vadd(w.c, vmul(w.u, du >= 0 ? w.h : -w.h));
  if (w.kind === 'cap') return vadd(p, vmul(d, w.r / (vlen(d) || 1)));
  const perp = vsub(d, vmul(w.u, du)), pl = vlen(perp);
  return pl > 1e-12 ? vadd(p, vmul(perp, w.r / pl)) : p;
}

/** Boolean GJK: does A, grown by `margin`, overlap B? */
function overlap(A, B, margin) {
  const sup = (d) => vsub(vadd(support(A, d), vmul(d, margin / (vlen(d) || 1))), support(B, vmul(d, -1)));
  let d = vsub(B.c, A.c);
  if (vlen(d) < 1e-12) d = [1, 0, 0];
  let simplex = [sup(d)];
  d = vmul(simplex[0], -1);
  for (let it = 0; it < 64; it++) {
    if (vdot(d, d) < 1e-24) return true;
    const a = sup(d);
    if (vdot(a, d) < 0) return false;
    simplex.unshift(a);
    const r = gjkStep(simplex);
    if (r === true) return true;
    ({ simplex, d } = r);
  }
  return true;
}

function gjkStep(s) {
  const same = (u, v) => vdot(u, v) > 0;
  if (s.length === 2) {
    const [a, b] = s, ab = vsub(b, a), ao = vmul(a, -1);
    return same(ab, ao) ? { simplex: [a, b], d: vcross(vcross(ab, ao), ab) } : { simplex: [a], d: ao };
  }
  if (s.length === 3) {
    const [a, b, c] = s, ab = vsub(b, a), ac = vsub(c, a), ao = vmul(a, -1), abc = vcross(ab, ac);
    if (same(vcross(abc, ac), ao)) return same(ac, ao) ? { simplex: [a, c], d: vcross(vcross(ac, ao), ac) } : gjkStep([a, b]);
    if (same(vcross(ab, abc), ao)) return gjkStep([a, b]);
    return same(abc, ao) ? { simplex: [a, b, c], d: abc } : { simplex: [a, c, b], d: vmul(abc, -1) };
  }
  const [a, b, c, e] = s, ab = vsub(b, a), ac = vsub(c, a), ae = vsub(e, a), ao = vmul(a, -1);
  if (same(vcross(ab, ac), ao)) return gjkStep([a, b, c]);
  if (same(vcross(ac, ae), ao)) return gjkStep([a, c, e]);
  if (same(vcross(ae, ab), ao)) return gjkStep([a, e, b]);
  return true;
}

/**
 * Contacts of a pose.
 * @param {object} model  parsed MJCF (viewer.js MJCFParser.parse or parseMJCFLite)
 * @param {number[]} [q]  joint angles aligned with model.joints; omitted = rest
 * @returns {{ pairs: Array<[string, string]>, below: string[] }}
 *   pairs: body names of colliding geoms (arm-arm and arm-world, world = '__worldbody__');
 *   below: arm bodies whose origin is under the table top.
 */
export function collisionReport(model, q) {
  const prep = prepare(model);
  const { P, Q } = kinematics(model, prep, q);
  const w = prep.shapes.map((s) => placed(s, P, Q));
  const seen = new Set(), pairs = [];
  for (const [i, j] of prep.pairs) {
    const A = w[i], B = w[j], margin = Math.max(A.s.margin, B.s.margin);
    if (A.kind === 'plane' || B.kind === 'plane') {
      // Half-space: the shape's deepest point along -n against the plane.
      const [pl, o] = A.kind === 'plane' ? [A, B] : [B, A];
      if (vdot(vsub(support(o, vmul(pl.n, -1)), pl.c), pl.n) > margin) continue;
    } else {
      if (vlen(vsub(A.c, B.c)) > A.R + B.R + margin) continue;
      if (!overlap(A, B, margin)) continue;
    }
    const pair = [prep.bodies[A.s.body].name, prep.bodies[B.s.body].name].sort();
    const key = pair.join('|');
    if (!seen.has(key)) { seen.add(key); pairs.push(pair); }
  }
  const below = prep.bodies.filter((b, i) => prep.isArm[i] && P[i][2] < TABLE_TOP_Z - 1e-8).map((b) => b.name);
  return { pairs, below };
}

/** Number of problems of a pose: colliding body pairs, +1 if any arm body is under the table top. */
export function poseViolations(model, q) {
  const r = collisionReport(model, q);
  return r.pairs.length + (r.below.length ? 1 : 0);
}
