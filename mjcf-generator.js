/**
 * mjcf-generator.js
 *
 * Lynx morphology config (JSON)  ->  MuJoCo MJCF (XML string), plus the cheap
 * geometric checks the page uses to reject bad morphologies / poses.
 *
 * The arm is the one MuJoCode builds (and, through it, LynxRobotics-v2
 * lynx2.morph.build_xml):
 *   - lynx-morphology.js (vendored MuJoCode buildLynxChain): joints, Bezier
 *     tubes of 100 segments with clamp meshes, collision geoms, actuators;
 *   - lynx-template.js (generated from MuJoCode's lynx-lab manifest): the
 *     table scene, base, end-effector body, materials and mesh assets;
 *   - refineVisuals below: MuJoCode's refineLynxVisuals (official joint shells
 *     and caps over the lynxg1_joint* geoms, hidden housing cylinders, tube
 *     material);
 *   - joint ranges: LynxRobotics-v2 calibration/lynx.yaml limits by joint index.
 *
 * Config keys (the graph editor's; all optional, missing ones come from the
 * lab arm, lynx2/morph/lab_arm.yaml):
 *   num_joints (1-6), joint_types ['inline'|'orthogonal'] | genotype_joints,
 *   rotation_angles (deg), genotype_tube (1 = tube link, 0 = direct), and per
 *   link k = 1..N-1: l{k}_end_point_pos [x,y,z], l{k}_end_point_theta (deg),
 *   l{k}_dual_point_distance (or the global dual_point_distance).
 *   Any other LynxRobotics-v2 description key (motor_*, tube_radiuses, ...)
 *   passes through to the chain builder.
 *
 * No external dependencies besides the two vendored modules; runs in the
 * browser and in Node (tools/parity.py drives it through node).
 */

import { buildLynxChain } from './lynx-morphology.js';
import { LYNX_TEMPLATE } from './lynx-template.js';

/** Table-top surface = lynx_base origin (LynxRobotics-v2 TABLE_TOP_Z). */
export const TABLE_TOP_Z = 0.61801;
/** Joints the Lynx constructor supports (LynxRobotics-v2 construct, MuJoCode buildLynxChain). */
export const MAX_JOINTS = 6;
/** Calibrated limits (deg) of the lab arm's servos, by joint index (LynxRobotics-v2 calibration/lynx.yaml). */
export const JOINT_LIMITS_DEG = LYNX_TEMPLATE.jointLimitsDeg;
export const MODEL_SOURCE = LYNX_TEMPLATE.source;

const MESH_NAME = 'clamp_0226';

// ---------------------------------------------------------------------------
// Config -> LynxRobotics-v2 description
// ---------------------------------------------------------------------------

const clone = (x) => JSON.parse(JSON.stringify(x));

/**
 * The LynxRobotics-v2 robot_description_dict for an editor config: the lab
 * arm overlaid with the config, joint_types folded into genotype_joints.
 */
export function describeMorphology(cfg = {}) {
  const d = clone(LYNX_TEMPLATE.labDescription);
  for (const [k, v] of Object.entries(cfg)) {
    if (k !== 'joint_types' && v !== undefined && v !== null) d[k] = clone(v);
  }
  const n = Number(d.num_joints);
  if (!Number.isInteger(n) || n < 1 || n > MAX_JOINTS) {
    throw new Error(`Lynx arms have 1 to ${MAX_JOINTS} joints (got ${cfg.num_joints})`);
  }
  if (Array.isArray(cfg.joint_types)) {
    // J1 is always inline; joint_types[1..] are J2..JN.
    d.genotype_joints = Array.from({ length: 5 }, (_, i) => (cfg.joint_types[i + 1] === 'inline' ? 1 : 0));
  }
  return d;
}

// ---------------------------------------------------------------------------
// Minimal XML tree for the generated MJCF (well-formed, attributes in double
// quotes, no text content). Enough to run refineVisuals in Node too.
// ---------------------------------------------------------------------------

const TAG_RE = /<(\/?)([A-Za-z_][\w:.-]*)((?:\s+[\w:.-]+\s*=\s*"[^"]*")*)\s*(\/?)>/g;
const ATTR_RE = /([\w:.-]+)\s*=\s*"([^"]*)"/g;

function parseXmlTree(xml) {
  const root = { tag: '#root', attrs: {}, children: [], parent: null };
  let cur = root;
  TAG_RE.lastIndex = 0;
  let m;
  while ((m = TAG_RE.exec(xml))) {
    const [, closing, tag, attrText, selfClosing] = m;
    if (closing) { cur = cur.parent; continue; }
    const attrs = {};
    let a;
    ATTR_RE.lastIndex = 0;
    while ((a = ATTR_RE.exec(attrText))) attrs[a[1]] = a[2];
    const node = { tag, attrs, children: [], parent: cur };
    cur.children.push(node);
    if (!selfClosing) cur = node;
  }
  return root;
}

function serializeXmlTree(node) {
  if (node.tag === '#root') return node.children.map(serializeXmlTree).join('');
  const attrs = Object.entries(node.attrs).map(([k, v]) => ` ${k}="${v}"`).join('');
  if (!node.children.length) return `<${node.tag}${attrs}/>`;
  return `<${node.tag}${attrs}>${node.children.map(serializeXmlTree).join('')}</${node.tag}>`;
}

function* walk(node) {
  for (const c of node.children) { yield c; yield* walk(c); }
}

/**
 * MuJoCode lynx-editor.js refineLynxVisuals for the chain (the base part is
 * already in the template): official shell + cap meshes over every
 * lynxg1_joint* geom (kind from its size, quat fixed for *_fixed parents),
 * physical housing cylinders hidden, tube segments in the lynx_tube material.
 */
function refineVisuals(root) {
  const geoms = [...walk(root)].filter((n) => n.tag === 'geom');
  for (const g of geoms) {
    const name = g.attrs.name || '';
    const parent = g.parent;
    const parentName = parent.attrs.name || '';
    if (name.startsWith('lynxg1_joint')) {
      const [radius, half] = g.attrs.size.split(/\s+/).map(Number);
      const kind = radius > 0.05 ? 'massive' : half > 0.047 ? 'lite' : 'standard';
      let q = (g.attrs.quat || '1 0 0 0').split(/\s+/).map(Number);
      if (parentName.endsWith('_fixed')) q = [-q[2], -q[3], q[0], q[1]];
      for (const part of ['shell', 'cap']) {
        parent.children.push({
          tag: 'geom', parent, children: [],
          attrs: {
            name: 'official_' + name.slice(7) + '_' + part, type: 'mesh', mesh: `lynx_official_${kind}_${part}`,
            pos: g.attrs.pos || '0 0 0', quat: q.join(' '), mass: '0', contype: '0', conaffinity: '0', group: '1',
            material: part === 'cap' ? 'lynx_cap' : 'lynx_metal',
          },
        });
      }
    }
    if (parentName.startsWith('joint') && (g.attrs.contype || '0') === '0' && !name.startsWith('official_')) g.attrs.rgba = '0 0 0 0';
    if (name.startsWith('lynx_tube') && name.endsWith('_visual')) { delete g.attrs.rgba; g.attrs.material = 'lynx_tube'; }
  }
}

/** limited ranges by joint index, as MuJoCode's lynx-lab / lynx-bic manifests write them. */
function applyJointLimits(root) {
  for (const n of walk(root)) {
    const m = n.tag === 'joint' && /^joint(\d+)_joint$/.exec(n.attrs.name || '');
    const lim = m && JOINT_LIMITS_DEG[Number(m[1]) - 1];
    if (!lim) continue;
    n.attrs.range = lim.map((v) => (v * Math.PI / 180).toFixed(6)).join(' ');
    n.attrs.limited = 'true';
  }
}

// ---------------------------------------------------------------------------
// Main MJCF generator
// ---------------------------------------------------------------------------

/** Full MJCF of a morphology on the MorphBench table (mesh files under assets/lynx/). */
export function generateMJCF(cfg) {
  const desc = describeMorphology(cfg);
  const chain = buildLynxChain(desc, MESH_NAME);
  const tree = parseXmlTree(chain.prefix + LYNX_TEMPLATE.ee + chain.suffix);
  const ee = [...walk(tree)].find((n) => n.tag === 'body' && n.attrs.name === 'ee_cylinder');
  ee.attrs.pos = chain.endPosition.join(' ');
  ee.attrs.quat = chain.endQuaternion.join(' ');
  refineVisuals(tree);
  applyJointLimits(tree);
  return LYNX_TEMPLATE.head + serializeXmlTree(tree) + LYNX_TEMPLATE.mid + chain.actuators + LYNX_TEMPLATE.tail;
}

/** Per-joint PD gains / torque limits of the generated position actuators. */
export function getDefaultPDParams(cfg) {
  const { actuators } = buildLynxChain(describeMorphology(cfg), MESH_NAME);
  const kp = [], kd = [], effortLimit = [];
  for (const [, attrs] of actuators.matchAll(/<position ([^>]*)\/>/g)) {
    const a = {};
    for (const [, k, v] of attrs.matchAll(ATTR_RE)) a[k] = v;
    kp.push(Number(a.kp));
    kd.push(Number(a.kv));
    effortLimit.push(Number(a.forcerange.split(/\s+/)[1]));
  }
  return { kp, kd, effort_limit: effortLimit, max_velocity: 2.0, max_acceleration: 10.0 };
}

/**
 * Parse generated MJCF without a DOM into the shape viewer.js MJCFParser.parse
 * returns (bodies / joints / geoms), for the checks in Node.
 */
export function parseMJCFLite(xml) {
  const tree = parseXmlTree(xml);
  const nums = (s) => (s ? s.trim().split(/\s+/).map(Number) : null);
  const world = [...walk(tree)].find((n) => n.tag === 'worldbody');
  const bodies = [], joints = [], geoms = [];
  const visit = (node, bodyName) => {
    for (const c of node.children) {
      if (c.tag === 'geom') geoms.push(geomRecord(c.attrs, bodyName, nums));
      if (c.tag === 'joint') {
        joints.push({ name: c.attrs.name, body: bodyName, type: c.attrs.type || 'hinge', axis: nums(c.attrs.axis) || [0, 0, 1],
          pos: nums(c.attrs.pos), range: nums(c.attrs.range) || [-Math.PI, Math.PI] });
      }
      if (c.tag === 'body') {
        bodies.push({ name: c.attrs.name, parent: bodyName, pos: nums(c.attrs.pos), quat: nums(c.attrs.quat) });
        visit(c, c.attrs.name);
      }
    }
  };
  visit(world, '__worldbody__');
  return { bodies, joints, geoms };
}

/** Geom fields the checks need; viewer.js MJCFParser emits the same ones. */
function geomRecord(a, body, nums) {
  return {
    name: a.name || '', body, type: a.type || 'sphere', size: nums(a.size) || [0.01],
    pos: nums(a.pos) || [0, 0, 0], quat: nums(a.quat), rgba: nums(a.rgba),
    group: parseInt(a.group || '0', 10),
    contype: a.contype !== undefined ? parseInt(a.contype, 10) : 1,
    conaffinity: a.conaffinity !== undefined ? parseInt(a.conaffinity, 10) : 1,
    margin: a.margin !== undefined ? parseFloat(a.margin) : 0,
  };
}

// ---------------------------------------------------------------------------
// Vector / quaternion / matrix math. Quaternions are MuJoCo [w, x, y, z].
// ---------------------------------------------------------------------------

const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const scale = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const len = (a) => Math.sqrt(dot(a, a));

function qMul(a, b) {
  return [
    a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
    a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
    a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
  ];
}
function qNorm(q) { const n = Math.hypot(q[0], q[1], q[2], q[3]) || 1; return [q[0] / n, q[1] / n, q[2] / n, q[3] / n]; }
function qRot(q, v) {
  const r = qMul(qMul(q, [0, v[0], v[1], v[2]]), [q[0], -q[1], -q[2], -q[3]]);
  return [r[1], r[2], r[3]];
}
function qAxisAngle(axis, angle) {
  const n = len(axis) || 1, s = Math.sin(angle / 2);
  return [Math.cos(angle / 2), axis[0] / n * s, axis[1] / n * s, axis[2] / n * s];
}

// ---------------------------------------------------------------------------
// Collision checks: MuJoCo's own rules on the generated collision geoms.
//
//   - pairs: contype/conaffinity bitmasks, no pairs inside one weld (rigid
//     body group), no parent-child weld pairs unless the parent is the world;
//   - contact when the distance is below the larger geom margin;
//   - narrow phase: boolean GJK on the exact convex shapes (cylinders, boxes);
//   - the tube's 98 short interior collision cylinders are merged 7 at a time
//     into chord cylinders (the curves are smooth; the end clamps stay exact).
// Validated against native MuJoCo contacts by tools/parity.py.
// ---------------------------------------------------------------------------

const TUBE_MERGE = 7;
const TUBE_COLLISION_RE = /^lynx_tube(\d+)_seg_(\d+)_collision$/;
const prepCache = new WeakMap();

/** Static per-model data: body tree, welds, collision shapes in body frames. */
function prepare(model) {
  let p = prepCache.get(model);
  if (p) return p;
  const bodyIndex = new Map([['__worldbody__', 0]]);
  const bodies = [{ name: '__worldbody__', parent: -1, pos: [0, 0, 0], quat: [1, 0, 0, 0], joint: -1 }];
  for (const b of model.bodies || []) {
    bodyIndex.set(b.name, bodies.length);
    bodies.push({ name: b.name, parent: bodyIndex.get(b.parent) ?? 0, pos: b.pos || [0, 0, 0], quat: b.quat ? qNorm(b.quat) : [1, 0, 0, 0], joint: -1 });
  }
  (model.joints || []).forEach((j, i) => {
    const bi = bodyIndex.get(j.body);
    if (bi !== undefined && j.type === 'hinge') bodies[bi].joint = i;
  });
  const weld = bodies.map(() => 0);
  for (let i = 1; i < bodies.length; i++) weld[i] = bodies[i].joint >= 0 ? i : weld[bodies[i].parent];
  const parentWeld = (w) => (w === 0 ? 0 : weld[bodies[w].parent]);
  const baseIdx = bodyIndex.get('lynx_base') ?? 0;
  const isArm = bodies.map((b, i) => {
    for (let k = i; k > 0; k = bodies[k].parent) if (k === baseIdx) return i !== baseIdx;
    return false;
  });

  // Collision shapes in their body frame: cylinders as segment (a, b) + radius, boxes as centre/axes/half.
  const shapes = [];
  const tubeRuns = new Map();   // body -> interior tube collision cylinders, in order
  const cylinder = (g) => {
    const q = g.quat ? qNorm(g.quat) : [1, 0, 0, 0];
    const ax = qRot(q, [0, 0, g.size[1]]);
    return { a: sub(g.pos, ax), b: add(g.pos, ax), r: g.size[0] };
  };
  for (const g of model.geoms || []) {
    if (!(g.contype || g.conaffinity)) continue;
    const body = bodyIndex.get(g.body) ?? 0;
    const common = { body, weld: weld[body], arm: isArm[body], contype: g.contype, conaffinity: g.conaffinity, margin: g.margin || 0, name: g.name };
    if (g.type === 'cylinder' || g.type === 'capsule') {
      const tm = TUBE_COLLISION_RE.exec(g.name || '');
      const c = cylinder(g);
      if (tm) {
        (tubeRuns.get(body) || tubeRuns.set(body, []).get(body)).push({ ...common, ...c, seg: Number(tm[2]) });
        continue;
      }
      shapes.push({ ...common, kind: g.type === 'capsule' ? 'cap' : 'cyl', ...c });
    } else if (g.type === 'box') {
      const q = g.quat ? qNorm(g.quat) : [1, 0, 0, 0];
      shapes.push({ ...common, kind: 'box', c: g.pos, ax: [qRot(q, [1, 0, 0]), qRot(q, [0, 1, 0]), qRot(q, [0, 0, 1])], e: g.size.slice(0, 3) });
    } else if (g.type === 'sphere') {
      shapes.push({ ...common, kind: 'cyl', a: g.pos, b: g.pos, r: 0 , sphereR: g.size[0] });
    }
    // planes (floor) and meshes are skipped: the arm cannot reach the floor without
    // first putting a body below the table top, which is flagged separately.
  }
  for (const segs of tubeRuns.values()) {
    segs.sort((x, y) => x.seg - y.seg);
    const last = segs.length - 1;
    for (const s of [segs[0], segs[last]]) shapes.push({ ...s, kind: 'cyl' });
    for (let i = 1; i < last; i += TUBE_MERGE) {
      const j = Math.min(last - 1, i + TUBE_MERGE - 1);
      shapes.push({ ...segs[i], kind: 'cyl', a: segs[i].a, b: segs[j].b, name: `${segs[i].name}..${j}` });
    }
  }
  // Candidate pairs (bitmasks + weld filter) are pose independent.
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
  p = { bodies, bodyIndex, shapes, pairs, isArm };
  prepCache.set(model, p);
  return p;
}

/** World frames of all bodies; hinges rotate about their axis through the joint pos. */
function forwardKinematics(model, prep, jointAngles) {
  const { bodies } = prep;
  const P = new Array(bodies.length), Q = new Array(bodies.length);
  P[0] = [0, 0, 0]; Q[0] = [1, 0, 0, 0];
  for (let i = 1; i < bodies.length; i++) {
    const b = bodies[i], pp = P[b.parent], pq = Q[b.parent];
    let pos = b.pos, quat = b.quat;
    const angle = b.joint >= 0 && jointAngles ? jointAngles[b.joint] || 0 : 0;
    if (angle) {
      const j = model.joints[b.joint];
      const r = qAxisAngle(j.axis || [0, 0, 1], angle);
      const jp = j.pos || [0, 0, 0];
      pos = add(pos, qRot(quat, sub(jp, qRot(r, jp))));
      quat = qMul(quat, r);
    }
    P[i] = add(pp, qRot(pq, pos));
    Q[i] = qMul(pq, quat);
  }
  return { P, Q };
}

/** World-space support-function shapes for the current pose. */
function worldShapes(prep, fk) {
  return prep.shapes.map((s) => {
    const p = fk.P[s.body], q = fk.Q[s.body];
    if (s.kind === 'box') {
      const c = add(p, qRot(q, s.c)), ax = s.ax.map((v) => qRot(q, v));
      return { s, kind: 'box', c, ax, e: s.e, R: len(s.e) };
    }
    const a = add(p, qRot(q, s.a)), b = add(p, qRot(q, s.b));
    const c = scale(add(a, b), 0.5), half = len(sub(b, a)) / 2;
    const u = half > 1e-12 ? scale(sub(b, a), 1 / (2 * half)) : [0, 0, 1];
    if (s.sphereR) return { s, kind: 'sph', c, r: s.sphereR, R: s.sphereR };
    return { s, kind: s.kind, c, u, h: half, r: s.r, R: s.kind === 'cap' ? half + s.r : Math.hypot(half, s.r) };
  });
}

function support(w, d) {
  if (w.kind === 'box') {
    let p = w.c;
    for (let i = 0; i < 3; i++) p = add(p, scale(w.ax[i], dot(d, w.ax[i]) >= 0 ? w.e[i] : -w.e[i]));
    return p;
  }
  if (w.kind === 'sph') return add(w.c, scale(d, w.r / (len(d) || 1)));
  const du = dot(d, w.u);
  let p = add(w.c, scale(w.u, du >= 0 ? w.h : -w.h));
  if (w.kind === 'cap') return add(p, scale(d, w.r / (len(d) || 1)));
  const perp = sub(d, scale(w.u, du)), pl = len(perp);
  if (pl > 1e-12) p = add(p, scale(perp, w.r / pl));
  return p;
}

/** Boolean GJK: do A and B (B inflated by `margin`) overlap? */
function gjkOverlap(A, B, margin) {
  const sup = (d) => {
    const dl = len(d) || 1;
    return sub(add(support(A, d), scale(d, margin / dl)), support(B, scale(d, -1)));
  };
  let d = sub(B.c, A.c);
  if (len(d) < 1e-12) d = [1, 0, 0];
  let simplex = [sup(d)];
  d = scale(simplex[0], -1);
  for (let iter = 0; iter < 64; iter++) {
    if (dot(d, d) < 1e-24) return true;
    const a = sup(d);
    if (dot(a, d) < 0) return false;
    simplex.unshift(a);
    const r = nextSimplex(simplex);
    if (r === true) return true;
    simplex = r.simplex; d = r.d;
  }
  return true; // no separation found within the budget: treat as touching
}

/** GJK simplex update; simplex[0] is the newest point. Returns true if it encloses the origin. */
function nextSimplex(s) {
  const sameDir = (u, v) => dot(u, v) > 0;
  if (s.length === 2) {
    const [a, b] = s, ab = sub(b, a), ao = scale(a, -1);
    if (sameDir(ab, ao)) return { simplex: [a, b], d: cross(cross(ab, ao), ab) };
    return { simplex: [a], d: ao };
  }
  if (s.length === 3) {
    const [a, b, c] = s, ab = sub(b, a), ac = sub(c, a), ao = scale(a, -1), abc = cross(ab, ac);
    if (sameDir(cross(abc, ac), ao)) {
      if (sameDir(ac, ao)) return { simplex: [a, c], d: cross(cross(ac, ao), ac) };
      return nextSimplex([a, b]);
    }
    if (sameDir(cross(ab, abc), ao)) return nextSimplex([a, b]);
    if (sameDir(abc, ao)) return { simplex: [a, b, c], d: abc };
    return { simplex: [a, c, b], d: scale(abc, -1) };
  }
  const [a, b, c, dd] = s, ab = sub(b, a), ac = sub(c, a), ad = sub(dd, a), ao = scale(a, -1);
  const abc = cross(ab, ac), acd = cross(ac, ad), adb = cross(ad, ab);
  if (sameDir(abc, ao)) return nextSimplex([a, b, c]);
  if (sameDir(acd, ao)) return nextSimplex([a, c, dd]);
  if (sameDir(adb, ao)) return nextSimplex([a, dd, b]);
  return true;
}

/**
 * Collision report of a pose: colliding geom pairs (arm-arm and arm-world),
 * arm bodies below the table top, and the lowest point of the arm's
 * collision geoms.
 * @param {object} model         parsed MJCF (viewer.js MJCFParser.parse or parseMJCFLite)
 * @param {number[]} [jointAngles] aligned with model.joints; omitted = rest pose
 */
export function collisionReport(model, jointAngles) {
  const prep = prepare(model);
  const fk = forwardKinematics(model, prep, jointAngles);
  const ws = worldShapes(prep, fk);
  const selfPairs = new Set(), worldPairs = new Set(), geomPairs = [];
  for (const [i, j] of prep.pairs) {
    const A = ws[i], B = ws[j];
    const margin = Math.max(A.s.margin, B.s.margin);
    if (len(sub(A.c, B.c)) > A.R + B.R + margin) continue;
    if (!gjkOverlap(A, B, margin)) continue;
    geomPairs.push([A.s.name, B.s.name]);
    const ba = prep.bodies[A.s.body].name, bb = prep.bodies[B.s.body].name;
    if (A.s.arm && B.s.arm) selfPairs.add([A.s.weld, B.s.weld].sort((x, y) => x - y).join('|'));
    else worldPairs.add(A.s.arm ? `${ba}|${bb}` : `${bb}|${ba}`);
  }
  const below = [];
  let lowest = Infinity;
  prep.bodies.forEach((b, i) => {
    if (!prep.isArm[i]) return;
    if (fk.P[i][2] < TABLE_TOP_Z - 1e-8) below.push(b.name);
  });
  for (const w of ws) if (w.s.arm) lowest = Math.min(lowest, support(w, [0, 0, -1])[2]);
  return { selfPairs: [...selfPairs], worldPairs: [...worldPairs], geomPairs, below, lowest };
}

/**
 * Number of colliding pairs of arm links (rigid groups between two hinges),
 * by the generated collision geoms and MuJoCo's pair filter.
 * @param {object} [opts] { jointAngles }
 */
export function countSelfCollisions(model, opts = {}) {
  return collisionReport(model, opts.jointAngles).selfPairs.length;
}

/**
 * Lowest surface z of the arm's collision geoms (exact, from their support
 * points). Below TABLE_TOP_Z means part of the arm is under the table plane;
 * it only collides if that part is over the table (see poseViolations).
 * @param {object} [opts] { jointAngles }
 */
export function lowestArmZ(model, opts = {}) {
  return collisionReport(model, opts.jointAngles).lowest;
}

/**
 * Number of constraint violations of a pose, MuJoCode's start-state rule:
 * colliding arm-link pairs, +1 if the arm touches the table / base or puts a
 * body below the table top. 0 means "looks clean".
 * @param {number[]} [jointAngles] aligned with model.joints; omitted = rest pose
 */
export function poseViolations(model, jointAngles) {
  const r = collisionReport(model, jointAngles);
  return r.selfPairs.length + (r.worldPairs.length || r.below.length ? 1 : 0);
}
