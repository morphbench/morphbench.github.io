/**
 * lynx-canvas.js: the Lynx arm as a kinematic chain, with an inspector.
 *
 *   palette    module chips (joint inline / orthogonal, link tube / direct);
 *              click to apply, or drag onto the chain
 *   chain      the arm drawn bottom-up as it stands on the table: base,
 *              J1, link, J2, ... JN, end effector. Joints are compact nodes
 *              (disc = inline, diamond = orthogonal; node size = servo
 *              size; a needle shows the rotation). Links are the segments
 *              between them: a direct link is a short coupling, a tube is
 *              drawn as its own centre line (true shape, side view), so a
 *              tube's length and bend show in the chain. Each module keeps
 *              a short label: joints on the right, links on the left.
 *              Structural edits morph the chain (new links grow out of the
 *              joint below, the arm above slides on).
 *   inspector  the selected module's parameters, edited in place: values
 *              scrub (drag sideways) or take typing (click), the dial
 *              turns, catalogue angles / shapes / colours, the tube's
 *              side-view editor, the builder keys it writes. With nothing
 *              selected it shows the arm and the legend.
 *   bar        the arm at a glance (joint count, genotype, build status),
 *              presets, undo / redo, random, reset, export
 *
 * State is a list of joints and links (each with a stable uid, so the
 * chain can animate one module in or out); config() turns it into the
 * builder's own keys (see mjcf-generator.js). Every edit goes through
 * commit(), which records undo history and calls onChange(config). The page
 * builds the model and reports back with setBuildState() (errors, contacts
 * at rest), which the offending modules show (ring + badge; the note in
 * the inspector).
 *
 * Bounds: every value the UI writes is clamped to MuJoCode's Lynx editor
 * bounds (rotation and tube angle -180..180 deg, tube end Y -0.2..0.2 m,
 * Z 0.1..0.36 m, handle 0.01..0.2 m; X is free there and here), and a drag
 * also stops at any value the builder rejects, so the UI cannot put the arm
 * into an error state. Builder errors still show on the module they come
 * from (e.g. a config loaded with an out-of-range rotation).
 */

import {
  MAX_JOINTS, LAB_DESCRIPTION, JOINT_LIMITS_DEG, HARDWARE, jointClass, motorFor, describeMorphology,
} from './mjcf-generator.js';
import { buildLynxChain, lynxTubeStraight } from './lynx-morphology.js';
import { zipStore } from './zip-store.js';

const SVG_NS = 'http://www.w3.org/2000/svg';
const HISTORY_MAX = 100;
const COALESCE_MS = 700;

/** Tube shapes of the MorphBench catalogue (LynxRobotics-v2 lynx2/morph/sampler.py). */
const TUBE_SHAPES = {
  straight: { label: 'Straight', end: [0, 0, 0.2805], theta: 0 },
  bent: { label: 'Bent 45°', end: [0, 0.1, 0.2], theta: 45 },
};
/** Rotation angles the MorphBench catalogues sample from. */
const CATALOGUE_ANGLES = [-180, -120, -90, -60, 0, 60, 90, 120, 180];
/** MuJoCode's Lynx editor bounds for the tube fields (input min / max). */
const TUBE_BOUNDS = { y: [-0.2, 0.2], z: [0.1, 0.36], theta: [-180, 180], dual: [0.01, 0.2] };

/**
 * Tube look cf70-astar (2026-12-05): the shape picks the tube. Straight = the official carbon-fibre tube
 * (70 x 67 mm), bent = the printed A* tube (OD 69.85 mm); both end in the official aluminium clamp. The
 * builder sets the materials (lynx_tube_cf / lynx_tube_print), so there is no tube colour to choose.
 */
const tubeFinish = (t) => (lynxTubeStraight({ l1_end_point_pos: t.end, l1_end_point_theta: t.theta }, 1)
  ? { id: 'cf', label: 'Carbon-fibre tube', title: 'Straight: the official Lynxmotion carbon-fibre tube, 70 x 67 mm (visual r 35 mm, collision r 42 mm)' }
  : { id: 'print', label: 'Printed A* tube', title: 'Bent: the printed A* tube, OD 69.85 mm (visual r 34.9 mm, collision r 41.9 mm)' });

const CLASS_LABEL = { massive: 'Massive', standard: 'Standard', lite: 'Lite' };

// ---------------------------------------------------------------------------
// State <-> builder config
// ---------------------------------------------------------------------------

const clone = (x) => JSON.parse(JSON.stringify(x));
const round = (v, d = 4) => Number(Number(v).toFixed(d));

let UID = 0;
const nextUid = (p) => `${p}${++UID}`;

function link(kind = 'direct', shape = 'straight') {
  const s = TUBE_SHAPES[shape];
  return { kind, end: s.end.slice(), theta: s.theta, dual: 0.05, uid: nextUid('L') };
}

/** Give `next` the module uids of `prev` by position, so loading a preset morphs the chain. */
function inheritUids(next, prev) {
  next.joints.forEach((j, i) => { if (prev.joints[i]) j.uid = prev.joints[i].uid; });
  next.links.forEach((l, i) => { if (prev.links[i]) l.uid = prev.links[i].uid; });
  return next;
}

/** State from builder keys (missing keys from the lab description). */
export function stateFromConfig(cfg) {
  const d = { ...LAB_DESCRIPTION, ...cfg };
  const n = Math.max(1, Math.min(MAX_JOINTS, Number(d.num_joints) || 1));
  const gj = Array.isArray(d.genotype_joints) ? d.genotype_joints
    : Array.from({ length: 5 }, (_, i) => Number(i < Number(d.genotype_joints)));
  const joints = Array.from({ length: n }, (_, i) => ({
    type: i === 0 || gj[i - 1] ? 'inline' : 'orthogonal',
    rot: Number(d.rotation_angles?.[i] ?? 0),
    uid: nextUid('J'),
  }));
  const links = Array.from({ length: n - 1 }, (_, i) => {
    const k = i + 1;
    return {
      kind: d.genotype_tube?.[i] ? 'tube' : 'direct',
      end: (d[`l${k}_end_point_pos`] ?? [0, 0, 0.36]).map(Number),
      theta: Number(d[`l${k}_end_point_theta`] ?? 0),
      dual: Number(d[`l${k}_dual_point_distance`] ?? d.dual_point_distance ?? 0.15),
      uid: nextUid('L'),
    };
  });
  return { joints, links };
}

/**
 * Builder keys for a state. Only what the editor controls; everything else
 * comes from the lab description. One handle distance for all tubes is
 * written as the global dual_point_distance (what LynxRobotics-v2 reads);
 * different ones per tube as l{k}_dual_point_distance (site builder only).
 */
export function configFromState(s) {
  const n = s.joints.length;
  const cfg = {
    num_joints: n,
    genotype_joints: Array.from({ length: 5 }, (_, i) => (i + 1 < n && s.joints[i + 1].type === 'inline' ? 1 : 0)),
    genotype_tube: Array.from({ length: 5 }, (_, i) => (i < n - 1 && s.links[i].kind === 'tube' ? 1 : 0)),
    rotation_angles: Array.from({ length: 6 }, (_, i) => (i < n ? s.joints[i].rot : 0)),
  };
  const tubes = s.links.map((l, i) => ({ l, k: i + 1 })).filter((t) => t.l.kind === 'tube');
  const duals = [...new Set(tubes.map((t) => t.l.dual))];
  for (const { l, k } of tubes) {
    cfg[`l${k}_end_point_pos`] = l.end.slice();
    cfg[`l${k}_end_point_theta`] = l.theta;
    if (duals.length > 1) cfg[`l${k}_dual_point_distance`] = l.dual;
  }
  if (duals.length === 1) cfg.dual_point_distance = duals[0];
  return cfg;
}

// ---------------------------------------------------------------------------
// Presets: the lab arm and MorphBench20 morphologies (LynxRobotics-v2
// morphologies/morphbench20/morph_*.yaml, the keys the editor controls).
// ---------------------------------------------------------------------------

const STRAIGHT = { end: [0, 0, 0.2805], theta: 0 };
const BENT = { end: [0, 0.1, 0.2], theta: 45 };
function preset(n, gj, gt, rot, shapes = {}) {
  const cfg = { num_joints: n, genotype_joints: [...gj, 0, 0, 0, 0, 0].slice(0, 5), genotype_tube: [...gt, 0, 0, 0, 0, 0].slice(0, 5), rotation_angles: rot, dual_point_distance: 0.05 };
  gt.forEach((t, i) => {
    if (!t) return;
    const s = shapes[i + 1] || STRAIGHT;
    cfg[`l${i + 1}_end_point_pos`] = s.end.slice();
    cfg[`l${i + 1}_end_point_theta`] = s.theta;
  });
  return cfg;
}
export const PRESETS = [
  { id: 'lab', label: 'Lab arm', note: 'LynxRobotics-v2 lab_arm.yaml', cfg: {} },
  { id: 'mb20-001', label: 'MorphBench20 #001', note: 'morph_001.yaml', cfg: preset(4, [1, 0, 0], [0, 1, 0], [180, 0, 0, -180]) },
  { id: 'mb20-006', label: 'MorphBench20 #006', note: 'morph_006.yaml', cfg: preset(5, [1, 0, 1, 0], [0, 1, 1, 0], [180, 0, 0, -180, 60], { 3: BENT }) },
  { id: 'mb20-013', label: 'MorphBench20 #013', note: 'morph_013.yaml', cfg: preset(6, [1, 0, 0, 0, 0], [0, 1, 0, 1, 0], [180, 0, 0, -180, 0, 0], { 4: BENT }) },
  { id: 'mb20-020', label: 'MorphBench20 #020', note: 'morph_020.yaml', cfg: preset(6, [1, 1, 1, 0, 0], [0, 1, 1, 0, 0], [180, 0, 0, -180, 60, 180]) },
];

// ---------------------------------------------------------------------------
// Small DOM helpers
// ---------------------------------------------------------------------------

function h(tag, attrs = {}, ...children) {
  const el = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (v === undefined || v === null || v === false) continue;
    if (k === 'class') el.className = v;
    else if (k === 'text') el.textContent = v;
    else if (k.startsWith('on')) el.addEventListener(k.slice(2), v);
    else el.setAttribute(k, v === true ? '' : v);
  }
  for (const c of children.flat(Infinity)) if (c !== null && c !== undefined && c !== false) el.append(c);
  return el;
}
function s(tag, attrs = {}, ...children) {
  const el = document.createElementNS(SVG_NS, tag);
  for (const [k, v] of Object.entries(attrs)) if (v !== undefined && v !== null) el.setAttribute(k, v);
  for (const c of children.flat(Infinity)) if (c) el.append(c);
  return el;
}
const ICONS = {
  undo: 'M9 14 4 9l5-5M4 9h10.5a5.5 5.5 0 0 1 0 11H11',
  redo: 'm15 14 5-5-5-5M20 9H9.5a5.5 5.5 0 0 0 0 11H13',
  random: 'M16 3h5v5M4 20 21 3M21 16v5h-5M15 15l6 6M4 4l5 5',
  reset: 'M3 12a9 9 0 1 0 3-6.7M3 4v5h5',
  export: 'M12 3v12M7 10l5 5 5-5M5 21h14',
  trash: 'M4 7h16M10 11v6M14 11v6M6 7l1 13h10l1-13M9 7V4h6v3',
  plus: 'M12 5v14M5 12h14',
  chevron: 'm6 9 6 6 6-6',
  swap: 'M7 4 3 8l4 4M3 8h13M17 20l4-4-4-4M21 16H8',
  close: 'M6 6l12 12M18 6 6 18',
  minus: 'M5 12h14',
  fit: 'M4 9V5a1 1 0 0 1 1-1h4M15 4h4a1 1 0 0 1 1 1v4M20 15v4a1 1 0 0 1-1 1h-4M9 20H5a1 1 0 0 1-1-1v-4',
};
function icon(name) {
  return s('svg', { viewBox: '0 0 24 24', fill: 'none', stroke: 'currentColor', 'stroke-width': '1.8', 'stroke-linecap': 'round', 'stroke-linejoin': 'round', 'aria-hidden': 'true' }, s('path', { d: ICONS[name] }));
}

/** What the two joint types do, in one line each (palette tooltips, legend, menu). */
export const LINK_TEXT = {
  tube: 'Tube — a printed link that adds length and shape between two joints',
  direct: 'Direct — joints bolted straight together',
};
export const JOINT_TEXT = {
  inline: 'Inline — spins around the arm’s own axis (twist)',
  orthogonal: 'Orthogonal — bends the arm like an elbow (hinge)',
};

/**
 * An elliptical arc from angle a0 to a1 (degrees, screen: 0 = +x, 90 = down) with an arrowhead at a1.
 * Returns { arc, head } path data.
 */
function arcArrow(cx, cy, rx, ry, a0, a1, head) {
  const R = Math.PI / 180, P = (a) => [cx + rx * Math.cos(a * R), cy + ry * Math.sin(a * R)];
  const [x0, y0] = P(a0), [x1, y1] = P(a1);
  const sweep = a1 > a0 ? 1 : 0, large = Math.abs(a1 - a0) > 180 ? 1 : 0;
  const sgn = a1 > a0 ? 1 : -1;
  let dx = -rx * Math.sin(a1 * R) * sgn, dy = ry * Math.cos(a1 * R) * sgn;
  const n = Math.hypot(dx, dy) || 1; dx /= n; dy /= n;
  const tx = x1 + dx * head * 0.3, ty = y1 + dy * head * 0.3;
  const bx = tx - dx * head, by = ty - dy * head, px = -dy * head * 0.58, py = dx * head * 0.58;
  const f = (v) => v.toFixed(2);
  return {
    arc: `M${f(x0)} ${f(y0)}A${f(rx)} ${f(ry)} 0 ${large} ${sweep} ${f(x1)} ${f(y1)}`,
    head: `M${f(tx)} ${f(ty)}L${f(bx + px)} ${f(by + py)}L${f(bx - px)} ${f(by - py)}Z`,
  };
}

/**
 * The motion icon of a joint type (24-unit grid, one line weight):
 *   inline      a link rod with an arrow wrapped around its own long axis (twist / roll)
 *   orthogonal  two links on a hinge (axis into the screen) and an arrow sweeping the bend (elbow)
 */
function motionIcon(type, px = 24) {
  const svg = s('svg', { class: `mi mi-${type}`, width: px, height: px, viewBox: '0 0 24 24', 'aria-hidden': 'true' });
  if (type === 'inline') {
    const back = arcArrow(12, 12.2, 8, 3, 0, -180, 0);
    const front = arcArrow(12, 12.2, 8, 3, 180, 32, 4.6);
    svg.append(
      s('path', { class: 'mi-arrow mi-back', d: back.arc }),
      s('line', { class: 'mi-occl', x1: 12, y1: 3, x2: 12, y2: 21 }),
      s('line', { class: 'mi-link', x1: 12, y1: 3.2, x2: 12, y2: 20.8 }),
      s('path', { class: 'mi-arrow', d: front.arc }),
      s('path', { class: 'mi-head', d: front.head }));
  } else {
    const hx = 8, hy = 14, a = -30;   // the upper link leans 60 deg from straight up
    const R = Math.PI / 180, ux = Math.cos(a * R), uy = Math.sin(a * R);
    const bend = arcArrow(hx, hy, 9.5, 9.5, -92, -46, 4.8);
    svg.append(
      s('path', { class: 'mi-arrow', d: bend.arc }),
      s('path', { class: 'mi-head', d: bend.head }),
      s('line', { class: 'mi-link', x1: hx, y1: 21.5, x2: hx, y2: hy + 2.8 }),
      s('line', { class: 'mi-link', x1: hx + ux * 3.4, y1: hy + uy * 3.4, x2: hx + ux * 13.5, y2: hy + uy * 13.5 }),
      s('circle', { class: 'mi-hinge', cx: hx, cy: hy, r: 2.9 }),
      s('circle', { class: 'mi-dot', cx: hx, cy: hy, r: 1 }));
  }
  return svg;
}

/** "Spins around the arm's own axis (twist)" */
const typeSentence = (type) => { const t = JOINT_TEXT[type].split(' — ')[1]; return t[0].toUpperCase() + t.slice(1); };

/** Node width of a joint symbol: an inline joint is a capsule along the link, a hinge a circle. */
const symbolW = (type, size) => (type === 'inline' ? Math.round(size * 0.72) : size);

/**
 * The joint's symbol on the chain (kinematic-diagram style, sized by servo):
 *   inline      a capsule along the link, its axis drawn down the middle, a roll arrow around it
 *   orthogonal  a hinge circle with the axis into the screen (circled dot), a bend arc
 */
function jointSymbol(type, size) {
  const w = symbolW(type, size), h = size;
  const svg = s('svg', { class: `js js-${type}`, width: w, height: h, viewBox: `0 0 ${w} ${h}`, 'aria-hidden': 'true' });
  if (type === 'inline') {
    const rx = w / 2 - 3, ry = Math.max(2, h * 0.1), head = Math.max(3.4, w * 0.17), cy = h * 0.54;
    const back = arcArrow(w / 2, cy, rx, ry, 0, -180, 0), front = arcArrow(w / 2, cy, rx, ry, 180, 34, head);
    svg.append(
      s('rect', { class: 'js-body', x: 1, y: 1, width: w - 2, height: h - 2, rx: (w - 2) / 2 }),
      s('line', { class: 'js-axis', x1: w / 2, y1: 3.5, x2: w / 2, y2: h - 3.5 }),
      s('path', { class: 'js-arrow js-back', d: back.arc }),
      s('path', { class: 'js-arrow', d: front.arc }),
      s('path', { class: 'js-head', d: front.head }));
  } else {
    const c = size / 2, r = size * 0.31, head = Math.max(3.4, size * 0.15);
    const bend = arcArrow(c, c, r, r, -90, -18, head);
    svg.append(
      s('circle', { class: 'js-body', cx: c, cy: c, r: c - 1.2 }),
      s('path', { class: 'js-arrow', d: bend.arc }),
      s('path', { class: 'js-head', d: bend.head }),
      s('circle', { class: 'js-ring', cx: c, cy: c, r: Math.max(2.6, size * 0.13) }),
      s('circle', { class: 'js-dot', cx: c, cy: c, r: Math.max(1.1, size * 0.05) }));
  }
  return svg;
}

/** Points of a tube's centre line (cubic Bezier as the builder makes it), local frame. */
function tubeCurve(l, count = 24) {
  const d = Math.max(1e-6, l.dual), mount = LAB_DESCRIPTION.clamp_length ?? 0.045, th = (l.theta * Math.PI) / 180;
  const t = [0, Math.sin(th), Math.cos(th)];
  const p0 = [0, 0, 0], p1 = [0, 0, d], p3 = [l.end[0] - t[0] * mount, l.end[1] - t[1] * mount, l.end[2] - mount - t[2] * mount];
  const p2 = [p3[0] - t[0] * d, p3[1] - t[1] * d, p3[2] - t[2] * d];
  const pts = [];
  for (let k = 0; k <= count; k++) {
    const u = k / count, v = 1 - u, b = [v * v * v, 3 * u * v * v, 3 * u * u * v, u * u * u];
    pts.push([0, 1, 2].map((ax) => b[0] * p0[ax] + b[1] * p1[ax] + b[2] * p2[ax] + b[3] * p3[ax]));
  }
  pts.push(l.end.slice());
  return pts;
}


// ---------------------------------------------------------------------------
// Bounds, geometry
// ---------------------------------------------------------------------------

const ROT_BOUNDS = [-180, 180];
const BOUNDS = { x: null, y: TUBE_BOUNDS.y, z: TUBE_BOUNDS.z, theta: TUBE_BOUNDS.theta, dual: TUBE_BOUNDS.dual, rot: ROT_BOUNDS };
const MOUNT = LAB_DESCRIPTION.clamp_length ?? 0.045;
const clampTo = (v, b) => (b ? Math.min(b[1], Math.max(b[0], v)) : v);
const snapTo = (v, step) => Math.round(v / step) * step;

/** The builder's Bezier control points of a tube (tube frame). */
function tubeFrame(l) {
  const th = (l.theta * Math.PI) / 180, t = [0, Math.sin(th), Math.cos(th)], d = Math.max(1e-6, l.dual);
  const p3 = [l.end[0] - t[0] * MOUNT, l.end[1] - t[1] * MOUNT, l.end[2] - MOUNT - t[2] * MOUNT];
  return { t, d, p0: [0, 0, 0], p1: [0, 0, d], p2: [p3[0] - t[0] * d, p3[1] - t[1] * d, p3[2] - t[2] * d], p3 };
}

// Chain geometry (px). Tubes are drawn at true shape on one scale; the rest is schematic.
const NODE = { massive: 44, standard: 36, lite: 29 };   // joint node size by servo size
const TUBE_SCALE = 300;      // px per metre of tube
const DIRECT_H = 3;          // a direct link: nothing between the two joints but a hairline seam
const GAP_H = 44;            // the room a dragged joint opens in the chain
const WRIST_H = 26;          // last joint -> end effector
const BASE_W = 84, BASE_H = 17, EE_W = 30, EE_H = 58;
// Level of detail (as Robo Canvas): Simple shows the bare arm, Detail adds each module's tag.
// Zooming past LOD_OUT switches to Detail, back under LOD_IN to Simple (hysteresis: no flicker);
// after the toggle picked a level, a zoom gesture must also move ~12% away from where it was set.
const LOD_IN = 1.25, LOD_OUT = 1.38;
const SIMPLE_MAX_K = 1.2, DETAIL_FIT_K = 1.15;
/** Tags keep their natural size on screen when zoomed in past DETAIL_FIT_K (the arm keeps growing). */
const tagScale = (k) => Math.round(Math.min(1, DETAIL_FIT_K / k) * 50) / 50;
const MIN_LINK = 12;
const LAT_MAX = 110;         // the most the drawing may wander sideways before it is compressed
const SAMPLES = 24;          // points per link (tube and direct alike, so they morph into each other)
const MORPH_MS = 440;

// ---------------------------------------------------------------------------
// The canvas
// ---------------------------------------------------------------------------

export class LynxCanvas {
  /**
   * @param {object} els  { bar, pane } containers
   * @param {object} opts { onChange(cfg), onRandom(), mjcf(cfg) }
   */
  constructor(els, opts = {}) {
    this.bar = els.bar;
    this.pane = els.pane;
    this.opts = opts;
    this.state = stateFromConfig(PRESETS[0].cfg);
    this.source = PRESETS[0].label;
    this.edited = false;
    this.selected = null;          // 'base' | 'ee' | 'j3' | 'l2'
    this.shareHandle = true;       // one handle length for every tube (dual_point_distance)
    this.build = { status: 'pending' };
    this.past = [];
    this.future = [];
    this.rows = new Map();         // uid -> { el, glyph, update, sig }
    this._paths = new Map();       // uid -> svg group of a link
    this._status = new Map();      // id -> { cls, msg }
    this._animNext = false;
    this._lastCommit = { key: null, t: 0 };
    this._reduced = window.matchMedia('(prefers-reduced-motion: reduce)');

    this._buildBar();
    this._buildPane();
    this._bindKeys();
    this.render();
    this._ro = new ResizeObserver(() => this._layout(false));
    this._ro.observe(this.stageWrap);
    this._reduced.addEventListener?.('change', () => this._layout(false));
  }

  // ------------------------------------------------------------- public API

  config() { return configFromState(this.state); }

  /** The page's build result: { status: 'ok'|'error'|'pending', ms, error: {kind,index,message}, collisions: {pairs, below} } */
  setBuildState(b) {
    this.build = b;
    this._renderStatus();
    this._renderChainStatus();
  }

  loadPreset(id) {
    const p = PRESETS.find((x) => x.id === id);
    if (!p) return;
    this.commit(() => { this.state = inheritUids(stateFromConfig(p.cfg), this.state); }, { source: p.label, select: null });
  }

  loadConfig(cfg, source) {
    this.commit(() => { this.state = inheritUids(stateFromConfig(cfg), this.state); }, { source, select: null });
  }

  undo() {
    if (!this.past.length) return;
    this.future.push(this._snapshot());
    this._restore(this.past.pop());
  }

  redo() {
    if (!this.future.length) return;
    this.past.push(this._snapshot());
    this._restore(this.future.pop());
  }

  // --------------------------------------------------------------- editing

  _snapshot() { return { state: clone(this.state), source: this.source, edited: this.edited, selected: this.selected }; }

  _restore(snap) {
    this.state = snap.state;
    this.source = snap.source;
    this.edited = snap.edited;
    this.selected = snap.selected;
    this._lastCommit = { key: null, t: 0 };
    this._animNext = true;
    this.render();
    this._emit();
  }

  /**
   * Apply an edit. `key` coalesces rapid edits of one field (typing, keys)
   * into one undo step; `sticky` coalesces a whole gesture (one drag = one
   * undo step) however long it takes.
   */
  commit(fn, { key = null, sticky = false, source = null, select } = {}) {
    const now = performance.now();
    const coalesce = key && this._lastCommit.key === key && (sticky || now - this._lastCommit.t < COALESCE_MS);
    if (!coalesce) {
      this.past.push(this._snapshot());
      if (this.past.length > HISTORY_MAX) this.past.shift();
    }
    this.future = [];
    this._lastCommit = { key, t: now };
    fn();
    if (source) { this.source = source; this.edited = false; } else this.edited = true;
    if (select !== undefined) this.selected = select;
    this._animNext = !(key && key.startsWith('g:'));   // a drag follows the pointer; anything else morphs
    this.render();
    this._emit();
  }

  _emit() {
    this.build = { status: 'pending' };
    this._renderStatus();
    if (this.opts.onChange) this.opts.onChange(this.config());
  }

  /** Would the builder accept this state? (Fast: the chain only.) */
  _builds(state) {
    try { buildLynxChain(describeMorphology(configFromState(state))); return true; } catch (e) { return false; }
  }

  /**
   * Edit through a candidate state: applied only if the builder accepts it.
   * Returns false (and changes nothing) otherwise.
   */
  _tryEdit(mutate, opts) {
    const cand = clone(this.state);
    mutate(cand);
    if (!this._builds(cand)) return false;
    this.commit(() => { this.state = cand; }, opts);
    return true;
  }

  get n() { return this.state.joints.length; }

  /** Insert a joint so it becomes joint `pos` (1-based); the link below it keeps its shape, the new link above is direct. */
  insertJoint(type, pos) {
    if (this.n >= MAX_JOINTS) return;
    pos = Math.max(2, Math.min(this.n + 1, pos));
    this.commit(() => {
      this.state.joints.splice(pos - 1, 0, { type, rot: 0, uid: nextUid('J') });
      if (pos === this.n) this.state.links.push(link('direct'));
      else this.state.links.splice(pos - 1, 0, link('direct'));
    }, { select: `j${pos}` });
  }

  deleteJoint(j) {
    if (j < 2 || j > this.n) return;
    this.commit(() => {
      const last = j === this.n;
      this.state.joints.splice(j - 1, 1);
      this.state.links.splice(last ? j - 2 : j - 1, 1);
    }, { select: `j${Math.min(j, this.n - 1)}` });
  }

  setJointType(j, type) {
    const jt = this.state.joints[j - 1];
    if (!jt || j === 1 || jt.type === type) return;
    this.commit(() => { this.state.joints[j - 1].type = type; }, { select: `j${j}` });
  }

  setLinkKind(k, kind, { keepSelection = false } = {}) {
    const l = this.state.links[k - 1];
    if (!l || l.kind === kind) return;
    this.commit(() => { this.state.links[k - 1].kind = kind; }, keepSelection ? {} : { select: `l${k}` });
  }

  /** Rotation of joint j, clamped to ±180° (the builder's and MuJoCode's range). */
  setRotation(j, v, key) {
    const c = clampTo(round(v, 3), ROT_BOUNDS);
    return this._tryEdit((st) => { st.joints[j - 1].rot = c; }, { key, sticky: key && key.startsWith('g:') }) ? c : null;
  }

  /** A tube field (x, y, z, theta, dual), clamped to MuJoCode's editor bounds. */
  setTubeField(k, field, v, key) {
    const c = clampTo(round(v, 6), BOUNDS[field]);
    const ok = this._tryEdit((st) => {
      const l = st.links[k - 1];
      if (field === 'theta') l.theta = c;
      else if (field === 'dual') {
        if (this.shareHandle) st.links.forEach((x) => { x.dual = c; });
        else l.dual = c;
      } else l.end['xyz'.indexOf(field)] = c;
    }, { key, sticky: key && key.startsWith('g:') });
    return ok ? c : null;
  }

  // --------------------------------------------------------------- the bar

  _buildBar() {
    const b = this.bar;
    b.replaceChildren();
    this.idEl = h('div', { class: 'arm-id' });
    this.statusEl = h('div', { class: 'build-status', role: 'status', 'aria-live': 'polite' });
    this.presetSel = h('select', { class: 'bar-select', 'aria-label': 'Load a preset morphology', onchange: (e) => { if (e.target.value) this.loadPreset(e.target.value); e.target.value = ''; } },
      h('option', { value: '', text: 'Presets' }),
      PRESETS.map((p) => h('option', { value: p.id, text: `${p.label} (${stateFromConfig(p.cfg).joints.length}J)` })));
    this.undoBtn = h('button', { type: 'button', class: 'bar-icon', title: 'Undo (Ctrl+Z)', 'aria-label': 'Undo', onclick: () => this.undo() }, icon('undo'));
    this.redoBtn = h('button', { type: 'button', class: 'bar-icon', title: 'Redo (Ctrl+Shift+Z)', 'aria-label': 'Redo', onclick: () => this.redo() }, icon('redo'));
    const random = h('button', { type: 'button', class: 'bar-btn', 'aria-label': 'Random arm', title: 'Random catalogue-style morphology, clean at rest (M)', onclick: () => this.opts.onRandom && this.opts.onRandom() }, icon('random'), h('span', { text: 'Random' }));
    const reset = h('button', { type: 'button', class: 'bar-btn', 'aria-label': 'Reset to the lab arm', title: 'Back to the lab arm', onclick: () => this.loadPreset('lab') }, icon('reset'), h('span', { text: 'Reset' }));
    this.exportMenu = h('div', { class: 'export-menu', role: 'menu', hidden: true },
      h('button', { type: 'button', role: 'menuitem', onclick: () => this._export('yaml') }, h('span', { text: 'Config' }), h('code', { text: '.yaml' })),
      h('button', { type: 'button', role: 'menuitem', onclick: () => this._export('json') }, h('span', { text: 'Config' }), h('code', { text: '.json' })),
      h('button', { type: 'button', role: 'menuitem', onclick: () => this._export('mjcf') }, h('span', { text: 'MuJoCo model' }), h('code', { text: '.xml' })),
      h('button', { type: 'button', role: 'menuitem', title: 'The model with every mesh it references (assets/lynx/*.stl) and the mesh notices', onclick: () => this._export('zip') }, h('span', { text: 'Model + meshes' }), h('code', { text: '.zip' })));
    this.exportBtn = h('button', { type: 'button', class: 'bar-btn bar-primary', 'aria-haspopup': 'menu', 'aria-expanded': 'false', onclick: (e) => { e.stopPropagation(); this._toggleExport(); } }, icon('export'), h('span', { text: 'Export' }));
    document.addEventListener('click', (e) => { if (!this.exportMenu.hidden && !this.exportMenu.contains(e.target)) this._toggleExport(false); });
    b.append(
      h('div', { class: 'bar-left' }, this.idEl, this.statusEl),
      h('div', { class: 'bar-actions' }, this.presetSel, h('span', { class: 'bar-group' }, this.undoBtn, this.redoBtn), random, reset,
        h('span', { class: 'export-wrap' }, this.exportBtn, this.exportMenu)),
    );
  }

  _toggleExport(open = this.exportMenu.hidden) {
    this.exportMenu.hidden = !open;
    this.exportBtn.setAttribute('aria-expanded', String(open));
    if (open) this.exportMenu.querySelector('button').focus();
  }

  _export(kind) {
    this._toggleExport(false);
    const cfg = this.config();
    const base = `lynx_${this.n}J`;
    if (kind === 'mjcf' || kind === 'zip') {
      const xml = this.opts.mjcf ? this.opts.mjcf(cfg) : null;
      if (!xml) return;
      const text = `<!-- Lynx ${this.n}-joint arm from the MorphBench site editor. Hardware ${HARDWARE.profile} (${HARDWARE.repository} ${HARDWARE.commit}), with the magnetic breakaway push stick (rigid in simulation). Meshes: assets/lynx/*.stl next to this file (see assets/lynx/NOTICE.txt). Actuators: the builder's position servos; the measured servo response is not part of this file. -->\n${xml}`;
      if (kind === 'mjcf') { download(`${base}.xml`, text, 'application/xml'); return; }
      // Model + meshes: every file the XML references (assets/lynx/*.stl) and the mesh notices, next to it.
      const files = [...new Set([...xml.matchAll(/\sfile="([^"]+)"/g)].map((m) => m[1]))].concat(['assets/lynx/NOTICE.txt', 'assets/lynx/LICENSE-Apache-2.0.txt']);
      Promise.all(files.map((f) => fetch(f).then((r) => { if (!r.ok) throw new Error(`${f}: HTTP ${r.status}`); return r.arrayBuffer(); })
        .then((b) => ({ name: `${base}/${f}`, data: new Uint8Array(b) }))))
        .then((meshes) => download(`${base}.zip`, zipStore([{ name: `${base}/${base}.xml`, data: text }, ...meshes]), 'application/zip'))
        .catch((err) => this._hint('export', `Export failed: ${err.message}`));
    } else if (kind === 'json') download(`${base}.json`, JSON.stringify(cfg, null, 2) + '\n', 'application/json');
    else download(`${base}.yaml`, toYaml(cfg), 'text/yaml');
  }

  _renderBar() {
    const st = this.state, n = this.n;
    const barSig = JSON.stringify([st.joints.map((j) => j.type), st.links.map((l) => l.kind), this.source, this.edited, this.past.length > 0, this.future.length > 0]);
    if (barSig === this._barSig) return;
    this._barSig = barSig;
    const gj = st.joints.slice(1).map((j) => (j.type === 'inline' ? '1' : '0')).join('');
    const gt = st.links.map((l) => (l.kind === 'tube' ? '1' : '0')).join('');
    const tubes = st.links.filter((l) => l.kind === 'tube').length;
    this.idEl.replaceChildren(
      h('span', { class: 'arm-count', title: `${n} joints` }, h('b', { text: String(n) }), h('span', { text: 'J' })),
      h('span', { class: 'arm-text' },
        h('span', { class: 'arm-source', text: this.edited ? `${this.source}, edited` : this.source }),
        h('span', { class: 'arm-geno' },
          h('span', { class: 'geno', title: 'Joint types from J2 up: 1 = inline (twist), 0 = orthogonal (hinge). J1 is always inline.' }, h('i', { text: 'joints' }), h('code', { text: gj || '–' })),
          h('span', { class: 'geno', title: 'Links from J1 up: 1 = a tube between the two joints, 0 = joints bolted straight together.' }, h('i', { text: 'tubes' }), h('code', { text: gt || '–' })),
          h('span', { class: 'geno geno-plain', text: `${tubes} tube${tubes === 1 ? '' : 's'}` }))));
    this.undoBtn.disabled = !this.past.length;
    this.redoBtn.disabled = !this.future.length;
  }

  _renderStatus() {
    const b = this.build;
    let cls = 'is-pending', text = 'Building…', title = '';
    if (b.status === 'error') {
      cls = 'is-error';
      text = b.error.kind === 'joint' ? `Build error at J${b.error.index}` : b.error.kind === 'link' ? `Build error at link ${b.error.index}` : 'Build error';
      title = b.error.message;
    } else if (b.status === 'ok') {
      const c = b.collisions || { pairs: [], below: [] };
      const problems = c.pairs.length + (c.below.length ? 1 : 0);
      if (problems) {
        cls = 'is-warn';
        text = `${problems} contact${problems === 1 ? '' : 's'} at rest`;
        title = this._contactSentences().join('\n');
      } else {
        cls = 'is-ok';
        text = 'Clean at rest';
        title = `Built in ${Math.round(b.ms)} ms; no contacts at the zero pose`;
      }
    }
    this.statusEl.className = `build-status ${cls}`;
    this.statusEl.title = title;
    this.statusEl.replaceChildren(h('span', { class: 'bs-dot', 'aria-hidden': 'true' }), h('span', { text }));
  }

  // -------------------------------------------------------------- the pane

  _buildPane() {
    const p = this.pane;
    p.replaceChildren();
    this.chips = {};
    const chip = (id, label, title, glyph, kind) => {
      const el = h('button', { type: 'button', class: `chip chip-${id} chip-fam-${kind}`, 'data-kind': kind, 'data-module': id, 'aria-label': `${label} ${kind}` },
        h('span', { class: 'chip-glyph' }, glyph), h('span', { class: 'chip-label', text: label }));
      el.dataset.tip = title;
      this._bindChip(el, id, kind);
      this.chips[id] = el;
      return el;
    };
    this.paletteNote = h('p', { class: 'palette-note' });
    this.palette = h('div', { class: 'palette', role: 'toolbar', 'aria-label': 'Modules' },
      h('span', { class: 'palette-group' },
        h('span', { class: 'palette-title', text: 'Joints' }),
        chip('inline', 'Inline', JOINT_TEXT.inline, motionIcon('inline', 20), 'joint'),
        chip('orthogonal', 'Orthogonal', JOINT_TEXT.orthogonal, motionIcon('orthogonal', 20), 'joint')),
      h('span', { class: 'palette-sep', 'aria-hidden': 'true' }),
      h('span', { class: 'palette-group' },
        h('span', { class: 'palette-title', text: 'Links' }),
        chip('tube', 'Tube', LINK_TEXT.tube, linkGlyph('tube'), 'link'),
        chip('direct', 'Direct', LINK_TEXT.direct, linkGlyph('direct'), 'link')),
      this.paletteNote);

    // The diagram: one world layer, panned and zoomed as a whole.
    this.svg = s('svg', { class: 'chain-svg', width: 1, height: 1, 'aria-hidden': 'true' });
    this.ground = s('g', { class: 'ground' });
    this.linkLayer = s('g', {});
    this.leaders = s('path', { class: 'leaders' });           // joints: solid
    this.dimLeaders = s('path', { class: 'leaders-dim' });    // tubes: dimension style, dashed with end ticks
    this.dimTicks = s('path', { class: 'leaders-tick' });
    this.dropLayer = s('g', { class: 'drop-layer' });
    this.svg.append(this.ground, this.leaders, this.dimLeaders, this.dimTicks, this.linkLayer);
    this.modsEl = h('div', { class: 'mods' });
    this.dropSvg = s('svg', { class: 'chain-svg drop-svg', width: 1, height: 1, 'aria-hidden': 'true' });   // drop targets, over the modules
    this.stage = h('div', { class: 'world' }, this.svg, this.modsEl, this.dropSvg);
    this.stageWrap = h('div', { class: 'viewport', role: 'group', 'aria-label': 'The arm as a kinematic chain, base at the bottom. Drag empty space to pan; Ctrl + scroll or pinch to zoom.' }, this.stage);

    this.zoomLabel = h('span', { class: 'zoom-val', 'aria-live': 'off' });
    const zbtn = (name, label, fn, cls = '') => h('button', { type: 'button', class: `zoom-btn ${cls}`, title: label, 'aria-label': label, onclick: fn }, icon(name));
    this.fitBtn = h('button', { type: 'button', class: 'zoom-btn zoom-fit', title: 'Fit the arm in view (F)', 'aria-label': 'Fit the arm in view', onclick: () => this.fitView(true) }, icon('fit'), this.zoomLabel);
    this.zoomCtl = h('div', { class: 'zoom-ctl', role: 'group', 'aria-label': 'Zoom' },
      zbtn('minus', 'Zoom out', () => this._zoomBy(1 / 1.25)), this.fitBtn, zbtn('plus', 'Zoom in', () => this._zoomBy(1.25)));

    this.lodBtns = {};
    this.lodCtl = h('div', { class: 'lod-ctl', role: 'radiogroup', 'aria-label': 'Level of detail' },
      [['simple', 'Simple', 'The bare arm: joints and links'], ['detail', 'Detail', 'Every module with its quick controls']].map(([id, label, title]) => {
        const b = h('button', { type: 'button', role: 'radio', title: `${title} (zoom in or out also switches)`, onclick: () => this.setLod(id, { refit: true }) }, h('span', { text: label }));
        this.lodBtns[id] = b;
        return b;
      }));
    this.sheet = h('aside', { class: 'sheet', role: 'dialog', 'aria-label': 'Module settings', hidden: true });
    // Mid-drag (editor handle, dial, scrubbed value) the panel must not scroll.
    this.sheet.addEventListener('wheel', (e) => { if (this.sheet.querySelector('.pv-svg.is-dragging, .dial.is-active, .val.is-scrubbing')) e.preventDefault(); }, { passive: false });
    this.sheet.addEventListener('pointerup', () => { if (this.autoFit) setTimeout(() => this.fitView(true), 0); });
    // A small legend: what the two joint types do (collapsible; remembered per viewer).
    let open = true;
    try { const v = localStorage.getItem('morphbench.legend'); if (v) open = v === 'open'; else open = !window.matchMedia('(max-width: 700px)').matches; } catch (e) { /* no storage: default */ }
    const legendBtn = h('button', { type: 'button', class: 'legend-toggle', 'aria-expanded': String(open), title: 'What the joint symbols mean',
      onclick: () => {
        const o = this.legend.classList.toggle('is-open');
        legendBtn.setAttribute('aria-expanded', String(o));
        try { localStorage.setItem('morphbench.legend', o ? 'open' : 'closed'); } catch (e) { /* ignore */ }
        if (this.autoFit) this.fitView(true);
      } }, h('span', { text: 'Joint types' }), icon('chevron'));
    const row = (t) => h('div', { class: 'legend-row' },
      h('span', { class: 'legend-icons' }, motionIcon(t, 20), h('span', { class: `node node-${t}` }, jointSymbol(t, 20))),
      h('span', {}, h('b', { text: t === 'inline' ? 'Inline' : 'Orthogonal' }), h('span', { text: ` ${JOINT_TEXT[t].split(' — ')[1]}` })));
    this.legend = h('div', { class: `legend${open ? ' is-open' : ''}`, role: 'note', 'aria-label': 'Joint types' }, legendBtn,
      h('div', { class: 'legend-body' }, row('inline'), row('orthogonal'),
        h('div', { class: 'legend-row legend-link' }, h('span', { class: 'legend-icons' }, h('span', { class: 'legend-tube' }, linkGlyph('tube', 18))),
          h('span', {}, h('b', { text: 'Tube' }), h('span', { text: ` ${LINK_TEXT.tube.split(' — ')[1]}` }))),
        h('p', { class: 'legend-foot', text: 'Joints with nothing between them are bolted straight together. Symbol size = servo size.' })));
    p.append(this.stageWrap, this.palette, h('div', { class: 'view-ctl' }, this.lodCtl, this.zoomCtl), this.legend, this.sheet);
    this.lod = 'simple';
    this._applyLod();

    this.view = { tx: 0, ty: 0, k: 1 };
    this.autoFit = true;          // the view follows the arm until you pan or zoom
    this._bindViewport();
    // A click outside the menu (and outside the arm) closes it.
    document.addEventListener('pointerdown', (e) => {
      if (!this.selected) return;
      const t = e.target;
      if (!(t instanceof Element) || !t.isConnected) return;
      if (this.pane.contains(t) || this.bar.contains(t)) return;   // the viewport handles its own empty clicks
      this.select(null);
    });
  }

  render() {
    this._renderBar();
    this._renderStatus();
    this._renderPalette();
    this._renderChain();
  }

  _renderPalette() {
    const full = this.n >= MAX_JOINTS;
    const sel = this._sel();
    const linkSel = sel && sel.kind === 'link';
    for (const id of ['inline', 'orthogonal']) {
      this.chips[id].disabled = full;
      this.chips[id].title = full ? `${MAX_JOINTS} joints is the builder's maximum` : `${this.chips[id].dataset.tip}. Drag it onto the arm, or click to add one ${sel && (sel.kind === 'joint' || sel.kind === 'link') ? 'above the selection' : 'on top'}`;
    }
    for (const id of ['tube', 'direct']) {
      this.chips[id].classList.toggle('is-armed', !!linkSel);
      this.chips[id].title = `${this.chips[id].dataset.tip}. ${id === 'tube' ? 'Drag it between two joints' : 'Drag it onto a tube'}, or select a joint and click`;
    }
    this.paletteNote.textContent = full ? `${MAX_JOINTS}/${MAX_JOINTS} joints` : '';
    this.paletteNote.title = full ? 'The builder takes 1 to 6 joints; delete one to add another.' : '';
  }

  // ------------------------------------------------------------- the chain

  /** Chain items, bottom to top. 'add' is the wrist (last joint to end effector), where a new joint goes. */
  _items() {
    const items = [{ id: 'base', kind: 'base', uid: 'base' }];
    this.state.joints.forEach((jt, i) => {
      items.push({ id: `j${i + 1}`, kind: 'joint', index: i + 1, uid: jt.uid });
      if (i < this.n - 1) items.push({ id: `l${i + 1}`, kind: 'link', index: i + 1, uid: this.state.links[i].uid });
    });
    items.push({ id: 'add', kind: 'add', uid: 'add' });
    items.push({ id: 'ee', kind: 'ee', uid: 'ee' });
    return items;
  }

  /** What makes a module's DOM (values update in place, everything else rebuilds it). */
  _sig(it) {
    if (it.kind === 'joint') return `j|${this.state.joints[it.index - 1].type}|${jointClass(it.index, this.n)}|${it.index}`;
    if (it.kind === 'link') return `l|${this.state.links[it.index - 1].kind}|${it.index}`;
    if (it.kind === 'add') return `add|${this.n >= MAX_JOINTS}`;
    if (it.kind === 'ee') return `ee|${this.n}`;
    return it.kind;
  }

  _renderChain() {
    const items = this._items();
    const used = new Set();
    for (const it of items) {
      const sig = this._sig(it);
      let mod = this.rows.get(it.uid);
      if (!mod || mod.sig !== sig) {
        const fresh = this._mod(it);
        fresh.sig = sig;
        if (mod) {
          for (const part of ['glyph', 'tag', 'hit']) if (fresh[part] && mod[part]) fresh[part].style.transform = mod[part].style.transform;
          const focused = mod.el.contains(document.activeElement);
          mod.el.replaceWith(fresh.el);
          if (focused && fresh.tag) fresh.tag.focus({ preventScroll: true });
        } else {
          fresh.el.classList.add('is-new');
          this.modsEl.append(fresh.el);
        }
        mod = fresh;
        this.rows.set(it.uid, mod);
      }
      mod.el.dataset.id = it.id;
      mod.el._item = it;
      mod.item = it;
      mod.update();
      used.add(it.uid);
    }
    for (const [uid, mod] of this.rows) {
      if (used.has(uid)) continue;
      this.rows.delete(uid);
      mod.el.removeAttribute('data-drop');
      mod.el.classList.add('is-leaving');
      setTimeout(() => mod.el.remove(), 220);
    }
    this._items_ = items;
    if (this.selected && !items.some((it) => it.id === this.selected)) this.selected = null;
    this._renderChainStatus();
    const sheetWas = this.sheet.hidden;
    this._renderSheet();                       // first: an opening menu changes the space the arm is fitted to
    this._layout(this._animNext || sheetWas !== this.sheet.hidden);
    this._animNext = false;
    setTimeout(() => { for (const m of this.rows.values()) m.el.classList.remove('is-new'); }, 400);
  }

  // ---- modules: a node on the arm + a small tag with quick controls --------

  _mod(it) {
    const el = h('div', { class: `mod mod-${it.kind}` });
    const m = it.kind === 'joint' ? this._jointMod(el, it.index)
      : it.kind === 'link' ? this._linkMod(el, it.index)
        : it.kind === 'add' ? this._addMod(el)
          : this._fixedMod(el, it.kind);
    // The node and the tag both open the module's menu; quick controls inside the tag do not.
    const open = (e) => {
      if (e.target.closest('.val, .tag-ctl, .add-pill')) return;
      const id = el.dataset.id;
      this.select(this.selected === id ? null : id);
    };
    for (const part of [m.glyph, m.tag, m.hit]) if (part && it.kind !== 'add' && !m.seam) part.addEventListener('click', open);
    if (m.tag && it.kind !== 'add' && !m.seam) {
      m.tag.tabIndex = 0;
      m.tag.setAttribute('role', 'button');
      m.tag.setAttribute('aria-haspopup', 'dialog');
      m.tag.addEventListener('keydown', (e) => {
        if ((e.key === 'Enter' || e.key === ' ') && e.target === m.tag) { e.preventDefault(); this.select(el.dataset.id); }
      });
    }
    return m;
  }

  _jointMod(el, j) {
    const n = this.n, jt0 = this.state.joints[j - 1], cls = jointClass(j, n), size = NODE[cls], gw = symbolW(jt0.type, size);
    const jt = () => this.state.joints[j - 1];
    el.classList.add(jt0.type, `cls-${cls}`);
    const svgBox = h('span', { class: 'node-svg' }, jointSymbol(jt0.type, size));
    const glyph = h('span', { class: `node node-${jt0.type}`, style: `width:${gw}px;height:${size}px`, title: JOINT_TEXT[jt0.type] }, svgBox, h('span', { class: 'badge', 'aria-hidden': 'true' }));
    el.addEventListener('pointerenter', () => this._hoverJoint(j));   // fires for the node and the tag (children)
    el.addEventListener('pointerleave', () => this._hoverJoint(null));
    const rot = scrub({
      value: jt0.rot, step: 1, snap: 5, bounds: ROT_BOUNDS, digits: 1, unit: '°',
      label: `J${j} rotation in degrees`, key: `rotation_angles[${j - 1}]`, boundsNote: 'the builder and MuJoCode\'s editor',
      onInput: (v, g) => this.setRotation(j, v, g ? `g:rot-${j}-${g}` : `rot-${j}`),
      onHint: (m) => this._hint(`j${j}`, m),
    });
    const tag = h('div', { class: 'tag tag-joint' },
      h('span', { class: 'tag-mi', title: JOINT_TEXT[jt0.type] }, motionIcon(jt0.type, 15)),
      h('span', { class: 'tag-id' }, h('b', { text: `J${j}` }), h('span', { class: 'tag-type', text: jt0.type === 'inline' ? 'Inline' : 'Orthogonal' })),
      sizePips(cls),
      h('span', { class: 'tag-ctl' }, rot.el));
    const lbl = h('span', { class: 'lbl-simple', 'aria-hidden': 'true', text: `J${j}` });
    el.append(glyph, lbl, tag);
    let last = null;
    return {
      el, glyph, tag, lbl, gw, gh: size,
      update: () => {
        const v = jt().rot;
        if (v === last) return;
        last = v;
        rot.set(v);
        tag.setAttribute('aria-label', `Joint ${j}, ${jt().type}, ${cls} servo, rotation ${v} degrees. Open its settings`);
      },
    };
  }

  _linkMod(el, k) {
    return this.state.links[k - 1].kind === 'tube' ? this._tubeMod(el, k) : this._seamMod(el, k);
  }

  /** A tube: the drawn body is the module; a compact tag carries its name, a shape preview and its length. */
  _tubeMod(el, k) {
    const l = () => this.state.links[k - 1];
    el.classList.add('tube');
    const hit = h('div', { class: 'link-hit' });
    const mini = s('svg', { class: 'tube-mini', width: 26, height: 26, viewBox: '0 0 26 26', 'aria-hidden': 'true' });
    const len = dimLabel();
    const tag = h('div', { class: 'tag tag-link tag-tube' },
      h('span', { class: 'badge', 'aria-hidden': 'true' }), h('span', { class: 'tube-hero' }, mini),
      h('span', { class: 'tube-text' }, h('b', { text: `Tube ${k}` }), len.el));
    el.append(hit, tag);
    let lastSig = null;
    return {
      el, hit, tag,
      update: () => {
        const t = l(), sig = JSON.stringify([t.end, t.theta, t.dual]);
        if (sig === lastSig) return;
        lastSig = sig;
        drawTubeMini(mini, t);
        const m = tubeLength(t);
        len.set(m);
        tag.title = `Tube ${k}: ${m.toFixed(3)} m along its centre line, end at y ${t.end[1].toFixed(3)} z ${t.end[2].toFixed(3)}, ${round(t.theta, 1)}°. Click for its shape.`;
        tag.setAttribute('aria-label', `Tube ${k}, ${m.toFixed(2)} metres. Open its settings`);
      },
    };
  }

  /** A direct link draws nothing: two joints bolted together. Hovering the seam (or selecting a joint next to it)
   *  offers "+ Tube" to put a tube there. */
  _seamMod(el, k) {
    el.classList.add('seam');
    const hit = h('div', { class: 'seam-hit', title: `J${k + 1} bolts straight onto J${k}` });
    const tag = h('button', { type: 'button', class: 'seam-pill', title: `Put a tube between J${k} and J${k + 1}`, 'aria-label': `Put a tube between J${k} and J${k + 1}`,
      onclick: (e) => { e.stopPropagation(); this.setLinkKind(k, 'tube'); } }, icon('plus'), h('span', { text: 'Tube' }));
    el.append(hit, tag);
    return { el, hit, tag, seam: true, update: () => {} };
  }

  _addMod(el) {
    const full = this.n >= MAX_JOINTS;
    const tag = h('button', { type: 'button', class: 'add-pill', title: 'Add a joint on top (A)', 'aria-label': 'Add a joint on top', hidden: full,
      onclick: () => this.insertJoint('orthogonal', this.n + 1) }, icon('plus'), h('span', { text: 'Add joint' }));
    el.append(tag);
    return { el, tag, update: () => {} };
  }

  _fixedMod(el, kind) {
    const base = kind === 'base';
    const glyph = h('span', { class: base ? 'node base-plinth' : 'node ee-tool' }, h('span', { class: 'badge', 'aria-hidden': 'true' }));
    const sub = h('span', { class: 'tag-type' });
    const tag = h('div', { class: `tag tag-${kind}` }, h('span', { class: 'tag-id' }, h('b', { text: base ? 'Base' : 'End effector' }), sub));
    el.append(glyph, tag);
    return {
      el, glyph, tag, gw: base ? BASE_W : EE_W, gh: base ? BASE_H : EE_H,
      update: () => {
        sub.textContent = base ? 'table top' : `on J${this.n}`;
        tag.setAttribute('aria-label', `${base ? 'Base, on the table top' : `End effector, on J${this.n}`}. Open its notes`);
      },
    };
  }

  // ---- the detail menu --------------------------------------------------------

  _renderSheet(force = false) {
    const it = (this._items_ || []).find((x) => x.id === this.selected && x.kind !== 'add') || null;
    const sig = it ? `${it.id}|${this._sig(it)}|${it.kind === 'joint' && it.index < this.n ? this.state.links[it.index - 1].kind : ''}` : 'none';
    if (force || sig !== this._sheetSig) {
      this._sheetSig = sig;
      if (!it) {
        this._sheet = null;
        this.sheet.hidden = true;
        this.sheet.replaceChildren();
      } else {
        const focused = this.sheet.contains(document.activeElement);
        this._sheet = it.kind === 'joint' ? this._sheetJoint(it.index)
          : it.kind === 'link' ? (this.state.links[it.index - 1].kind === 'tube' ? this._sheetTube(it.index) : this._sheetDirect(it.index))
            : this._sheetFixed(it.kind);
        this.sheet.replaceChildren(this._sheet.el);
        this.sheet.dataset.kind = it.kind;
        const wasHidden = this.sheet.hidden;
        this.sheet.hidden = false;
        if (wasHidden && !this._reduced.matches) { this.sheet.classList.remove('is-in'); void this.sheet.offsetWidth; this.sheet.classList.add('is-in'); }
        if (focused) this._sheet.el.querySelector('.sheet-close').focus({ preventScroll: true });
      }
    }
    if (this._sheet) {
      this._sheet.update();
      const st = this._status.get(this.selected), a = this._sheet.note;
      a.hidden = !st;
      a.className = `sheet-alert ${st ? st.cls : ''}`;
      a.title = st ? st.msg : '';
      a.setAttribute('aria-label', st ? st.msg : '');
      a.lastChild.textContent = st ? (st.cls === 'error' ? 'Build error' : 'Contact at rest') : '';
    }
  }

  /**
   * The menu's frame. The status (an alert pill in the header) and short hints (a toast over the bottom) never
   * change the layout, so nothing moves under a pointer that is dragging a handle.
   */
  _sheetShell(glyph, title, sub, extra, ...body) {
    const close = h('button', { type: 'button', class: 'sheet-close', title: 'Close (Esc)', 'aria-label': 'Close the settings', onclick: () => this.select(null) }, icon('close'));
    const grab = h('button', { type: 'button', class: 'sheet-grab', title: 'Expand or shrink', 'aria-label': 'Expand or shrink the settings',
      onclick: () => this.sheet.classList.toggle('is-tall') }, h('i'));
    const hint = h('p', { class: 'sheet-hint', role: 'status' });
    const note = h('span', { class: 'sheet-alert', hidden: true, role: 'img' }, h('b', { text: '!' }), h('span'));
    const el = h('div', { class: 'sheet-inner' }, grab,
      h('header', { class: 'sheet-head' }, h('span', { class: 'sheet-glyph' }, glyph),
        h('span', { class: 'sheet-title' }, h('b', { text: title }), sub ? h('span', { text: sub }) : null), note, extra, close),
      ...body, hint);
    return { el, hint, note };
  }

  /** A compact labelled line: a short label on the left (its builder key as a tooltip), the control on the right. */
  _line(label, key, ...children) {
    return h('div', { class: 'sheet-line' }, h('span', { class: 'line-label', title: key ? `writes ${key}` : null, text: label }), h('div', { class: 'line-ctl' }, ...children));
  }

  _section(label, key, ...children) {
    return h('section', { class: 'sheet-sec' }, h('div', { class: 'sec-label', title: key ? `writes ${key}` : null }, h('span', { text: label })), ...children);
  }

  _sheetJoint(j) {
    const n = this.n, jt0 = this.state.joints[j - 1], cls = jointClass(j, n), motor = motorFor(cls), lim = JOINT_LIMITS_DEG[j - 1];
    const jt = () => this.state.joints[j - 1];
    const glyphBox = h('span', { class: `node node-${jt0.type}` }, jointSymbol(jt0.type, 22));
    let gesture = 0;
    const dial = this._dial(jt0.rot, 46, (v, phase) => {
      if (phase === 'key') return this.setRotation(j, v, `rot-${j}`);
      if (phase === 'end') { gesture = 0; return null; }
      gesture = gesture || performance.now();
      return this.setRotation(j, v, `g:rot-${j}-${gesture}`);
    });
    const rot = scrub({
      value: jt0.rot, step: 1, snap: 5, bounds: ROT_BOUNDS, digits: 1, unit: '°', big: true,
      label: `J${j} rotation in degrees`, key: `rotation_angles[${j - 1}]`, boundsNote: 'the builder and MuJoCode\'s editor',
      onInput: (v, g) => this.setRotation(j, v, g ? `g:rot-${j}-${g}` : `rot-${j}`),
      onHint: (m) => this._hint(`j${j}`, m),
    });
    const chips = h('div', { class: 'quick', role: 'group', 'aria-label': 'Catalogue angles' },
      CATALOGUE_ANGLES.map((a) => h('button', { type: 'button', 'data-a': a, onclick: () => this.setRotation(j, a, `rotq-${j}`) }, String(a))));
    const typeSeg = h('div', { class: 'segmented', role: 'radiogroup', 'aria-label': `J${j} type` },
      ['inline', 'orthogonal'].map((t) => h('button', { type: 'button', role: 'radio', 'aria-checked': String(jt0.type === t), class: jt0.type === t ? 'is-on' : '', disabled: j === 1 && t !== 'inline',
        title: j === 1 ? 'J1 is always inline' : `${t === 'inline' ? 'Axis along the arm' : 'Axis across the arm'} (I)`, onclick: () => this.setJointType(j, t) },
      motionIcon(t, 18), h('span', { text: t === 'inline' ? 'Inline' : 'Orthogonal' }))));
    const del = j > 1 ? h('button', { type: 'button', class: 'sheet-del', title: `Delete J${j} (Del)`, onclick: () => this.deleteJoint(j) }, icon('trash'), h('span', { text: `Delete J${j}` }), h('kbd', { text: 'Del' })) : null;
    const sh = this._sheetShell(h('span', { class: 'sheet-badge' }, motionIcon(jt0.type, 20)), `J${j}`, jt0.type === 'inline' ? 'Inline joint' : 'Orthogonal joint',
      h('span', { class: `cls-tag cls-tag-${cls}`, title: `${CLASS_LABEL[cls]} servo, ${motor.mass} kg. The size follows from the joint's place in a ${n}-joint arm: J1-2 massive, J3-4 standard, J5-6 lite.` }, sizePips(cls), h('span', { text: cls })),
      h('div', { class: 'sheet-block' }, typeSeg,
        h('p', { class: 'sec-note type-note', text: j === 1 ? 'J1 sits on the base and always spins around the arm\u2019s own axis.' : `${typeSentence(jt0.type)}.` })),
      h('div', { class: 'sheet-block rot-block', title: `writes rotation_angles[${j - 1}]` },
        h('div', { class: 'rot-row' }, dial.el, h('div', { class: 'rot' }, h('span', { class: 'lbl', text: 'Rotation' }), rot.el)), chips),
      j < n ? this._line(`Link to J${j + 1}`, `genotype_tube[${j - 1}]`, this._kindSeg(j, this.state.links[j - 1].kind, true)) : null,
      h('dl', { class: 'meta meta-grid' },
        h('div', {}, h('dt', { text: 'torque' }), h('dd', { text: `${motor.max_torque} N·m` })),
        h('div', {}, h('dt', { text: 'mass' }), h('dd', { text: `${motor.mass} kg` })),
        h('div', { title: 'Joint slider range: the lab calibration by joint index' }, h('dt', { text: 'sliders' }), h('dd', { text: lim ? `${lim[0]}…${lim[1]}°` : '±180°' })),
        h('div', { title: 'What the builder accepts' }, h('dt', { text: 'range' }), h('dd', { text: '±180°' }))),
      del);
    sh.el.querySelector('.sheet-head').classList.add('head-joint');
    let lastRot = null;
    return {
      ...sh,
      update: () => {
        const v = jt().rot;
        if (v === lastRot) return;
        lastRot = v;
        dial.set(v);
        rot.set(v);
        for (const b of chips.children) b.classList.toggle('is-on', Number(b.dataset.a) === v);
      },
    };
  }

  _kindSeg(k, now, keepSelection = false) {
    return h('div', { class: 'segmented', role: 'radiogroup', 'aria-label': `Link ${k} kind` },
      ['tube', 'direct'].map((kind) => h('button', { type: 'button', role: 'radio', 'aria-checked': String(now === kind), class: now === kind ? 'is-on' : '',
        title: `${LINK_TEXT[kind]} (T)`, onclick: () => this.setLinkKind(k, kind, { keepSelection }) },
      linkGlyph(kind, 14), h('span', { text: kind === 'tube' ? 'Tube' : 'Direct' }))));
  }

  _sheetTube(k) {
    const l = () => this.state.links[k - 1];
    // End point and handle: one row of small fixed-width mono fields (scrub sideways, click to type).
    const field = (f, label, unit, step, digits) => {
      const sc = scrub({
        value: f === 'theta' ? l().theta : f === 'dual' ? l().dual : l().end['xyz'.indexOf(f)],
        step, snap: f === 'theta' ? 5 : 0.005, bounds: BOUNDS[f], digits, unit, hideUnit: true, prefix: null,
        label: `Tube ${k} ${label} in ${unit === '°' ? 'degrees' : 'metres'}`, key: f === 'theta' ? `l${k}_end_point_theta` : f === 'dual' ? 'dual_point_distance' : `l${k}_end_point_pos[${'xyz'.indexOf(f)}]`,
        boundsNote: 'MuJoCode\'s editor',
        onInput: (v, g) => this.setTubeField(k, f, v, g ? `g:${f}-${k}-${g}` : `${f}-${k}`),
        onHint: (m) => this._hint(`l${k}`, m),
      });
      sc.cell = h('label', { class: 'f-cell' }, h('span', { class: 'f-lbl' }, label, h('i', { text: unit })), sc.el);
      return sc;
    };
    const fx = field('x', 'x', 'm', 0.001, 3), fy = field('y', 'y', 'm', 0.001, 3), fz = field('z', 'z', 'm', 0.001, 3);
    const ft = field('theta', 'θ', '°', 1, 1), fd = field('dual', 'handle', 'm', 0.001, 3);
    const editor = this._tubeEditor(k);
    // Direct · Straight · Bent 45°: the link's kind and the catalogue shapes in one row.
    const shapeBtn = (id, label, title, onclick) => h('button', { type: 'button', role: 'radio', 'data-shape': id, title, onclick }, h('span', { text: label }));
    const shapes = h('div', { class: 'segmented seg-compact', role: 'radiogroup', 'aria-label': `Tube ${k} kind and shape` },
      shapeBtn('direct', 'Direct', `${LINK_TEXT.direct} (T)`, () => this.setLinkKind(k, 'direct')),
      ...Object.entries(TUBE_SHAPES).map(([id, sh]) => shapeBtn(id, sh.label, `Catalogue shape: end at y ${sh.end[1]} z ${sh.end[2]}, ${sh.theta}°`,
        () => this._tryEdit((st) => { st.links[k - 1].end = sh.end.slice(); st.links[k - 1].theta = sh.theta; }, { key: `shape-${k}` }))));
    const custom = h('span', { class: 'seg-custom', text: 'custom', title: 'Edited away from the catalogue shapes' });
    const finish = h('span', { class: 'tube-finish' }, h('i', { class: 'tube-finish-dot', 'aria-hidden': 'true' }), h('span', { class: 'tube-finish-text' }));
    const share = h('button', { type: 'button', class: 'share', role: 'switch', title: 'Same handle length for all tubes (writes dual_point_distance)', onclick: () => { this.shareHandle = !this.shareHandle; this._renderSheet(); } },
      h('span', { class: 'share-box', 'aria-hidden': 'true' }), h('span', { text: 'Same handle' }));
    const heroSvg = s('svg', { class: 'tube-mini', width: 30, height: 30, viewBox: '0 0 30 30', 'aria-hidden': 'true' });
    const headDim = dimLabel();
    const sh = this._sheetShell(heroSvg, `Tube ${k}`, `J${k} → J${k + 1}`, headDim.el,
      h('div', { class: 'sheet-block' }, h('div', { class: 'seg-wrap', title: `writes genotype_tube[${k - 1}] and the end point` }, shapes, custom)),
      editor.el,
      h('div', { class: 'fields5' }, fx.cell, fy.cell, fz.cell, ft.cell, fd.cell),
      h('div', { class: 'sheet-line sheet-line-split' }, finish, share));
    const head = sh.el.querySelector('.sheet-head');
    head.classList.add('head-tube');
    let lastSig = null;
    return {
      ...sh,
      update: () => {
        const t = l();
        const sig = JSON.stringify([t, this.shareHandle, this.state.links.map((x) => x.kind === 'tube' && x.dual)]);
        if (sig === lastSig) return;
        lastSig = sig;
        fx.set(t.end[0]); fy.set(t.end[1]); fz.set(t.end[2]); ft.set(t.theta); fd.set(t.dual);
        drawTubeMini(heroSvg, t); headDim.set(tubeLength(t));
        editor.update();
        const fin = tubeFinish(t);
        finish.dataset.finish = fin.id; finish.title = fin.title; finish.lastChild.textContent = fin.label;
        const shapeNow = Object.entries(TUBE_SHAPES).find(([, s2]) => s2.theta === t.theta && s2.end.every((v, i) => Math.abs(v - t.end[i]) < 1e-9));
        for (const b of shapes.children) { const on = !!(shapeNow && shapeNow[0] === b.dataset.shape); b.classList.toggle('is-on', on); b.setAttribute('aria-checked', String(on)); }
        custom.hidden = !!shapeNow;
        share.setAttribute('aria-checked', String(this.shareHandle));
        share.classList.toggle('is-on', this.shareHandle);
        const cfg = this.config();
        const dualKey = cfg[`l${k}_dual_point_distance`] !== undefined ? `l${k}_dual_point_distance` : 'dual_point_distance';
        fd.setKey(dualKey);
        head.title = `Writes l${k}_end_point_pos, l${k}_end_point_theta and ${dualKey}${dualKey === 'dual_point_distance' ? ' (shared by every tube)' : ' (tubes differ: site builder only)'}`;
      },
    };
  }

  _sheetDirect(k) {
    const sh = this._sheetShell(linkGlyph('direct', 20), `Link ${k}`, `J${k} → J${k + 1}, bolted straight together`, null,
      this._section('Link', `genotype_tube[${k - 1}]`, this._kindSeg(k, 'direct'),
        h('p', { class: 'sec-note', text: `J${k + 1} bolts straight onto J${k}'s output. Make it a tube to give it a length and a bend.` })));
    return { ...sh, update: () => {} };
  }

  _sheetFixed(kind) {
    const base = kind === 'base';
    const sh = this._sheetShell(h('span', { class: base ? 'base-plinth mini' : 'ee-tool mini' }), base ? 'Base' : 'End effector', base ? 'table top' : `on J${this.n}`, null,
      h('p', { class: 'sec-note', text: base
        ? 'Part of the lab scene, on the table top (0.618 m). J1 sits on it and is always inline.'
        : `Magnetic breakaway push stick (${HARDWARE.profile}) on the last joint's output face: black front piece with steel pins, orange stick body held by magnets on three steel balls, with its markers. Rigid in simulation. The TCP is the centre of the tip, 150 mm from the output face.` }),
      base ? null : h('p', { class: 'sec-note', text: 'Add a joint on top with A, or drag a joint module onto the end effector.' }));
    return { ...sh, update: () => {} };
  }

  /** A rotary dial; drag around it (Shift snaps to 5°), arrow keys step 1° (Shift 5°). Returns { el, set }. */
  _dial(value, size, onInput) {
    const C = size / 2, R = C - 3;
    const needle = s('line', { class: 'dial-needle', x1: C, y1: C });
    const arc = s('path', { class: 'dial-arc' });
    const svg = s('svg', { class: 'dial-svg', viewBox: `0 0 ${size} ${size}`, width: size, height: size },
      s('circle', { class: 'dial-face', cx: C, cy: C, r: R }),
      ...[0, 90, 180, 270].map((a) => s('line', { class: 'dial-tick', x1: C + Math.sin(a * Math.PI / 180) * (R - 3), y1: C - Math.cos(a * Math.PI / 180) * (R - 3), x2: C + Math.sin(a * Math.PI / 180) * R, y2: C - Math.cos(a * Math.PI / 180) * R })),
      arc, needle, s('circle', { class: 'dial-hub', cx: C, cy: C, r: 2.5 }));
    const el = h('div', { class: 'dial', role: 'slider', tabindex: '0', 'aria-label': 'Rotation dial', 'aria-valuemin': '-180', 'aria-valuemax': '180' }, svg);
    let v = value;
    const set = (nv) => {
      v = nv;
      const a = (v * Math.PI) / 180;
      needle.setAttribute('x2', C + Math.sin(a) * (R - 4));
      needle.setAttribute('y2', C - Math.cos(a) * (R - 4));
      arc.setAttribute('d', Math.abs(v) < 0.5 ? '' : `M${C} ${C - R + 1.5} A${R - 1.5} ${R - 1.5} 0 0 ${v >= 0 ? 1 : 0} ${C + Math.sin(a) * (R - 1.5)} ${C - Math.cos(a) * (R - 1.5)}`);
      el.setAttribute('aria-valuenow', String(v));
      el.setAttribute('aria-valuetext', `${v} degrees`);
    };
    set(v);
    const angleAt = (e, prev) => {
      const r = svg.getBoundingClientRect();
      let deg = (Math.atan2(e.clientX - (r.left + r.width / 2), -(e.clientY - (r.top + r.height / 2))) * 180) / Math.PI;
      // Unwrap against the previous value so it stops at ±180 instead of jumping across.
      if (prev > 90 && deg < -90) deg = 180;
      else if (prev < -90 && deg > 90) deg = -180;
      if (e.shiftKey) deg = snapTo(deg, 5);
      return Math.max(-180, Math.min(180, Math.round(deg)));
    };
    el.addEventListener('pointerdown', (e) => {
      e.preventDefault();
      el.setPointerCapture(e.pointerId);
      el.classList.add('is-active');
      const apply = (ev) => {
        const nv = angleAt(ev, v);
        if (nv === v) return;
        const c = onInput(nv, 'drag');
        if (c !== null && c !== undefined) set(c);
        el.classList.toggle('at-limit', Math.abs(nv) === 180);
      };
      apply(e);
      const move = (ev) => apply(ev);
      const up = () => { el.removeEventListener('pointermove', move); el.removeEventListener('pointerup', up); el.classList.remove('is-active', 'at-limit'); onInput(v, 'end'); };
      el.addEventListener('pointermove', move);
      el.addEventListener('pointerup', up);
    });
    el.addEventListener('keydown', (e) => {
      const step = e.shiftKey ? 5 : 1;
      let nv = null;
      if (e.key === 'ArrowRight' || e.key === 'ArrowUp') nv = Math.min(180, v + step);
      if (e.key === 'ArrowLeft' || e.key === 'ArrowDown') nv = Math.max(-180, v - step);
      if (e.key === 'Home') nv = -180;
      if (e.key === 'End') nv = 180;
      if (nv === null) return;
      e.preventDefault(); e.stopPropagation();
      const c = onInput(nv, 'key');
      if (c !== null && c !== undefined) set(c);
    });
    return { el, set };
  }

  // ---- the tube side-view editor ------------------------------------------

  /**
   * True-scale side view of tube k (Y across, Z up, tube frame) with direct
   * manipulation:
   *   end point  drag: Y, Z (hard bounds: MuJoCode's editor), keys: arrows
   *   ring grip  drag around the end point: end angle theta (±180°)
   *   handles    the two Bezier handle knobs: handle length (0.01–0.2 m)
   * Shift snaps (0.005 m / 5°); arrow keys nudge 0.001 m / 1° (Shift: 0.005 / 5).
   * Every step is checked against the builder; one drag is one undo step.
   */
  _tubeEditor(k) {
    const W = 232, H = 176, SC = 380, OY = W / 2, OZ = H - 10;
    const X = (y) => OY + y * SC, Y = (z) => OZ - z * SC;
    const toWorld = (px, py) => [(px - OY) / SC, (OZ - py) / SC];
    const RING = 17;
    const svg = s('svg', { class: 'pv-svg', viewBox: `0 0 ${W} ${H}`, width: W, height: H, role: 'group', 'aria-label': `Tube ${k} side view editor` });
    const yb = TUBE_BOUNDS.y, zb = TUBE_BOUNDS.z;
    // Static: grid, the allowed region for the end point (outside shaded)
    const grid = s('g', { class: 'pv-grid' });
    for (let y = -0.3; y <= 0.3001; y += 0.1) grid.append(s('line', { class: Math.abs(y) < 1e-9 ? 'pv-axis' : '', x1: X(y), x2: X(y), y1: 0, y2: H }));
    for (let z = 0; z <= 0.45; z += 0.1) grid.append(s('line', { class: z < 1e-9 ? 'pv-axis' : '', x1: 0, x2: W, y1: Y(z), y2: Y(z) }));
    const outside = s('path', { class: 'pv-outside', 'fill-rule': 'evenodd',
      d: `M0 0H${W}V${H}H0Z M${X(yb[0])} ${Y(zb[1])}H${X(yb[1])}V${Y(zb[0])}H${X(yb[0])}Z` });
    const region = s('rect', { class: 'pv-region', x: X(yb[0]), y: Y(zb[1]), width: X(yb[1]) - X(yb[0]), height: Y(zb[0]) - Y(zb[1]), rx: 3 });
    const dyn = s('g', {});
    const tag = s('g', { class: 'pv-tag' }, s('rect', { rx: 4 }), s('text', {}));
    svg.append(grid, outside, region, dyn, tag);
    const caption = h('div', { class: 'pv-caption' }, h('span', { text: 'Side view · drag the end, the ring or the handles' }), h('span', { class: 'mono', text: '0.1 m grid' }));
    const wrap = h('figure', { class: 'pv' }, svg, caption);

    let active = null, focusKnob = null, limitTimer = 0, gesture = 0, limitKnob = null;
    const lk = () => this.state.links[k - 1];
    const readout = (knob) => {
      const t = lk();
      if (knob === 'end') return `y ${t.end[1].toFixed(3)}  z ${t.end[2].toFixed(3)}`;
      if (knob === 'ring') return `θ ${round(t.theta, 1)}°`;
      return `handle ${t.dual.toFixed(3)} m`;
    };
    // Persistent elements (updated in place, so focus and pointer capture survive every redraw)
    const P = (cls) => s('path', { class: cls });
    const L = (cls) => s('line', { class: cls });
    const elEdge = P('pv-tube-edge'), elTube = P('pv-tube'), elH0 = L('pv-handle'), elH1 = L('pv-handle');
    const elRing = s('circle', { class: 'pv-ring', r: RING }), elTan = L('pv-tangent');
    const mk = (name, r, cls, label) => s('circle', { class: `pv-knob ${cls}`, r, 'data-knob': name, tabindex: '0', role: 'slider', 'aria-label': label });
    const knobs = {
      h0: mk('h0', 4.5, 'pv-hknob', `Tube ${k} start handle length`),
      h1: mk('h1', 4.5, 'pv-hknob', `Tube ${k} end handle length`),
      ring: mk('ring', 5, 'pv-grip', `Tube ${k} end angle (rotate around the end point)`),
      end: mk('end', 6.5, 'pv-end', `Tube ${k} end point`),
    };
    dyn.append(elEdge, elTube, elH0, elH1, elRing, elTan, knobs.h0, knobs.h1, knobs.ring, knobs.end);
    const at = (e, o) => { for (const [kk, v] of Object.entries(o)) e.setAttribute(kk, v); };
    const draw = () => {
      const t = lk(), f = tubeFrame(t), pts = tubeCurve(t, 48);
      const d = pts.map((p, i) => `${i ? 'L' : 'M'}${X(p[1]).toFixed(1)} ${Y(p[2]).toFixed(1)}`).join(' ');
      const th = (t.theta * Math.PI) / 180;
      const ex = X(t.end[1]), ez = Y(t.end[2]);
      const gx = ex + Math.sin(th) * RING, gz = ez - Math.cos(th) * RING;
      at(elEdge, { d }); at(elTube, { d });
      at(elH0, { x1: X(f.p0[1]), y1: Y(f.p0[2]), x2: X(f.p1[1]), y2: Y(f.p1[2]) });
      at(elH1, { x1: X(f.p3[1]), y1: Y(f.p3[2]), x2: X(f.p2[1]), y2: Y(f.p2[2]) });
      at(elRing, { cx: ex, cy: ez });
      at(elTan, { x1: ex, y1: ez, x2: gx, y2: gz });
      at(knobs.h0, { cx: X(f.p1[1]), cy: Y(f.p1[2]) });
      at(knobs.h1, { cx: X(f.p2[1]), cy: Y(f.p2[2]) });
      at(knobs.ring, { cx: gx, cy: gz });
      at(knobs.end, { cx: ex, cy: ez });
      for (const [name, kEl] of Object.entries(knobs)) {
        kEl.classList.toggle('is-focus', focusKnob === name);
        kEl.classList.toggle('is-active', active === name);
        kEl.classList.toggle('at-limit', limitKnob === name);
        kEl.setAttribute('aria-valuetext', readout(name));
      }
      const show = active || focusKnob;
      tag.style.display = show ? '' : 'none';
      if (show) {
        const txt = tag.querySelector('text');
        txt.textContent = readout(show) + (limitKnob === show ? '  limit' : '');
        const right = ex > W / 2;
        const tx = Math.min(W - 6, Math.max(6, ex + (right ? -14 : 14)));
        const ty = Math.max(14, ez - 24);
        at(txt, { x: tx, y: ty, 'text-anchor': right ? 'end' : 'start' });
        tag.classList.toggle('at-limit', limitKnob === show);
        const w = txt.textContent.length * 6.2 + 10;
        at(tag.querySelector('rect'), { x: right ? tx - w + 5 : tx - 5, y: ty - 11, width: w, height: 16 });
      }
    };
    const cueLimit = (knob, hit) => {
      if (!hit) return;
      limitKnob = knob;
      clearTimeout(limitTimer);
      limitTimer = setTimeout(() => { limitKnob = null; draw(); }, 450);
    };
    /** Apply a knob position; returns whether it hit a bound or the builder refused. */
    const applyKnob = (knob, y, z, shift, key) => {
      const t = lk();
      if (knob === 'end') {
        let ny = shift ? snapTo(y, 0.005) : y, nz = shift ? snapTo(z, 0.005) : z;
        const cy = clampTo(ny, yb), cz = clampTo(nz, zb);
        const hit = cy !== ny || cz !== nz;
        const ok = this._tryEdit((st) => { st.links[k - 1].end[1] = round(cy, 4); st.links[k - 1].end[2] = round(cz, 4); }, { key, sticky: true });
        cueLimit(knob, hit || !ok);
      } else if (knob === 'ring') {
        let deg = (Math.atan2(y - t.end[1], z - t.end[2]) * 180) / Math.PI;
        if (t.theta > 90 && deg < -90) deg = 180;
        else if (t.theta < -90 && deg > 90) deg = -180;
        if (shift) deg = snapTo(deg, 5);
        const c = clampTo(round(deg, 1), TUBE_BOUNDS.theta);
        const ok = this._tryEdit((st) => { st.links[k - 1].theta = c; }, { key, sticky: true });
        cueLimit(knob, c !== round(deg, 1) || !ok);
      } else {
        const f = tubeFrame(t);
        // Start handle: along +Z from the start; end handle: back along the end tangent.
        let dd = knob === 'h0' ? z : (f.p3[1] - y) * f.t[1] + (f.p3[2] - z) * f.t[2];
        if (shift) dd = snapTo(dd, 0.005);
        const c = clampTo(round(dd, 4), TUBE_BOUNDS.dual);
        const ok = this._tryEdit((st) => { if (this.shareHandle) st.links.forEach((x) => { x.dual = c; }); else st.links[k - 1].dual = c; }, { key, sticky: true });
        cueLimit(knob, c !== round(dd, 4) || !ok);
      }
    };
    const pointerWorld = (e) => {
      const r = svg.getBoundingClientRect();
      return toWorld(((e.clientX - r.left) / r.width) * W, ((e.clientY - r.top) / r.height) * H);
    };
    // Grab the nearest handle within reach (by geometry, so a readout or the tube under the pointer never
    // steals the press, and fingers get a generous target).
    const nearestKnob = (e) => {
      const r = svg.getBoundingClientRect(), px = ((e.clientX - r.left) / r.width) * W, py = ((e.clientY - r.top) / r.height) * H;
      const reach = e.pointerType === 'touch' ? 22 : 13;
      let best = null, bd = Infinity;
      for (const [name, kEl] of Object.entries(knobs)) {
        const d = Math.hypot(px - Number(kEl.getAttribute('cx')), py - Number(kEl.getAttribute('cy')));
        if (d < reach && d < bd) { bd = d; best = name; }
      }
      return best;
    };
    svg.addEventListener('pointerdown', (e) => {
      const kn = nearestKnob(e);
      if (!kn) return;
      e.preventDefault();
      svg.setPointerCapture(e.pointerId);
      active = kn;
      focusKnob = kn;        // keyboard nudging continues on the knob you just used
      gesture = performance.now();
      svg.classList.add('is-dragging');
      draw();
      const move = (ev) => { const [y, z] = pointerWorld(ev); applyKnob(active, y, z, ev.shiftKey, `g:pv-${k}-${gesture}`); };
      const up = () => {
        svg.removeEventListener('pointermove', move);
        svg.removeEventListener('pointerup', up);
        svg.removeEventListener('pointercancel', up);
        svg.classList.remove('is-dragging');
        active = null;
        knobs[focusKnob] && knobs[focusKnob].focus({ preventScroll: true });
        draw();
      };
      svg.addEventListener('pointermove', move);
      svg.addEventListener('pointerup', up);
      svg.addEventListener('pointercancel', up);
    });
    // While a handle is held, nothing else may move the page or the panel under it.
    svg.addEventListener('wheel', (e) => { if (active) e.preventDefault(); }, { passive: false });
    svg.addEventListener('focusin', (e) => { focusKnob = e.target.dataset.knob || null; draw(); });
    svg.addEventListener('focusout', () => { setTimeout(() => { if (!svg.contains(document.activeElement)) { focusKnob = null; draw(); } }, 0); });
    svg.addEventListener('keydown', (e) => {
      const kn = focusKnob;
      if (!kn || !['ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight'].includes(e.key)) return;
      e.preventDefault(); e.stopPropagation();
      const t = lk(), mStep = e.shiftKey ? 0.005 : 0.001, aStep = e.shiftKey ? 5 : 1;
      const dx = e.key === 'ArrowRight' ? 1 : e.key === 'ArrowLeft' ? -1 : 0, dz = e.key === 'ArrowUp' ? 1 : e.key === 'ArrowDown' ? -1 : 0;
      const key = `kb-${kn}-${k}`;
      if (kn === 'end') {
        const ny = t.end[1] + dx * mStep, nz = t.end[2] + dz * mStep;
        const cy = clampTo(round(ny, 4), yb), cz = clampTo(round(nz, 4), zb);
        const ok = this._tryEdit((st) => { st.links[k - 1].end[1] = cy; st.links[k - 1].end[2] = cz; }, { key });
        cueLimit(kn, cy !== round(ny, 4) || cz !== round(nz, 4) || !ok);
      } else if (kn === 'ring') {
        const nt = round(t.theta + (dx || dz) * aStep, 1), c = clampTo(nt, TUBE_BOUNDS.theta);
        const ok = this._tryEdit((st) => { st.links[k - 1].theta = c; }, { key });
        cueLimit(kn, c !== nt || !ok);
      } else {
        const nd = round(t.dual + (dx || dz) * mStep, 4), c = clampTo(nd, TUBE_BOUNDS.dual);
        const ok = this._tryEdit((st) => { if (this.shareHandle) st.links.forEach((x) => { x.dual = c; }); else st.links[k - 1].dual = c; }, { key });
        cueLimit(kn, c !== nd || !ok);
      }
      draw();
    });
    return { el: wrap, update: () => draw() };
  }

  // ---- layout: where everything sits (world px, base at 0,0, up is -y) ------

  _geometry() {
    const mods = new Map(), links = new Map();
    let y = 0, x = 0, lastSize = NODE.massive;
    const lat = [0];
    const widths = new Map();
    const put = (it, y0, hgt, cx) => mods.set(it.uid, { y0, y1: y0 + hgt, cx });
    const straight = (x0, y0, len) => Array.from({ length: SAMPLES }, (_, i) => [x0, y0 + (len * i) / (SAMPLES - 1)]);
    for (const it of this._items_) {
      if (it.kind === 'base') { put(it, 0, BASE_H, 0); y = BASE_H; }
      else if (it.kind === 'joint') {
        if (this._gap === it.index) y += GAP_H;   // a joint being dragged here opens the chain
        const sz = NODE[jointClass(it.index, this.n)]; put(it, y, sz, x); y += sz; lastSize = sz;
      }
      else if (it.kind === 'link') {
        const l = this.state.links[it.index - 1];
        let pts;
        if (l.kind === 'tube') pts = tubeCurve(l, SAMPLES - 2).map((p) => [x + p[1] * TUBE_SCALE, y + p[2] * TUBE_SCALE]);
        else pts = straight(x, y, DIRECT_H);
        const end = pts[pts.length - 1];
        const hgt = Math.max(MIN_LINK, end[1] - y);
        put(it, y, hgt, x);
        links.set(it.uid, pts);
        // A direct link is a neck as wide as the smaller servo it joins; a tube keeps its tube width.
        const next = NODE[jointClass(it.index + 1, this.n)];
        widths.set(it.uid, l.kind === 'tube' ? 20 : Math.round(0.7 * Math.min(lastSize, next)));
        for (const p of pts) lat.push(p[0]);
        x = end[0];
        y += hgt;
      } else if (it.kind === 'add') { if (this._gap === this.n + 1) y += GAP_H; put(it, y, WRIST_H, x); links.set('wrist', straight(x, y, WRIST_H)); widths.set('wrist', Math.round(0.5 * lastSize)); y += WRIST_H; }
      else if (it.kind === 'ee') { put(it, y, EE_H, x); y += EE_H; }
      lat.push(x);
    }
    // Sideways: tubes keep their true bend, but the whole drawing is compressed if it wanders far.
    const lo = Math.min(...lat), hi = Math.max(...lat);
    const f = hi - lo > LAT_MAX ? LAT_MAX / (hi - lo) : 1;
    const X = (v) => v * f, Y = (v) => -v;
    const out = { mods: new Map(), links: new Map(), widths };
    let minX = -BASE_W / 2, maxX = BASE_W / 2;
    for (const [uid, m] of mods) {
      const cx = X(m.cx);
      out.mods.set(uid, { top: Y(m.y1), h: m.y1 - m.y0, cx });
      minX = Math.min(minX, cx - NODE.massive / 2);
      maxX = Math.max(maxX, cx + NODE.massive / 2);
    }
    for (const [uid, pts] of links) {
      const mp = pts.map(([px, py]) => [X(px), Y(py)]);
      out.links.set(uid, mp);
      for (const p of mp) { minX = Math.min(minX, p[0] - 5); maxX = Math.max(maxX, p[0] + 5); }
    }
    out.colL = minX - 22;      // right edge of the link tags
    out.colR = maxX + 22;      // left edge of the joint tags
    out.ground = [minX - 26, maxX + 26];
    out.top = Y(y);
    return out;
  }

  /** World-space bounds of a layout, tags included (measured once per layout). */
  _bounds(L) {
    let wl = 0, wr = 0;
    if (this.lod === 'simple') return { x0: L.ground[0], x1: Math.max(L.ground[1], L.colR - 14 + 26), y0: L.top - 8, y1: 14 };
    for (const m of this.rows.values()) {
      if (!m.tag || m.seam || m.el.classList.contains('is-leaving')) continue;
      const w = m.tag.offsetWidth * (this._tagS || 1);
      if (m.item.kind === 'link' || m.item.kind === 'add') wl = Math.max(wl, w); else wr = Math.max(wr, w);
    }
    return { x0: Math.min(L.ground[0], L.colL - wl), x1: Math.max(L.ground[1], L.colR + wr), y0: L.top - 8, y1: 14 };
  }

  _layout(animate) {
    if (!this._items_ || !this.stageWrap.isConnected) return;
    const T = this._geometry();
    this._widths = T.widths;
    const from = this._shown;
    const vw = this.stageWrap.clientWidth, vh = this.stageWrap.clientHeight;
    // The view holds still while something in the menu is being dragged; it refits once on release.
    const holding = !!this.sheet.querySelector('.pv-svg.is-dragging, .val.is-scrubbing, .dial.is-active');
    const viewT = this.autoFit && !this._drag && !holding && vw > 0 ? this._fitFor(T, vw, vh) : null;
    cancelAnimationFrame(this._raf);
    const move = animate && from && !this._reduced.matches;
    if (!move) {
      this._shown = T;
      this._apply(T);
      if (viewT) this._setView(viewT);
      return;
    }
    const F = { mods: new Map(), links: new Map(), colL: from.colL, colR: from.colR, ground: from.ground, top: from.top };
    for (const [uid, m] of T.mods) F.mods.set(uid, from.mods.get(uid) || m);                 // new modules appear in place
    for (const [uid, p] of T.links) F.links.set(uid, from.links.get(uid) || p.map(() => p[0].slice()));   // new links grow out of the joint below
    const V0 = { ...this.view };
    const t0 = performance.now();
    const step = (now) => {
      const u = Math.min(1, (now - t0) / MORPH_MS), e = 1 - Math.pow(1 - u, 3);
      this._shown = lerpLayout(F, T, e);
      this._apply(this._shown);
      if (viewT) this._setView({ tx: lerp(V0.tx, viewT.tx, e), ty: lerp(V0.ty, viewT.ty, e), k: lerp(V0.k, viewT.k, e) });
      if (u < 1) this._raf = requestAnimationFrame(step);
    };
    this._raf = requestAnimationFrame(step);
  }

  /** Place every module and redraw the links for layout L. */
  _apply(L) {
    for (const [uid, r] of L.mods) {
      const m = this.rows.get(uid);
      if (!m) continue;
      const cy = r.top + r.h / 2;
      if (m.glyph) m.glyph.style.transform = `translate(${(r.cx - m.gw / 2).toFixed(1)}px, ${(m.item.kind === 'base' ? r.top + r.h - m.gh : cy - m.gh / 2).toFixed(1)}px)`;
      if (m.lbl) m.lbl.style.transform = `translate(${(r.cx + m.gw / 2 + 8).toFixed(1)}px, calc(${cy.toFixed(1)}px - 50%))`;
      if (m.seam) {
        m.hit.style.transform = `translate(${(r.cx - 30).toFixed(1)}px, ${(cy - 9).toFixed(1)}px)`;
        m.tag.style.transform = `translate(calc(${(r.cx - 30).toFixed(1)}px - 100%), calc(${cy.toFixed(1)}px - 50%))`;
        continue;
      }
      if (m.tag) {
        const left = m.item.kind === 'link' || m.item.kind === 'add';
        const sc = this._tagS && this._tagS !== 1 ? ` scale(${this._tagS})` : '';
        m.tag.style.transform = (left ? `translate(calc(${L.colL.toFixed(1)}px - 100%), calc(${cy.toFixed(1)}px - 50%))` : `translate(${L.colR.toFixed(1)}px, calc(${cy.toFixed(1)}px - 50%))`) + sc;
      }
      if (m.hit) {
        const pts = L.links.get(uid);
        if (pts) {
          let a = Infinity, b = -Infinity;
          for (const p of pts) { a = Math.min(a, p[0]); b = Math.max(b, p[0]); }
          m.hit.style.transform = `translate(${(a - 10).toFixed(1)}px, ${r.top.toFixed(1)}px)`;
          m.hit.style.width = `${(b - a + 20).toFixed(1)}px`;
          m.hit.style.height = `${r.h.toFixed(1)}px`;
        }
      }
    }
    this._draw(L);
  }

  _draw(L) {
    // The table top under the base, with ground hatching.
    const [g0, g1] = L.ground;
    let gd = `M${g0.toFixed(1)} 0H${g1.toFixed(1)}`;
    for (let gx = g0 + 6; gx < g1; gx += 9) gd += `M${gx.toFixed(1)} 1.5l-6 6`;
    if (gd !== this._gd) { this._gd = gd; this.ground.replaceChildren(s('path', { d: gd })); }
    // Links: graphite tubes at true shape, slim couplings for direct links, a stub for the wrist.
    const info = new Map(this._items_.filter((it) => it.kind === 'link').map((it) => [it.uid, it]));
    const seen = new Set();
    let leaders = '', dims = '', ticks = '';
    for (const [uid, pts] of L.links) {
      seen.add(uid);
      const it = info.get(uid);
      const l = it ? this.state.links[it.index - 1] : null;
      const kind = uid === 'wrist' ? 'wrist' : l ? l.kind : 'direct';
      let g = this._paths.get(uid);
      if (!g) {
        g = { el: s('g', {}), halo: s('path', { class: 'lk-halo' }), edge: s('path', { class: 'lk-edge' }), body: s('path', { class: 'lk-body' }),
          shade: s('path', { class: 'lk-shade' }), shine: s('path', { class: 'lk-shine' }), caps: s('path', { class: 'lk-caps' }), capHi: s('path', { class: 'lk-cap-hi' }) };
        g.el.append(g.halo, g.edge, g.body, g.shade, g.shine, g.caps, g.capHi);
        this.linkLayer.append(g.el);
        this._paths.set(uid, g);
      }
      const st = it ? this._status.get(it.id) : null;
      g.el.setAttribute('class', `lk lk-${kind}${it && this.selected === it.id ? ' is-selected' : ''}${st ? ` has-${st.cls}` : ''}`);
      const d = pts.map((p, i) => `${i ? 'L' : 'M'}${p[0].toFixed(1)} ${p[1].toFixed(1)}`).join('');
      g.halo.setAttribute('d', d); g.edge.setAttribute('d', d); g.body.setAttribute('d', d);
      const w = this._widths && this._widths.get(uid);
      g.body.style.strokeWidth = w ? `${w}px` : '';
      g.halo.style.strokeWidth = w ? `${w + 14}px` : '';
      g.edge.style.strokeWidth = w && kind === 'tube' ? `${w + 2}px` : '';
      // A printed tube reads as a cylinder: a soft shade along one side, a highlight along the other
      // (light from the upper left), and clamp rings at both ends in the joints' colour.
      let caps = '', capHi = '', shade = '', shine = '';
      if (kind === 'tube' && w) {
        const off = (k, a, b) => {
          let out = '';
          for (let i = a; i <= b; i++) {
            const p = pts[i], q = pts[Math.min(pts.length - 1, i + 1)], o = pts[Math.max(0, i - 1)];
            let tx = q[0] - o[0], ty = q[1] - o[1];
            const n = Math.hypot(tx, ty) || 1; tx /= n; ty /= n;
            out += `${i === a ? 'M' : 'L'}${(p[0] - ty * k).toFixed(1)} ${(p[1] + tx * k).toFixed(1)}`;
          }
          return out;
        };
        const last = pts.length - 1;
        shade = off(w * 0.27, 2, last - 2);
        shine = off(-w * 0.24, 2, last - 2);
        const ring = (i, j, half) => {
          const p = pts[i], q = pts[j], dx = q[0] - p[0], dy = q[1] - p[1], len = Math.hypot(dx, dy) || 1, nx = -dy / len * half, ny = dx / len * half;
          return `M${(p[0] - nx).toFixed(1)} ${(p[1] - ny).toFixed(1)}L${(p[0] + nx).toFixed(1)} ${(p[1] + ny).toFixed(1)}`;
        };
        caps = ring(1, 2, w / 2 + 3) + ring(last - 1, last - 2, w / 2 + 3);
        capHi = ring(1, 2, w / 2 + 1) + ring(last - 1, last - 2, w / 2 + 1);
      }
      g.shade.setAttribute('d', shade); g.shine.setAttribute('d', shine);
      g.shade.style.strokeWidth = w ? `${(w * 0.22).toFixed(1)}px` : '';
      g.shine.style.strokeWidth = w ? `${(w * 0.13).toFixed(1)}px` : '';
      g.caps.setAttribute('d', caps); g.capHi.setAttribute('d', capHi);
      // Leader from a tube's tag to the tube (direct links have no tag).
      if (it && kind === 'tube') {
        const r = L.mods.get(uid);
        const cy = r.top + r.h / 2;
        let best = pts[0];
        for (const p of pts) if (Math.abs(p[1] - cy) < Math.abs(best[1] - cy)) best = p;
        const x0 = L.colL + 4, x1 = best[0] - (w ? w / 2 + 4 : 8);
        if (x1 - x0 > 4) { dims += `M${x0.toFixed(1)} ${cy.toFixed(1)}H${x1.toFixed(1)}`; ticks += `M${x0.toFixed(1)} ${(cy - 3.5).toFixed(1)}v7M${x1.toFixed(1)} ${(cy - 3.5).toFixed(1)}v7`; }
      }
    }
    for (const [uid, g] of this._paths) if (!seen.has(uid)) { g.el.remove(); this._paths.delete(uid); }
    // Leaders from the joint tags (and base / end effector) to their nodes.
    for (const [uid, r] of L.mods) {
      const m = this.rows.get(uid);
      if (!m || !m.glyph || !m.tag) continue;
      const cy = m.item.kind === 'base' ? r.top + r.h / 2 : r.top + r.h / 2;
      const x0 = r.cx + m.gw / 2 + 5, x1 = L.colR - 4;
      if (x1 - x0 > 4) leaders += `M${x0.toFixed(1)} ${cy.toFixed(1)}H${x1.toFixed(1)}`;
    }
    this.leaders.setAttribute('d', leaders);
    this.dimLeaders.setAttribute('d', dims);
    this.dimTicks.setAttribute('d', ticks);
    this._drawDropTargets(L);
  }

  // ---- the view: pan and zoom the whole diagram ------------------------------

  _fitFor(L, vw, vh) {
    const b = this._bounds(L);
    const narrow = vw < 520;
    const ph = this.palette.offsetHeight;
    if (ph !== this._palH) { this._palH = ph; this.pane.style.setProperty('--pal-h', `${ph}px`); }
    const top = ph + 22, side = narrow ? 14 : 28;
    const bottom = Math.max(54, this._legendReserve || 0);
    const bw = b.x1 - b.x0, bh = b.y1 - b.y0;
    const simple = this.lod === 'simple';
    const cap = simple ? SIMPLE_MAX_K : narrow ? 1.05 : DETAIL_FIT_K;
    let aw = Math.max(40, vw - 2 * side), ah = Math.max(40, vh - top - bottom);
    const kFull = Math.max(ZOOM_MIN, Math.min(cap, aw / bw, ah / bh));
    // An open menu takes its side (desktop) or the bottom (phone): fit the arm into what is left,
    // but never much smaller than without it; then keep the selected module's side in view.
    let sheetSide = null;
    if (!this.sheet.hidden) {
      const vr = this.stageWrap.getBoundingClientRect(), sr = this.sheet.getBoundingClientRect();
      if (sr.width < vw * 0.8) { aw = Math.max(40, sr.left - vr.left - 2 * side); sheetSide = 'right'; }
      else { ah = Math.max(40, sr.top - vr.top - top - 10); sheetSide = 'bottom'; }
    }
    let k = Math.max(ZOOM_MIN, Math.min(cap, aw / bw, ah / bh));
    if (sheetSide) k = Math.max(k, Math.min(0.9 * kFull, kFull));
    if (simple) k = Math.min(k, SIMPLE_MAX_K);
    const sel0 = (this._items_ || []).find((it) => it.id === this.selected);
    let tx = side + (aw - bw * k) / 2 - b.x0 * k, ty = top + (ah - bh * k) / 2 - b.y0 * k;
    const sel = sheetSide ? sel0 : null;
    const r = sel && L.mods.get(sel.uid);
    if (r && bw * k > aw) {
      const leftSide = sel.kind === 'link';
      tx = leftSide ? side - b.x0 * k : side + aw - b.x1 * k;
    }
    if (r && bh * k > ah) ty = top + ah / 2 - (r.top + r.h / 2) * k;
    // The legend (bottom right) only costs room when the framed arm would run under it.
    if (!this._fitNoLegend && this.legend.classList.contains('is-open')) {
      const vr = this.stageWrap.getBoundingClientRect(), lr = this.legend.getBoundingClientRect();
      const lx = lr.left - vr.left, ly = lr.top - vr.top;
      if (ly > vh / 2 && b.x1 * k + tx > lx - 8 && b.y1 * k + ty > ly - 8 && lr.height) {
        this._fitNoLegend = true;
        try {
          this._legendReserve = vh - ly + 10;
          return this._fitFor(L, vw, vh);
        } finally { this._fitNoLegend = false; this._legendReserve = 0; }
      }
    }
    return { k, tx, ty };
  }

  /** Hovered joint (or, with none hovered, the joint whose menu is open) -> the 3D view highlights its axis. */
  _hoverJoint(j) {
    this._hoverJ = j;
    const sel = this._sel();
    const target = j || (sel && sel.kind === 'joint' ? sel.index : null);
    if (target === this._hlJ) return;
    this._hlJ = target;
    if (this.opts.onJointHover) this.opts.onJointHover(target);
  }

  /** Simple (the bare arm) or Detail (every module's tag); refit = also frame the arm for that level. */
  setLod(lod, { refit = false } = {}) {
    if (lod !== 'simple' && lod !== 'detail') return;
    const changed = lod !== this.lod;
    this.lod = lod;
    this._applyLod();
    if (refit) this.fitView(true);
    else if (changed && this.autoFit) this.fitView(true);
    this._lodAnchor = refit && this._shown ? this._fitFor(this._shown, this.stageWrap.clientWidth, this.stageWrap.clientHeight).k : null;
  }

  _applyLod() {
    this.pane.classList.toggle('lod-simple', this.lod === 'simple');
    this.pane.classList.toggle('lod-detail', this.lod === 'detail');
    for (const [id, b] of Object.entries(this.lodBtns)) { b.classList.toggle('is-on', id === this.lod); b.setAttribute('aria-checked', String(id === this.lod)); }
  }

  /** Zoom-driven switch with hysteresis. */
  _lodForZoom(k) {
    const a = this._lodAnchor;
    if (this.lod === 'simple' && k > Math.max(LOD_OUT, a ? a * 1.12 : 0)) this.setLod('detail');
    else if (this.lod === 'detail' && k < Math.min(LOD_IN, a ? a * 0.88 : Infinity)) this.setLod('simple');
  }

  /** Fit the whole arm in view (and follow it again on later edits). */
  fitView(animate = false) {
    this.autoFit = true;
    if (!this._shown) return;
    const V = this._fitFor(this._shown, this.stageWrap.clientWidth, this.stageWrap.clientHeight);
    this._animateView(V, animate);
  }

  _animateView(V, animate) {
    cancelAnimationFrame(this._vraf);
    if (!animate || this._reduced.matches) { this._setView(V); return; }
    const V0 = { ...this.view }, t0 = performance.now();
    const step = (now) => {
      const u = Math.min(1, (now - t0) / 340), e = 1 - Math.pow(1 - u, 3);
      this._setView({ tx: lerp(V0.tx, V.tx, e), ty: lerp(V0.ty, V.ty, e), k: lerp(V0.k, V.k, e) });
      if (u < 1) this._vraf = requestAnimationFrame(step);
    };
    this._vraf = requestAnimationFrame(step);
  }

  _setView(V) {
    this.view = { tx: V.tx, ty: V.ty, k: V.k };
    this.stage.style.transform = `translate(${V.tx.toFixed(2)}px, ${V.ty.toFixed(2)}px) scale(${V.k.toFixed(4)})`;
    // The dotted canvas moves with the diagram, so panning reads as moving the sheet, not the arm.
    const g = 16 * V.k;
    this.stageWrap.style.backgroundSize = `${g.toFixed(2)}px ${g.toFixed(2)}px`;
    this.stageWrap.style.backgroundPosition = `${(V.tx % g).toFixed(2)}px ${(V.ty % g).toFixed(2)}px`;
    const lk = String(Math.round(Math.min(1.6, Math.max(0.7, 1.05 / V.k)) * 20) / 20);   // simple labels keep ~13 px on screen
    if (lk !== this._lodK) { this._lodK = lk; this.pane.style.setProperty('--lod-k', lk); }
    const ts = tagScale(V.k);
    if (ts !== this._tagS) { this._tagS = ts; if (this._shown) this._apply(this._shown); }
    const pct = `${Math.round(V.k * 100)}%`;
    if (this.zoomLabel.textContent !== pct) this.zoomLabel.textContent = pct;
    this.fitBtn.classList.toggle('is-auto', this.autoFit);
  }

  /** Zoom by f around a point in viewport px (default: the centre). */
  _zoomBy(f, px, py, animate = true) {
    const vw = this.stageWrap.clientWidth, vh = this.stageWrap.clientHeight;
    if (px === undefined) { px = vw / 2; py = vh / 2; }
    const V = this.view, k = Math.max(ZOOM_MIN, Math.min(ZOOM_MAX, V.k * f));
    this.autoFit = false;
    this._lodForZoom(k);   // decided for where the zoom ends, as Robo Canvas does
    this._animateView({ k, tx: px - ((px - V.tx) * k) / V.k, ty: py - ((py - V.ty) * k) / V.k }, animate);
  }

  _bindViewport() {
    const vp = this.stageWrap;
    const ptrs = new Map();
    let pan = null, pinch = null, moved = false, downOnEmpty = false;
    const local = (e) => { const r = vp.getBoundingClientRect(); return [e.clientX - r.left, e.clientY - r.top]; };
    const startPan = () => {
      const [p] = [...ptrs.values()];
      pan = p ? { x: p.x, y: p.y, tx: this.view.tx, ty: this.view.ty } : null;
    };
    vp.addEventListener('pointerdown', (e) => {
      if (e.target.closest('.mod')) return;          // modules handle their own pointer
      if (e.pointerType === 'mouse' && e.button !== 0) return;
      vp.setPointerCapture(e.pointerId);
      ptrs.set(e.pointerId, { x: e.clientX, y: e.clientY });
      if (ptrs.size === 1) { moved = false; downOnEmpty = true; startPan(); }
      if (ptrs.size === 2) {
        const [a, b] = [...ptrs.values()];
        const r = vp.getBoundingClientRect();
        pinch = { d: Math.hypot(a.x - b.x, a.y - b.y) || 1, k: this.view.k, tx: this.view.tx, ty: this.view.ty, mx: (a.x + b.x) / 2 - r.left, my: (a.y + b.y) / 2 - r.top };
        pan = null;
      }
    });
    vp.addEventListener('pointermove', (e) => {
      const p = ptrs.get(e.pointerId);
      if (!p) return;
      p.x = e.clientX; p.y = e.clientY;
      if (pinch && ptrs.size >= 2) {
        const [a, b] = [...ptrs.values()];
        const r = vp.getBoundingClientRect();
        const mx = (a.x + b.x) / 2 - r.left, my = (a.y + b.y) / 2 - r.top;
        const k = Math.max(ZOOM_MIN, Math.min(ZOOM_MAX, (pinch.k * Math.hypot(a.x - b.x, a.y - b.y)) / pinch.d));
        // The world point under the first midpoint stays under the current one.
        const wx = (pinch.mx - pinch.tx) / pinch.k, wy = (pinch.my - pinch.ty) / pinch.k;
        this.autoFit = false;
        moved = true;
        cancelAnimationFrame(this._vraf);
        this._setView({ k, tx: mx - wx * k, ty: my - wy * k });
        this._lodForZoom(k);
      } else if (pan) {
        const dx = e.clientX - pan.x, dy = e.clientY - pan.y;
        if (!moved && Math.hypot(dx, dy) < 4) return;
        if (!moved) { moved = true; vp.classList.add('is-panning'); }
        this.autoFit = false;
        cancelAnimationFrame(this._vraf);
        this._setView({ k: this.view.k, tx: pan.tx + dx, ty: pan.ty + dy });
      }
    });
    const up = (e) => {
      if (!ptrs.has(e.pointerId)) return;
      ptrs.delete(e.pointerId);
      if (ptrs.size < 2) pinch = null;
      if (ptrs.size === 1) startPan();
      if (ptrs.size === 0) {
        vp.classList.remove('is-panning');
        if (!moved && downOnEmpty && e.type === 'pointerup' && this.selected) this.select(null);   // a click on empty space closes the menu
        pan = null;
        downOnEmpty = false;
      }
    };
    vp.addEventListener('pointerup', up);
    vp.addEventListener('pointercancel', up);
    // The viewport clips; the browser may still scroll it to show a focused module. Undo that
    // and pan the view instead, so the world transform stays the only offset.
    for (const el of [vp, this.pane]) {
      el.addEventListener('scroll', () => {
        const dx = el.scrollLeft, dy = el.scrollTop;
        if (!dx && !dy) return;
        el.scrollLeft = 0; el.scrollTop = 0;
        if (el === vp) { this.autoFit = false; this._setView({ k: this.view.k, tx: this.view.tx - dx, ty: this.view.ty - dy }); }
      });
    }
    vp.addEventListener('focusin', (e) => {
      if (!e.target.closest('.mod')) return;
      const vr = vp.getBoundingClientRect(), r = e.target.getBoundingClientRect(), m = 24;
      const top = vr.top + this.palette.offsetHeight + 20;
      const dx = r.left < vr.left + m ? vr.left + m - r.left : r.right > vr.right - m ? vr.right - m - r.right : 0;
      const dy = r.top < top ? top - r.top : r.bottom > vr.bottom - 56 ? vr.bottom - 56 - r.bottom : 0;
      if (dx || dy) { this.autoFit = false; this._animateView({ k: this.view.k, tx: this.view.tx + dx, ty: this.view.ty + dy }, true); }
    });
    // A plain wheel scrolls the page; only Ctrl/Cmd + wheel (and a trackpad pinch, which the browser sends as
    // ctrl+wheel) zooms the canvas, so the page never gets trapped here. A plain wheel shows a short hint.
    const hint = document.createElement('div');
    hint.className = 'lc-zoom-hint'; hint.setAttribute('aria-hidden', 'true');
    hint.textContent = /Mac|iPhone|iPad/.test(navigator.platform) ? 'Hold ⌘ and scroll to zoom' : 'Hold Ctrl and scroll to zoom';
    vp.appendChild(hint);
    let hintTimer = 0;
    vp.addEventListener('wheel', (e) => {
      if (!(e.ctrlKey || e.metaKey)) {
        hint.classList.add('is-on'); clearTimeout(hintTimer);
        hintTimer = setTimeout(() => hint.classList.remove('is-on'), 1200);
        return;
      }
      e.preventDefault();
      hint.classList.remove('is-on');
      const [px, py] = local(e);
      // Trackpad pinch: ctrl+wheel with small deltas; a mouse wheel with Ctrl held: large steps.
      const dy = e.deltaMode === 1 ? e.deltaY * 16 : e.deltaY;
      const f = Math.exp(-dy * (Math.abs(dy) < 40 ? 0.012 : 0.0016));
      this._zoomBy(f, px, py, false);
    }, { passive: false });
  }

  /** Pan (gently) so the selected module is not hidden under the menu. */
  _revealSelected() {
    const m = [...this.rows.values()].find((x) => x.item.id === this.selected);
    if (!m || this.sheet.hidden) return;
    const vr = this.stageWrap.getBoundingClientRect(), sr = this.sheet.getBoundingClientRect();
    const parts = [m.glyph, m.tag, m.hit].filter(Boolean).map((e) => e.getBoundingClientRect());
    const box = { l: Math.min(...parts.map((r) => r.left)), r: Math.max(...parts.map((r) => r.right)), t: Math.min(...parts.map((r) => r.top)), b: Math.max(...parts.map((r) => r.bottom)) };
    const bottomSheet = sr.width > vr.width * 0.8;
    let dx = 0, dy = 0;
    if (bottomSheet) {
      if (box.b > sr.top - 12) dy = sr.top - 12 - box.b;
      if (box.t + dy < vr.top + 60) dy = vr.top + 60 - box.t;
    } else {
      if (box.r > sr.left - 16) dx = sr.left - 16 - box.r;
      if (box.l + dx < vr.left + 12) dx = vr.left + 12 - box.l;
    }
    if (Math.abs(dx) < 1 && Math.abs(dy) < 1) return;
    this.autoFit = false;
    this._animateView({ k: this.view.k, tx: this.view.tx + dx, ty: this.view.ty + dy }, true);
  }

  // ---- status on the modules ---------------------------------------------------

  _renderChainStatus() {
    const b = this.build;
    const err = b.status === 'error' ? b.error : null;
    const warn = new Map();
    const add = (id, text) => { if (id) warn.set(id, [...new Set([...(warn.get(id) || []), text])]); };
    if (b.status === 'ok' && b.collisions) {
      for (const [p, q] of b.collisions.pairs) {
        const a = nodeOfBody(p), c = nodeOfBody(q);
        add(a, `Touches ${labelOf(c === null ? 'table' : c)} at rest`);
        add(c, `Touches ${labelOf(a === null ? 'table' : a)} at rest`);
      }
      for (const body of b.collisions.below) add(nodeOfBody(body), 'Below the table top at rest');
    }
    this._status = new Map();
    for (const m of this.rows.values()) {
      const id = m.item.id;
      const isErr = !!(err && ((err.kind === 'joint' && id === `j${err.index}`) || (err.kind === 'link' && id === `l${err.index}`)));
      const msg = isErr ? `${err.message}. The 3D view keeps the last arm that built.` : warn.has(id) ? `${warn.get(id).join('; ')}.` : '';
      if (msg) this._status.set(id, { cls: isErr ? 'error' : 'warn', msg });
      m.el.classList.toggle('has-error', isErr);
      m.el.classList.toggle('has-warn', !isErr && warn.has(id));
      m.el.classList.toggle('is-selected', this.selected === id);
      if (m.seam) { m.el.classList.toggle('near-sel', this.selected === `j${m.item.index}` || this.selected === `j${m.item.index + 1}`); continue; }
      if (m.tag && m.item.kind !== 'link') m.tag.title = msg;
      else if (m.tag && msg) m.tag.title = msg;
      if (m.tag && m.item.kind !== 'add') m.tag.setAttribute('aria-expanded', String(this.selected === id));
    }
    if (err && err.kind === 'arm') this.paletteNote.textContent = `${err.message}.`;
    if (this._shown) this._draw(this._shown);
    if (this._sheet) this._renderSheet();
  }

  /** A short-lived hint line in the menu (e.g. a typed value was clamped). */
  _hint(id, msg) {
    const line = this.selected === id && this._sheet ? this._sheet.hint : this.paletteNote;
    line.textContent = msg;
    clearTimeout(this._hintT);
    this._hintT = setTimeout(() => { line.textContent = ''; this._renderPalette(); }, 4000);
  }

  _contactSentences() {
    const c = this.build.collisions || { pairs: [], below: [] };
    const out = c.pairs.map(([p, q]) => {
      const a = nodeOfBody(p), b = nodeOfBody(q);
      return `${labelOf(a === null ? 'table' : a)} touches ${labelOf(b === null ? 'table' : b)}`;
    });
    if (c.below.length) out.push(`${labelOf(nodeOfBody(c.below[0]))} is below the table top`);
    return out;
  }

  // --------------------------------------------------------- selection etc.

  _sel() {
    const id = this.selected;
    if (!id) return null;
    if (id === 'base' || id === 'ee') return { kind: id };
    const m = /^([jl])(\d+)$/.exec(id);
    if (!m) return null;
    const index = Number(m[2]);
    if (m[1] === 'j') return index <= this.n ? { kind: 'joint', index, data: this.state.joints[index - 1] } : null;
    return index < this.n ? { kind: 'link', index, data: this.state.links[index - 1] } : null;
  }

  select(id, { focus = false } = {}) {
    if (id && !(this._items_ || []).some((it) => it.id === id && it.kind !== 'add')) id = null;
    const was = this.selected;
    this.selected = id;
    this._renderPalette();
    this._renderChainStatus();
    this._renderSheet();
    if (this._shown) this._draw(this._shown);
    const m = id && [...this.rows.values()].find((x) => x.item.id === id);
    if (m && focus && m.tag) m.tag.focus({ preventScroll: true });
    if (!id && was) {
      // Back to the module that had the menu, so keyboard users keep their place.
      const prev = [...this.rows.values()].find((x) => x.item.id === was);
      if (prev && prev.tag && this.sheet.contains(document.activeElement)) prev.tag.focus({ preventScroll: true });
    }
    this._hoverJoint(this._hoverJ);
    if (!!id !== !!was && this.autoFit) this.fitView(true);   // make room for the menu, or take it back
    else if (id && id !== was) requestAnimationFrame(() => this._revealSelected());
  }

  _bindKeys() {
    document.addEventListener('keydown', (e) => {
      if (isTyping(e.target)) return;
      const mod = e.ctrlKey || e.metaKey;
      const k = e.key.toLowerCase();
      if (mod && !e.altKey && k === 'z') { e.preventDefault(); if (e.shiftKey) this.redo(); else this.undo(); return; }
      if (mod && !e.altKey && k === 'y') { e.preventDefault(); this.redo(); return; }
      if (mod || e.altKey) return;
      if (e.key === 'Escape') {
        if (!this.exportMenu.hidden) { this._toggleExport(false); this.exportBtn.focus(); return; }
        if (this.selected) { e.preventDefault(); this.select(null); }
        return;
      }
      if (e.target.closest && e.target.closest('.val, .dial, .pv-svg')) return;   // those handle their own keys
      const inDemo = this.pane.contains(document.activeElement) || this.bar.contains(document.activeElement) || this.selected;
      if (!inDemo && k !== 'a' && k !== 'f') return;
      const sel = this._sel();
      if ((e.key === 'Delete' || e.key === 'Backspace') && sel && sel.kind === 'joint') { e.preventDefault(); this.deleteJoint(sel.index); return; }
      if (e.key === 'ArrowUp' || e.key === 'ArrowDown') {
        const order = this._items_.filter((it) => it.kind !== 'add' && !(it.kind === 'link' && this.state.links[it.index - 1].kind === 'direct')).map((it) => it.id);
        if (!this.selected && !this.pane.contains(document.activeElement)) return;
        const i = order.indexOf(this.selected);
        const next = i < 0 ? (e.key === 'ArrowUp' ? order[0] : order[order.length - 1]) : order[Math.max(0, Math.min(order.length - 1, i + (e.key === 'ArrowUp' ? 1 : -1)))];
        e.preventDefault();
        this.select(next, { focus: true });
        return;
      }
      if (k === 'f' && !e.repeat) { e.preventDefault(); this.fitView(true); return; }
      if (k === 'a' && !e.repeat) { e.preventDefault(); this.insertJoint('orthogonal', this._insertPos()); return; }
      if (k === 't' && sel && sel.kind === 'link') { e.preventDefault(); this.setLinkKind(sel.index, sel.data.kind === 'tube' ? 'direct' : 'tube'); return; }
      if (k === 't' && sel && sel.kind === 'joint' && sel.index < this.n) { e.preventDefault(); const l = this.state.links[sel.index - 1]; this.setLinkKind(sel.index, l.kind === 'tube' ? 'direct' : 'tube', { keepSelection: true }); return; }
      if (k === 'i' && sel && sel.kind === 'joint') { e.preventDefault(); this.setJointType(sel.index, sel.data.type === 'inline' ? 'orthogonal' : 'inline'); }
    });
  }

  /** Where a clicked joint chip goes: above the selected joint / into the selected link / on top. */
  _insertPos() {
    const sel = this._sel();
    if (sel && (sel.kind === 'joint' || sel.kind === 'link')) return sel.index + 1;
    return this.n + 1;
  }

  // -------------------------------------------------------- drag and drop

  /**
   * Drag a module from the palette onto the arm. Targets are found by geometry in world coordinates, so they
   * work at any zoom or pan, with a mouse or a finger:
   *   joint   between any two joints (or above the last): the chain opens a gap there; drop inserts it.
   *           Onto a joint of the other type: switches that joint.
   *   tube    onto a seam between two bolted joints: puts a tube there; onto a tube: swaps straight / bent.
   *   direct  onto a tube: bolts the joints straight together.
   */
  _bindChip(el, id, kind) {
    let start = null, ghost = null;
    const onMove = (e) => {
      if (!start) return;
      if (!ghost) {
        if (Math.hypot(e.clientX - start.x, e.clientY - start.y) < 6) return;
        ghost = h('div', { class: `drag-ghost chip-${id}` }, el.querySelector('.chip-glyph').cloneNode(true), h('span', { text: el.querySelector('.chip-label').textContent }));
        document.body.append(ghost);
        this.pane.classList.add('is-dragging', `drag-${kind}`, `drag-${id}`);
        this._drag = { kind, id, active: null };
        this.select(null);
        if (this._shown) this._draw(this._shown);
      }
      ghost.style.transform = `translate(${e.clientX + 10}px, ${e.clientY - 34}px)`;
      this._dragOver(e.clientX, e.clientY);
    };
    const end = (cancel) => {
      window.removeEventListener('pointermove', onMove);
      window.removeEventListener('pointerup', onUp);
      window.removeEventListener('pointercancel', onCancel);
      const dragged = !!ghost;
      if (ghost) ghost.remove();
      ghost = null;
      start = null;
      this.pane.classList.remove('is-dragging', `drag-${kind}`, `drag-${id}`);
      const t = this._drag && this._drag.active;
      this._drag = null;
      const hadGap = this._gap;
      this._gap = null;
      if (dragged) el._suppressClick = true;
      if (!cancel && dragged && t) this._dropOn(t, kind, id);
      else if (hadGap) { this._animNext = true; this._layout(true); }
      else if (this._shown) this._draw(this._shown);
    };
    const onUp = () => end(false);
    const onCancel = () => end(true);
    el.addEventListener('pointerdown', (e) => {
      if (el.disabled || (e.pointerType === 'mouse' && e.button !== 0)) return;
      start = { x: e.clientX, y: e.clientY };
      window.addEventListener('pointermove', onMove);
      window.addEventListener('pointerup', onUp);
      window.addEventListener('pointercancel', onCancel);
    });
    el.addEventListener('click', () => {
      if (el._suppressClick) { el._suppressClick = false; return; }
      this._chipClick(id, kind);
    });
  }

  /** Every place the dragged module could go, in world coordinates of layout L. */
  _dropTargets(L) {
    const d = this._drag;
    if (!d || !L) return [];
    const items = this._items_, out = [];
    const at = (it) => it && L.mods.get(it.uid);
    const linkPts = (it) => L.links.get(it.uid);
    if (d.kind === 'joint') {
      if (this.n < MAX_JOINTS) {
        for (let p = 2; p <= this.n + 1; p++) {
          // A new joint p sits on top of the link below it (or on JN, below the end effector).
          const below = p <= this.n ? items.find((it) => it.kind === 'link' && it.index === p - 1) : items.find((it) => it.kind === 'joint' && it.index === this.n);
          const r = at(below);
          if (!r) continue;
          const x = below.kind === 'link' ? linkPts(below)[SAMPLES - 1][0] : r.cx;
          const open = this._gap === p, top = p === this.n + 1;
          out.push({ act: 'insert', pos: p, x, y: r.top - (open ? GAP_H / 2 : top ? WRIST_H / 2 : 0), r: open ? 13 : 8.5 });
        }
      }
      for (const it of items) {
        if (it.kind !== 'joint' || it.index === 1 || this.state.joints[it.index - 1].type === d.id) continue;
        const r = at(it);
        out.push({ act: 'retype', j: it.index, x: r.cx, y: r.top + r.h / 2, r: r.h / 2 + 6, ring: true });
      }
    } else {
      for (const it of items) {
        if (it.kind !== 'link') continue;
        const l = this.state.links[it.index - 1], pts = linkPts(it), mid = pts[Math.floor(SAMPLES / 2)];
        if (d.id === 'tube' && l.kind === 'direct') out.push({ act: 'kind', k: it.index, x: pts[0][0], y: pts[0][1] - DIRECT_H / 2, r: 8.5 });
        else if (d.id === 'tube' && l.kind === 'tube') out.push({ act: 'shape', k: it.index, x: mid[0], y: mid[1], r: 15, ring: true });
        else if (d.id === 'direct' && l.kind === 'tube') out.push({ act: 'kind', k: it.index, x: mid[0], y: mid[1], r: 15, ring: true });
      }
    }
    return out;
  }

  _dragOver(cx, cy) {
    const d = this._drag;
    const vr = this.stageWrap.getBoundingClientRect();
    let best = null;
    if (cx >= vr.left && cx <= vr.right && cy >= vr.top && cy <= vr.bottom) {
      const { tx, ty, k } = this.view;
      let bd = Infinity;
      for (const t of this._dropTargets(this._shown)) {
        const sx = vr.left + tx + t.x * k, sy = vr.top + ty + t.y * k;
        // Rings (change a part) measure to their edge but yield to "+" targets (add a part) nearby.
        const dist = t.ring ? Math.max(0, Math.hypot(cx - sx, cy - sy) - t.r * k) + 12 : Math.hypot(cx - sx, cy - sy);
        if (dist < 34 && dist < bd) { bd = dist; best = t; }
      }
    }
    const key = (t) => (t ? `${t.act}:${t.pos ?? t.j ?? t.k}` : '');
    if (key(best) === key(d.active)) return;
    d.active = best;
    const gap = best && best.act === 'insert' ? best.pos : null;
    if (gap !== this._gap) { this._gap = gap; this._layout(true); }
    else if (this._shown) this._draw(this._shown);
  }

  _drawDropTargets(L) {
    const layer = this.dropLayer;
    const d = this._drag;
    if (!d) { if (layer.isConnected) layer.replaceChildren(); layer.remove(); return; }
    if (!layer.isConnected) this.dropSvg.append(layer);
    const act = d.active;
    const same = (t) => act && t.act === act.act && (t.pos ?? t.j ?? t.k) === (act.pos ?? act.j ?? act.k);
    layer.replaceChildren(...this._dropTargets(L).map((t) => {
      const on = same(t);
      if (t.ring) return s('circle', { class: `dt-ring${on ? ' is-on' : ''}`, cx: t.x, cy: t.y, r: t.r });
      const g = s('g', { class: `dt-plus${on ? ' is-on' : ''}`, transform: `translate(${t.x.toFixed(1)} ${t.y.toFixed(1)})` },
        s('circle', { r: t.r }), s('path', { d: `M${-t.r * 0.45} 0H${t.r * 0.45}M0 ${-t.r * 0.45}V${t.r * 0.45}` }));
      return g;
    }));
  }

  _dropOn(t, kind, id) {
    if (t.act === 'insert') this.insertJoint(id, t.pos);
    else if (t.act === 'retype') this.setJointType(t.j, id);
    else if (t.act === 'kind') this.setLinkKind(t.k, id, { keepSelection: id === 'direct' });
    else if (t.act === 'shape') {
      const l = this.state.links[t.k - 1], straight = TUBE_SHAPES.straight;
      const isStraight = l.theta === straight.theta && l.end.every((v, i) => Math.abs(v - straight.end[i]) < 1e-9);
      const sh = isStraight ? TUBE_SHAPES.bent : straight;
      this._tryEdit((st) => { st.links[t.k - 1].end = sh.end.slice(); st.links[t.k - 1].theta = sh.theta; }, { key: `shape-${t.k}`, select: `l${t.k}` });
    }
  }

  _chipClick(id, kind) {
    const sel = this._sel();
    if (kind === 'joint') { this.insertJoint(id, this._insertPos()); return; }
    // A link module acts on the selected link, or on the link above the selected joint.
    const k = sel && sel.kind === 'link' ? sel.index : sel && sel.kind === 'joint' && sel.index < this.n ? sel.index : null;
    if (k) { this.setLinkKind(k, id, { keepSelection: sel.kind === 'joint' }); return; }
    this.pane.classList.add('hint-links');
    clearTimeout(this._hintTimer);
    this._hintTimer = setTimeout(() => { this.pane.classList.remove('hint-links'); this._renderPalette(); }, 1800);
    this.paletteNote.textContent = id === 'tube' ? 'Drag the tube between two joints, or select a joint first.' : 'Drag it onto a tube, or select a joint first.';
  }
}

// ---------------------------------------------------------------------------
// In-card controls
// ---------------------------------------------------------------------------

/**
 * A number you can scrub (drag sideways; Shift snaps to `snap`), type (click,
 * or Enter when focused) or nudge (arrow keys; Shift x5). Values are clamped
 * to `bounds`; a typed value that was clamped says so through onHint.
 * onInput(value, gestureId|null) returns the applied value, or null if the
 * edit was refused. Returns { el, set(v), setKey(k) }.
 */
function scrub(o) {
  const num = h('span', { class: 'val-num' });
  const el = h('span', { class: `val${o.big ? ' val-big' : ''}`, tabindex: '0', role: 'spinbutton', 'aria-label': o.label },
    o.prefix ? h('span', { class: 'val-pre', text: o.prefix }) : null, num, o.unit && !o.hideUnit ? h('span', { class: 'val-unit', text: o.unit }) : null);
  let v = o.value, key = o.key, editing = false;
  const fmt = (x) => (o.digits === 1 ? String(round(x, 1)) : Number(x).toFixed(o.digits));
  const title = () => `${key}${o.bounds ? `, ${o.bounds[0]} to ${o.bounds[1]}${o.unit === '°' ? '°' : ` ${o.unit}`} (${o.boundsNote})` : ' (no bound)'}. Drag to scrub, click to type, arrows to nudge; Shift snaps`;
  const render = () => { if (!editing) num.textContent = fmt(v); el.setAttribute('aria-valuenow', String(v)); el.title = title(); };
  if (o.bounds) { el.setAttribute('aria-valuemin', String(o.bounds[0])); el.setAttribute('aria-valuemax', String(o.bounds[1])); }
  render();
  const apply = (nv, g) => {
    const c = o.onInput(nv, g);
    if (c !== null && c !== undefined) { v = c; render(); }
    return c;
  };
  el.addEventListener('pointerdown', (e) => {
    if (editing || e.button !== 0) return;
    e.preventDefault();
    el.setPointerCapture(e.pointerId);
    const x0 = e.clientX, v0 = v, g = performance.now();
    let moved = false;
    const move = (ev) => {
      const dx = ev.clientX - x0;
      if (!moved && Math.abs(dx) < 3) return;
      moved = true;
      el.classList.add('is-scrubbing');
      let nv = v0 + Math.round(dx / 3) * o.step;
      if (ev.shiftKey) nv = snapTo(nv, o.snap);
      nv = clampTo(round(nv, 6), o.bounds);
      el.classList.toggle('at-limit', !!o.bounds && (nv === o.bounds[0] || nv === o.bounds[1]));
      if (nv !== v) apply(nv, g);
    };
    const up = () => {
      el.removeEventListener('pointermove', move);
      el.removeEventListener('pointerup', up);
      el.classList.remove('is-scrubbing', 'at-limit');
      if (!moved) edit();
    };
    el.addEventListener('pointermove', move);
    el.addEventListener('pointerup', up);
  });
  el.addEventListener('keydown', (e) => {
    if (editing) return;
    if (e.key === 'Enter') { e.preventDefault(); edit(); return; }
    const dir = e.key === 'ArrowUp' || e.key === 'ArrowRight' ? 1 : e.key === 'ArrowDown' || e.key === 'ArrowLeft' ? -1 : 0;
    if (!dir) return;
    e.preventDefault(); e.stopPropagation();
    apply(clampTo(round(v + dir * o.step * (e.shiftKey ? 5 : 1), 6), o.bounds), null);
  });
  function edit() {
    editing = true;
    const input = h('input', { type: 'text', inputmode: 'decimal', value: fmt(v), 'aria-label': o.label, spellcheck: 'false', autocomplete: 'off' });
    num.replaceChildren(input);
    el.classList.add('is-editing');
    input.focus();
    input.select();
    let done = false;
    const finish = (commit) => {
      if (done) return;
      done = true;
      const t = input.value.trim().replace('−', '-').replace(',', '.');
      const parsed = /^-?\d*\.?\d+(e-?\d+)?$|^-?\d+\.?$/i.test(t) ? Number(t) : NaN;
      editing = false;
      el.classList.remove('is-editing');
      if (commit && !Number.isFinite(parsed)) {
        o.onHint && o.onHint(`Enter a number for ${o.prefix || 'this value'}; kept ${fmt(v)}.`);
      } else if (commit) {
        const c = clampTo(round(parsed, 6), o.bounds);
        const r = apply(c, null);
        if (r === null || r === undefined) o.onHint && o.onHint(`The builder does not accept ${fmt(c)}; kept ${fmt(v)}.`);
        else if (c !== round(parsed, 6)) o.onHint && o.onHint(`Clamped to ${fmt(c)}: the range is ${o.bounds[0]} to ${o.bounds[1]} (${o.boundsNote}).`);
      }
      render();
      el.focus({ preventScroll: true });
    };
    input.addEventListener('keydown', (e) => {
      e.stopPropagation();
      if (e.key === 'Enter') { e.preventDefault(); finish(true); }
      if (e.key === 'Escape') { e.preventDefault(); finish(false); }
    });
    input.addEventListener('blur', () => finish(true));
  }
  return { el, set: (nv) => { v = nv; render(); }, setKey: (k) => { key = k; render(); } };
}

const lerp = (a, b, t) => a + (b - a) * t;
const ZOOM_MIN = 0.35, ZOOM_MAX = 3;

/** Layout between F (t = 0) and T (t = 1); every link has SAMPLES points, so shapes morph point by point. */
function lerpLayout(F, T, t) {
  const out = { mods: new Map(), links: new Map(), colL: lerp(F.colL, T.colL, t), colR: lerp(F.colR, T.colR, t),
    ground: [lerp(F.ground[0], T.ground[0], t), lerp(F.ground[1], T.ground[1], t)], top: lerp(F.top, T.top, t) };
  for (const [uid, b] of T.mods) {
    const a = F.mods.get(uid) || b;
    out.mods.set(uid, { top: lerp(a.top, b.top, t), h: lerp(a.h, b.h, t), cx: lerp(a.cx, b.cx, t) });
  }
  for (const [uid, b] of T.links) {
    const a = F.links.get(uid) || b;
    out.links.set(uid, b.map((p, i) => [lerp(a[i][0], p[0], t), lerp(a[i][1], p[1], t)]));
  }
  return out;
}

/** Centre-line length of a tube in metres (the curve the builder sweeps). */
function tubeLength(l) {
  const pts = tubeCurve(l, 48);
  let m = 0;
  for (let i = 1; i < pts.length; i++) m += Math.hypot(pts[i][1] - pts[i - 1][1], pts[i][2] - pts[i - 1][2], pts[i][0] - pts[i - 1][0]);
  return m;
}

/** The tube's side view fitted into a box (its card's hero): the body, and a clamp ring at each end. */
function drawTubeMini(svg, l) {
  const B = Number(svg.getAttribute('width')) || 20, pad = B * 0.2;
  const pts = tubeCurve(l, 20).map((p) => [p[1], p[2]]);
  const xs = pts.map((p) => p[0]), zs = pts.map((p) => p[1]);
  const span = Math.max(0.12, Math.max(...xs) - Math.min(...xs), Math.max(...zs) - Math.min(...zs));
  const sc = (B - 2 * pad) / span, cx = (Math.max(...xs) + Math.min(...xs)) / 2, cz = (Math.max(...zs) + Math.min(...zs)) / 2;
  const P = (p) => [B / 2 + (p[0] - cx) * sc, B / 2 - (p[1] - cz) * sc];
  const q = pts.map(P);
  const d = q.map(([x, y], i) => `${i ? 'L' : 'M'}${x.toFixed(1)} ${y.toFixed(1)}`).join('');
  const ring = (a, b) => {
    const dx = b[0] - a[0], dy = b[1] - a[1], n = Math.hypot(dx, dy) || 1, hx = (-dy / n) * B * 0.16, hy = (dx / n) * B * 0.16;
    return `M${(a[0] - hx).toFixed(1)} ${(a[1] - hy).toFixed(1)}L${(a[0] + hx).toFixed(1)} ${(a[1] + hy).toFixed(1)}`;
  };
  svg.replaceChildren(
    s('path', { class: 'tm-body', d, 'stroke-width': (B * 0.15).toFixed(1) }),
    s('path', { class: 'tm-ring', d: ring(q[0], q[1]) + ring(q[q.length - 1], q[q.length - 2]), 'stroke-width': (B * 0.08).toFixed(1) }));
}

/** A length as a dimension label: |-- 0.28 m --| */
function dimLabel() {
  const val = h('span', { class: 'dim-val' });
  return { el: h('span', { class: 'dim' }, h('i', { class: 'dim-l' }), val, h('i', { class: 'dim-r' })), set: (m) => { val.textContent = `${m.toFixed(2)} m`; } };
}

/** Servo size as three pips (lite one, standard two, massive three). */
function sizePips(cls) {
  const n = { lite: 1, standard: 2, massive: 3 }[cls] || 1;
  return h('span', { class: `pips pips-${n}`, title: `${CLASS_LABEL[cls]} servo`, 'aria-hidden': 'true' }, h('i'), h('i'), h('i'));
}

function linkGlyph(kind, size = 24) {
  const svg = s('svg', { class: `glyph link-glyph ${kind}`, width: size, height: size, viewBox: '0 0 24 24', 'aria-hidden': 'true' });
  if (kind === 'tube') {
    const d = 'M12 21 C12 14 7 12 9 7 C10 5 12 4 12 3';
    svg.append(s('path', { class: 'lg-edge', d }), s('path', { class: 'lg-tube', d }), s('line', { class: 'lg-clamp', x1: 8, x2: 16, y1: 21, y2: 21 }), s('line', { class: 'lg-clamp', x1: 8, x2: 16, y1: 3, y2: 3 }));
  } else {
    svg.append(s('line', { class: 'lg-direct', x1: 12, x2: 12, y1: 6, y2: 18 }), s('circle', { class: 'lg-dot', cx: 12, cy: 4.5, r: 2.5 }), s('circle', { class: 'lg-dot', cx: 12, cy: 19.5, r: 2.5 }));
  }
  return svg;
}

function nodeOfBody(name) {
  if (!name || name === '__worldbody__') return null;
  let m = /^joint(\d+)(_fixed)?$/.exec(name);
  if (m) return `j${m[1]}`;
  m = /^tube(\d+)$/.exec(name);
  if (m) return `l${m[1]}`;
  if (name === 'ee_cylinder' || name === 'ps_body') return 'ee';   // the stick's two welded bodies
  if (name === 'lynx_base') return 'base';
  return null;
}
function labelOf(id) {
  if (id === 'table') return 'the table';
  if (id === 'ee') return 'the end effector';
  if (id === 'base') return 'the base';
  const m = /^([jl])(\d+)$/.exec(id || '');
  if (!m) return String(id);
  return m[1] === 'j' ? `J${m[2]}` : `tube ${m[2]}`;
}

function isTyping(el) {
  if (!el) return false;
  if (el.isContentEditable || el.tagName === 'TEXTAREA' || el.tagName === 'SELECT') return true;
  return el.tagName === 'INPUT' && !/^(checkbox|radio|range|button|submit)$/.test(el.type);
}

function download(name, text, type) {
  const url = URL.createObjectURL(new Blob([text], { type }));
  const a = h('a', { href: url, download: name });
  document.body.append(a);
  a.click();
  a.remove();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}

/** The config as a MorphBench morph YAML (MorphConfig.robot_description_dict). */
export function toYaml(cfg) {
  const val = (v) => (Array.isArray(v) ? `[${v.map((x) => (x === null ? 'null' : Array.isArray(x) ? val(x) : String(x))).join(', ')}]` : String(v));
  const lines = [
    '# Lynx morphology from the MorphBench site editor.',
    '# Builder keys; LynxRobotics-v2 load_description(<this file>) fills the rest from the lab arm.',
    `# Made with hardware ${HARDWARE.profile} (${HARDWARE.repository} ${HARDWARE.commit}); these keys describe the arm, not its tool.`,
  ];
  if (Object.keys(cfg).some((k) => /^l\d+_dual_point_distance$/.test(k))) {
    lines.push('# l{k}_dual_point_distance: per-tube handle distance, read by the site builder only;', '# LynxRobotics-v2 reads dual_point_distance.');
  }
  lines.push('MorphConfig:', '  robot_description_dict:');
  for (const [k, v] of Object.entries(cfg)) lines.push(`    ${k}: ${val(v)}`);
  return lines.join('\n') + '\n';
}

// For review tools (icon sheets).
export { motionIcon, jointSymbol };
