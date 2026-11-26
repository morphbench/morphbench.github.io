/**
 * Lynx Robot 3D Viewer with PD Control
 *
 * three.js MJCF viewer: parses MuJoCo XML, builds a matching scene graph, and
 * runs a per-joint PD controller with velocity/acceleration limits identical
 * to test_push_pd_limited.py (kinematic, no contacts / gravity).
 *
 * Globals used: THREE (r128) and THREE.OrbitControls, both vendored in vendor/.
 * Exposes window.MuJoCoViewer, window.MJCFParser, window.PDController.
 *
 * Rendering is on demand: a frame is drawn only when the camera moved, a joint
 * moved, the canvas resized or a model loaded, and never while the viewer is
 * scrolled off screen. An idle page therefore costs (almost) nothing.
 *
 * Geoms follow MuJoCo's display rules: mesh geoms (binary/ASCII STL, with the
 * asset's scale), materials (geom rgba wins, else the material's), rgba alpha 0
 * is invisible, and only geom groups 0 and 1 are shown by default (collision
 * geoms live in groups 2/3). All visible geoms of one body that share a look
 * are merged into a single mesh, so a 100-segment tube is one draw call.
 */

// ---------------------------------------------------------------------------
// MJCF Parser
// ---------------------------------------------------------------------------

class MJCFParser {
  /**
   * Parse an MJCF XML string into { bodies, joints, geoms, actuators, timestep, useRadians }.
   * @param {string} xmlString
   */
  static parse(xmlString) {
    const doc = new DOMParser().parseFromString(xmlString, 'text/xml');
    const mujoco = doc.querySelector('mujoco');
    if (!mujoco) throw new Error('No <mujoco> element found in XML');

    const compiler = mujoco.querySelector('compiler');
    const useRadians = (compiler && compiler.getAttribute('angle')) === 'radian';

    const option = mujoco.querySelector('option');
    const timestep = option ? parseFloat(option.getAttribute('timestep') || '0.002') : 0.002;

    // Assets: mesh files (with scale) and materials, by name.
    const meshes = {};
    const materials = {};
    const asset = mujoco.querySelector('asset');
    if (asset) {
      for (const m of asset.querySelectorAll('mesh')) {
        const sc = MJCFParser._parseFloats(m.getAttribute('scale'));
        meshes[m.getAttribute('name')] = { file: m.getAttribute('file'), scale: sc && sc.length === 3 ? sc : [1, 1, 1] };
      }
      for (const m of asset.querySelectorAll('material')) {
        materials[m.getAttribute('name')] = {
          rgba: MJCFParser._parseFloats(m.getAttribute('rgba')) || [1, 1, 1, 1],
          specular: parseFloat(m.getAttribute('specular') || '0.5'),
          shininess: parseFloat(m.getAttribute('shininess') || '0.5'),
        };
      }
    }

    const bodies = [];
    const joints = [];
    const geoms = [];
    const worldbody = mujoco.querySelector('worldbody');
    if (worldbody) MJCFParser._parseBody(worldbody, null, bodies, joints, geoms, useRadians);

    const actuators = [];
    const actuatorEl = mujoco.querySelector('actuator');
    if (actuatorEl) {
      for (const child of actuatorEl.children) {
        actuators.push({
          type: child.tagName,
          name: child.getAttribute('name') || '',
          joint: child.getAttribute('joint') || '',
          kp: parseFloat(child.getAttribute('kp') || '0'),
          kv: parseFloat(child.getAttribute('kv') || '0'),
          ctrlrange: MJCFParser._parseFloats(child.getAttribute('ctrlrange')),
          forcerange: MJCFParser._parseFloats(child.getAttribute('forcerange')),
        });
      }
    }

    return { bodies, joints, geoms, actuators, meshes, materials, timestep, useRadians };
  }

  static _parseBody(el, parentName, bodies, joints, geoms, useRadians) {
    const ownName = el.getAttribute('name') || '__worldbody__';
    for (const child of el.children) {
      if (child.tagName === 'geom') geoms.push(MJCFParser._parseGeom(child, ownName, useRadians));
    }

    for (const bodyEl of el.children) {
      if (bodyEl.tagName !== 'body') continue;

      const bodyName = bodyEl.getAttribute('name') || `body_${bodies.length}`;
      const body = {
        name: bodyName,
        parent: parentName || '__worldbody__',
        pos: MJCFParser._parseVec3(bodyEl.getAttribute('pos')),
        euler: MJCFParser._parseEuler(bodyEl.getAttribute('euler'), useRadians),
        quat: MJCFParser._parseQuat(bodyEl.getAttribute('quat')),
      };
      bodies.push(body);

      for (const jEl of bodyEl.children) {
        if (jEl.tagName === 'freejoint') { body.isFree = true; continue; } // rendered, not controlled
        if (jEl.tagName !== 'joint') continue;
        const type = jEl.getAttribute('type') || 'hinge';
        if (type === 'free') { body.isFree = true; continue; }
        const range = MJCFParser._parseFloats(jEl.getAttribute('range'));
        joints.push({
          name: jEl.getAttribute('name') || `joint_${joints.length}`,
          body: bodyName,
          type,
          axis: MJCFParser._parseVec3(jEl.getAttribute('axis')) || [0, 0, 1],
          range: range && range.length === 2 ? range : [-Math.PI, Math.PI],
          armature: parseFloat(jEl.getAttribute('armature') || '1.0'),
          damping: parseFloat(jEl.getAttribute('damping') || '0'),
          frictionloss: parseFloat(jEl.getAttribute('frictionloss') || '0'),
          pos: MJCFParser._parseVec3(jEl.getAttribute('pos')),
        });
      }

      MJCFParser._parseBody(bodyEl, bodyName, bodies, joints, geoms, useRadians);
    }
  }

  static _parseGeom(el, bodyName, useRadians) {
    return {
      type: el.getAttribute('type') || 'sphere',
      size: MJCFParser._parseFloats(el.getAttribute('size')) || [0.01],
      pos: MJCFParser._parseVec3(el.getAttribute('pos')) || [0, 0, 0],
      euler: MJCFParser._parseEuler(el.getAttribute('euler'), useRadians),
      quat: MJCFParser._parseQuat(el.getAttribute('quat')),
      rgba: MJCFParser._parseFloats(el.getAttribute('rgba')),   // null: material colour, else MuJoCo grey
      material: el.getAttribute('material') || null,
      mesh: el.getAttribute('mesh') || null,
      name: el.getAttribute('name') || '',
      body: bodyName,
      group: parseInt(el.getAttribute('group') || '0', 10),
      contype: el.hasAttribute('contype') ? parseInt(el.getAttribute('contype'), 10) : 1,
      conaffinity: el.hasAttribute('conaffinity') ? parseInt(el.getAttribute('conaffinity'), 10) : 1,
      margin: parseFloat(el.getAttribute('margin') || '0'),
      fromto: MJCFParser._parseFloats(el.getAttribute('fromto')),
    };
  }

  static _parseFloats(s) {
    return s ? s.trim().split(/\s+/).map(Number) : null;
  }

  static _parseVec3(s) {
    const p = MJCFParser._parseFloats(s);
    return p && p.length >= 3 ? p.slice(0, 3) : null;
  }

  static _parseQuat(s) {
    const p = MJCFParser._parseFloats(s);
    return p && p.length >= 4 ? p.slice(0, 4) : null;
  }

  static _parseEuler(s, useRadians) {
    const p = MJCFParser._parseVec3(s);
    if (!p) return null;
    return useRadians ? p : p.map((v) => v * Math.PI / 180);
  }
}

// ---------------------------------------------------------------------------
// PD Controller
// ---------------------------------------------------------------------------

class PDController {
  /**
   * @param {number} nJoints
   * @param {object} params  { dt, kp[], kd[], effort_limit[], max_velocity, max_acceleration }
   * @param {Array<object>} jointDefs  parsed joint definitions
   */
  constructor(nJoints, params, jointDefs) {
    this.n = nJoints;
    this.dt = params.dt || 0.002;
    this.maxVelocity = params.max_velocity || 2.0;
    this.maxAcceleration = params.max_acceleration || 10.0;

    this.kp = new Float64Array(nJoints);
    this.kd = new Float64Array(nJoints);
    this.effortLimit = new Float64Array(nJoints);
    this.armature = new Float64Array(nJoints);
    this.damping = new Float64Array(nJoints);
    this.rangeMin = new Float64Array(nJoints);
    this.rangeMax = new Float64Array(nJoints);

    for (let i = 0; i < nJoints; i++) {
      const jd = jointDefs[i] || {};
      const range = jd.range || [-Math.PI, Math.PI];
      this.kp[i] = params.kp ? params.kp[i] : 800;
      this.kd[i] = params.kd ? params.kd[i] : 75;
      this.effortLimit[i] = params.effort_limit ? params.effort_limit[i] : 100;
      this.armature[i] = jd.armature || 1.0;
      this.damping[i] = jd.damping || 0.0;
      this.rangeMin[i] = range[0];
      this.rangeMax[i] = range[1];
    }

    this.qpos = new Float64Array(nJoints);
    this.qvel = new Float64Array(nJoints);
    this.target = new Float64Array(nJoints);
  }

  /** One physics step; matches test_push_pd_limited.py exactly. */
  step() {
    const dt = this.dt;
    const vMax = this.maxVelocity;
    const aMax = this.maxAcceleration;
    for (let i = 0; i < this.n; i++) {
      const q = this.qpos[i];
      const v = this.qvel[i];

      // PD torque, effort limit, acceleration = torque / armature (simplified dynamics)
      let torque = this.kp[i] * (this.target[i] - q) + this.kd[i] * (0.0 - v);
      torque = Math.max(-this.effortLimit[i], Math.min(this.effortLimit[i], torque));
      let newVel = v + (torque / this.armature[i]) * dt;

      // Velocity limit, then acceleration limit on the resulting change
      newVel = Math.max(-vMax, Math.min(vMax, newVel));
      const acc = Math.max(-aMax, Math.min(aMax, (newVel - v) / dt));
      newVel = v + acc * dt;

      this.qpos[i] = Math.max(this.rangeMin[i], Math.min(this.rangeMax[i], q + newVel * dt));
      this.qvel[i] = newVel * (1.0 - this.damping[i] * dt);
    }
  }

  reset() {
    this.qpos.fill(0);
    this.qvel.fill(0);
    this.target.fill(0);
  }
}

// ---------------------------------------------------------------------------
// Geometry helpers
// ---------------------------------------------------------------------------

/**
 * One smooth tube (with hemispherical end caps) along a polyline: the visual
 * union of a chain of equal-radius capsules p[i]->p[i+1], in a single mesh.
 * Frames are parallel-transported so the tube never twists.
 * @param {THREE.Vector3[]} pts  polyline, >= 2 points, no duplicates
 */
function buildTubeGeometry(pts, radius, radialSegments = 20, capRings = 5, flatEnds = false) {
  const n = pts.length;
  const positions = [];
  const normals = [];
  const indices = [];

  // Tangent at each vertex (averaged across the corner), parallel-transported normal.
  const tangents = pts.map((p, i) => {
    const a = pts[Math.max(0, i - 1)], b = pts[Math.min(n - 1, i + 1)];
    return new THREE.Vector3().subVectors(b, a).normalize();
  });
  const t0 = tangents[0];
  let normal = Math.abs(t0.z) < 0.9 ? new THREE.Vector3(0, 0, 1) : new THREE.Vector3(1, 0, 0);
  normal.sub(t0.clone().multiplyScalar(normal.dot(t0))).normalize();

  const radial = new THREE.Vector3();
  const pushRing = (center, t, nrm, ringRadius, axialNormal) => {
    const binormal = new THREE.Vector3().crossVectors(t, nrm);
    for (let k = 0; k <= radialSegments; k++) {
      const a = (k / radialSegments) * Math.PI * 2;
      radial.copy(nrm).multiplyScalar(Math.cos(a)).addScaledVector(binormal, Math.sin(a));
      positions.push(center.x + radial.x * ringRadius, center.y + radial.y * ringRadius, center.z + radial.z * ringRadius);
      // Sphere-cap normals blend the radial direction with the axis.
      const nn = radial.clone().multiplyScalar(ringRadius / radius).addScaledVector(t, axialNormal).normalize();
      normals.push(nn.x, nn.y, nn.z);
    }
  };
  const stitch = (ringA, ringB) => {
    const w = radialSegments + 1;
    for (let k = 0; k < radialSegments; k++) {
      const a = ringA * w + k, b = ringB * w + k;
      indices.push(a, a + 1, b, b, a + 1, b + 1); // counter-clockwise seen from outside
    }
  };

  let ring = 0;
  const disc = (center, t, nrm, outward) => {
    // Flat end: a centre vertex and a ring, both facing `outward` along the axis.
    const c0 = positions.length / 3;
    positions.push(center.x, center.y, center.z);
    normals.push(t.x * outward, t.y * outward, t.z * outward);
    const binormal = new THREE.Vector3().crossVectors(t, nrm);
    for (let k = 0; k <= radialSegments; k++) {
      const a = (k / radialSegments) * Math.PI * 2;
      radial.copy(nrm).multiplyScalar(Math.cos(a)).addScaledVector(binormal, Math.sin(a));
      positions.push(center.x + radial.x * radius, center.y + radial.y * radius, center.z + radial.z * radius);
      normals.push(t.x * outward, t.y * outward, t.z * outward);
    }
    for (let k = 0; k < radialSegments; k++) {
      if (outward > 0) indices.push(c0, c0 + 1 + k, c0 + 2 + k);
      else indices.push(c0, c0 + 2 + k, c0 + 1 + k);
    }
  };
  if (flatEnds) capRings = 0;
  // Start cap: from the pole (behind pts[0]) out to the full radius.
  const back = t0.clone().negate();
  for (let r = 0; r < capRings; r++) {
    const phi = (r / capRings) * Math.PI / 2;           // 0 = pole
    const center = pts[0].clone().addScaledVector(back, radius * Math.cos(phi));
    pushRing(center, t0, normal, radius * Math.sin(phi), -Math.cos(phi));
    if (r > 0) stitch(ring - 1, ring);
    ring++;
  }
  // Body
  const startNormal = normal.clone();
  for (let i = 0; i < n; i++) {
    const t = tangents[i];
    if (i > 0) normal = normal.sub(t.clone().multiplyScalar(normal.dot(t))).normalize();
    pushRing(pts[i], t, normal, radius, 0);
    if (ring > 0) stitch(ring - 1, ring);
    ring++;
  }
  // End cap: from the full radius in to the pole (beyond pts[n-1]).
  const tEnd = tangents[n - 1];
  if (flatEnds) {
    disc(pts[0], t0, startNormal, -1);
    disc(pts[n - 1], tEnd, normal, 1);
  }
  for (let r = 1; r <= capRings; r++) {
    const phi = (r / capRings) * Math.PI / 2;
    const center = pts[n - 1].clone().addScaledVector(tEnd, radius * Math.sin(phi));
    pushRing(center, tEnd, normal, radius * Math.cos(phi), Math.sin(phi));
    stitch(ring - 1, ring);
    ring++;
  }

  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  geo.setAttribute('normal', new THREE.Float32BufferAttribute(normals, 3));
  geo.setIndex(indices);
  geo.computeBoundingSphere();
  return geo;
}

/** Capsule (cylinder + two hemispheres) along Z, as one indexed geometry. */
function buildCapsuleGeometry(radius, halfLen) {
  return buildTubeGeometry([new THREE.Vector3(0, 0, -halfLen), new THREE.Vector3(0, 0, halfLen)], radius, 20, 6);
}

/**
 * Runs of consecutive cylinder geoms of one body that form a chain (same
 * radius and look, each starting where the previous one ended), e.g. the
 * Lynx tubes' 98 chord segments. Their union is the sweep of one disc along
 * the polyline, so a run is drawn as a single smooth tube with flat ends.
 * @returns {Map<object, object>} first geom of each run -> { points, radius, geoms }
 */
function cylinderChains(geoms, lookKey) {
  const runs = new Map();
  const EPS = 1e-7;
  let cur = null;
  const ends = (g) => {
    const q = g.quat ? new THREE.Quaternion(g.quat[1], g.quat[2], g.quat[3], g.quat[0]).normalize() : new THREE.Quaternion();
    const h = new THREE.Vector3(0, 0, g.size[1]).applyQuaternion(q);
    const c = new THREE.Vector3().fromArray(g.pos || [0, 0, 0]);
    return [c.clone().sub(h), c.add(h)];
  };
  for (const g of geoms) {
    const key = lookKey(g);
    if (key === null) continue;   // not drawn (e.g. the interleaved collision cylinders): no effect on runs
    if (g.type !== 'cylinder' || g.size.length < 2 || g.euler) { cur = null; continue; }
    const [a, b] = ends(g);
    if (cur && cur.body === g.body && cur.key === key && cur.radius === g.size[0] && cur.last.distanceTo(a) < EPS) {
      cur.points.push(b); cur.geoms.push(g); cur.last = b;
    } else {
      cur = { body: g.body, key, radius: g.size[0], points: [a, b], geoms: [g], last: b };
      runs.set(g, cur);
    }
  }
  for (const [g, run] of runs) if (run.geoms.length < 3) runs.delete(g);
  return runs;
}

/**
 * Parse an STL file (binary or ASCII) into a flat triangle list [x0,y0,z0, ...].
 * @param {ArrayBuffer} buffer
 */
function parseSTL(buffer) {
  const dv = new DataView(buffer);
  if (buffer.byteLength >= 84) {
    const n = dv.getUint32(80, true);
    if (84 + n * 50 === buffer.byteLength) {
      const out = new Float32Array(n * 9);
      for (let t = 0; t < n; t++) {
        const o = 84 + t * 50 + 12;   // skip the facet normal
        for (let k = 0; k < 9; k++) out[t * 9 + k] = dv.getFloat32(o + k * 4, true);
      }
      return out;
    }
  }
  const text = new TextDecoder().decode(buffer);
  const v = [];
  const re = /vertex\s+(\S+)\s+(\S+)\s+(\S+)/g;
  let m;
  while ((m = re.exec(text))) v.push(+m[1], +m[2], +m[3]);
  if (!v.length || v.length % 9) throw new Error('Unreadable STL');
  return new Float32Array(v);
}

/**
 * Indexed BufferGeometry from a triangle list: vertices shared between faces
 * whose normals differ by less than `creaseDeg` get averaged (area-weighted)
 * normals, so curved shells look smooth and hard edges stay sharp.
 */
function meshGeometry(tris, scale = [1, 1, 1], creaseDeg = 40) {
  const nt = tris.length / 9;
  const pos = new Float32Array(tris.length);
  for (let i = 0; i < tris.length; i += 3) {
    pos[i] = tris[i] * scale[0]; pos[i + 1] = tris[i + 1] * scale[1]; pos[i + 2] = tris[i + 2] * scale[2];
  }
  // Face normals (area-weighted, i.e. unnormalised cross products) and unit normals.
  const fn = new Float32Array(nt * 3), fu = new Float32Array(nt * 3);
  for (let t = 0; t < nt; t++) {
    const o = t * 9;
    const ax = pos[o + 3] - pos[o], ay = pos[o + 4] - pos[o + 1], az = pos[o + 5] - pos[o + 2];
    const bx = pos[o + 6] - pos[o], by = pos[o + 7] - pos[o + 1], bz = pos[o + 8] - pos[o + 2];
    const nx = ay * bz - az * by, ny = az * bx - ax * bz, nz = ax * by - ay * bx;
    const l = Math.hypot(nx, ny, nz) || 1;
    fn[t * 3] = nx; fn[t * 3 + 1] = ny; fn[t * 3 + 2] = nz;
    fu[t * 3] = nx / l; fu[t * 3 + 1] = ny / l; fu[t * 3 + 2] = nz / l;
  }
  // Weld coincident corners, then list the faces around every welded vertex.
  const key = new Map(), weld = new Int32Array(nt * 3), q = 1e6;
  let nw = 0;
  for (let c = 0; c < nt * 3; c++) {
    const k = `${Math.round(pos[c * 3] * q)},${Math.round(pos[c * 3 + 1] * q)},${Math.round(pos[c * 3 + 2] * q)}`;
    let w = key.get(k);
    if (w === undefined) { w = nw++; key.set(k, w); }
    weld[c] = w;
  }
  const faces = Array.from({ length: nw }, () => []);
  for (let c = 0; c < nt * 3; c++) faces[weld[c]].push((c / 3) | 0);
  // One output vertex per (welded vertex, smoothing group); corners reuse them.
  const cosCrease = Math.cos(creaseDeg * Math.PI / 180);
  const outPos = [], outNrm = [], index = new Uint32Array(nt * 3), cache = new Map();
  for (let c = 0; c < nt * 3; c++) {
    const t = (c / 3) | 0, w = weld[c];
    let nx = 0, ny = 0, nz = 0;
    const members = [];
    for (const f of faces[w]) {
      if (fu[f * 3] * fu[t * 3] + fu[f * 3 + 1] * fu[t * 3 + 1] + fu[f * 3 + 2] * fu[t * 3 + 2] >= cosCrease) {
        nx += fn[f * 3]; ny += fn[f * 3 + 1]; nz += fn[f * 3 + 2]; members.push(f);
      }
    }
    const ck = w + ':' + members.join(',');
    let idx = cache.get(ck);
    if (idx === undefined) {
      const l = Math.hypot(nx, ny, nz) || 1;
      idx = outPos.length / 3;
      outPos.push(pos[c * 3], pos[c * 3 + 1], pos[c * 3 + 2]);
      outNrm.push(nx / l, ny / l, nz / l);
      cache.set(ck, idx);
    }
    index[c] = idx;
  }
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.Float32BufferAttribute(outPos, 3));
  geo.setAttribute('normal', new THREE.Float32BufferAttribute(outNrm, 3));
  geo.setIndex(new THREE.BufferAttribute(index, 1));
  geo.computeBoundingSphere();
  return geo;
}

/**
 * Bake a list of { geometry, matrix } into one indexed geometry (position +
 * normal only). The source geometries are not modified.
 */
function mergeGeometries(items) {
  let nv = 0, ni = 0;
  for (const { geometry: g } of items) {
    const n = g.attributes.position.count;
    nv += n;
    ni += g.index ? g.index.count : n;
  }
  const pos = new Float32Array(nv * 3), nrm = new Float32Array(nv * 3);
  const idx = nv > 65535 ? new Uint32Array(ni) : new Uint16Array(ni);
  const v = new THREE.Vector3(), nm = new THREE.Matrix3();
  let vo = 0, io = 0;
  for (const { geometry: g, matrix } of items) {
    const P = g.attributes.position, N = g.attributes.normal, n = P.count;
    nm.getNormalMatrix(matrix);
    for (let i = 0; i < n; i++) {
      v.fromBufferAttribute(P, i).applyMatrix4(matrix);
      pos[(vo + i) * 3] = v.x; pos[(vo + i) * 3 + 1] = v.y; pos[(vo + i) * 3 + 2] = v.z;
      v.fromBufferAttribute(N, i).applyMatrix3(nm).normalize();
      nrm[(vo + i) * 3] = v.x; nrm[(vo + i) * 3 + 1] = v.y; nrm[(vo + i) * 3 + 2] = v.z;
    }
    if (g.index) for (let i = 0; i < g.index.count; i++) idx[io++] = g.index.getX(i) + vo;
    else for (let i = 0; i < n; i++) idx[io++] = vo + i;
    vo += n;
  }
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.BufferAttribute(pos, 3));
  geo.setAttribute('normal', new THREE.BufferAttribute(nrm, 3));
  geo.setIndex(new THREE.BufferAttribute(idx, 1));
  geo.computeBoundingSphere();
  return geo;
}

// ---------------------------------------------------------------------------
// MuJoCoViewer: three.js 3D viewer
// ---------------------------------------------------------------------------

const MOVE_EPS = 1e-6; // rad; smaller joint motion than this does not trigger a redraw

class MuJoCoViewer {
  /** @param {HTMLElement} containerElement */
  constructor(containerElement) {
    this.container = containerElement;
    this.scene = null;
    this.camera = null;
    this.renderer = null;
    this.controls = null;
    this.paused = false;

    this.model = null;         // parsed MJCF
    this.pd = null;            // PDController
    this.jointDefs = [];       // hinge joints, in actuator order
    this._joints = [];         // per joint: { group, restQuat, axis }
    this._modelRoot = null;
    this._modelGeometries = []; // geometries owned by the current model (tubes)

    // Shared across models: materials by look, primitive geometries by shape/size,
    // mesh geometries by file + scale (a promise while the file loads).
    this._materials = new Map();
    this._primitives = new Map();
    this._meshGeometries = new Map();
    this._visibleGroups = new Set([0, 1]);   // MuJoCo groups shown (collision geoms are in 2/3)
    this._showCollision = false;

    this._needsRender = true;
    this._visible = true;
    this._lastQpos = null;
    this._frameHooks = [];
    this.stats = { renders: 0 };
    this._disposed = false;
  }

  // ---------- Initialisation ----------

  async init() {
    if (typeof THREE === 'undefined') {
      throw new Error('Three.js is not loaded. Include three.min.js before viewer.js');
    }

    this.renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    this.renderer.outputEncoding = THREE.sRGBEncoding;
    this.container.appendChild(this.renderer.domElement);

    // Scene: backdrop from the page theme (--scene-bg); fog of the same colour hides the ground edge.
    this.scene = new THREE.Scene();
    const bgColor = new THREE.Color(0.08, 0.08, 0.08);
    this.scene.background = bgColor;
    this.scene.fog = new THREE.Fog(bgColor.clone(), 3, 8);
    this.setBackground(getComputedStyle(this.container).getPropertyValue('--scene-bg').trim() || null);

    // Camera: keep MuJoCo's Z-up convention.
    this.camera = new THREE.PerspectiveCamera(45, 1, 0.01, 100);
    this.camera.up.set(0, 0, 1);
    this._updateSize();

    if (THREE.OrbitControls) {
      this.controls = new THREE.OrbitControls(this.camera, this.renderer.domElement);
      this.controls.enableDamping = true;
      this.controls.dampingFactor = 0.12;
      this.controls.minDistance = 0.15;
      this.controls.maxDistance = 5;
      this.controls.addEventListener('change', () => this.requestRender());
    }
    this.resetView();

    this._setupLights();
    this._addGround();

    this._resizeObserver = new ResizeObserver(() => { this._updateSize(); this.requestRender(); });
    this._resizeObserver.observe(this.container);

    // Skip all work while the viewer is scrolled out of view.
    this._intersectionObserver = new IntersectionObserver((entries) => {
      this._visible = entries[entries.length - 1].isIntersecting;
      if (this._visible) this.requestRender();
    });
    this._intersectionObserver.observe(this.container);

    this._startLoop();
  }

  /** Backdrop and fog colour (any CSS colour three.js understands, e.g. '#e7e3ec'). */
  setBackground(css) {
    if (!css || !this.scene) return;
    try {
      const c = new THREE.Color(css);
      this.scene.background.copy(c);
      if (this.scene.fog) this.scene.fog.color.copy(c);
      this.requestRender();
    } catch (e) { /* keep the previous colour */ }
  }

  /** Put the camera back to the default three-quarter view of the table. */
  resetView() {
    this.camera.position.set(1.44, -1.44, 2.56);
    if (this.controls) {
      this.controls.target.set(0, 0, 0.9);
      this.controls.update();
    } else {
      this.camera.lookAt(0, 0, 0.9);
    }
    this.requestRender();
  }

  // ---------- Model Loading ----------

  /**
   * Load an MJCF model and set up the PD controller.
   * @param {string} mjcfString  raw XML
   * @param {object} [pdParams]  { kp: [], kd: [], effort_limit: [], max_velocity, max_acceleration }
   */
  async loadModel(mjcfString, pdParams) {
    const model = MJCFParser.parse(mjcfString);   // parse first: a bad model keeps the old one
    await this._loadMeshes(model);                // mesh files too (cached after the first model)
    this._disposeModel();
    this.model = model;
    this.jointDefs = model.joints.filter((j) => j.type === 'hinge');

    const n = this.jointDefs.length;
    const params = Object.assign({ dt: model.timestep }, pdParams || {});
    // Missing gains: take them from kp/kv actuators if the MJCF has any, else defaults.
    const fromActuators = (key, fallback) => this.jointDefs.map((_, i) => {
      const a = model.actuators[i];
      return a && a[key] > 0 ? a[key] : fallback;
    });
    if (!params.kp || params.kp.length === 0) params.kp = fromActuators('kp', 800);
    if (!params.kd || params.kd.length === 0) params.kd = fromActuators('kv', 75);
    if (!params.effort_limit || params.effort_limit.length === 0) {
      params.effort_limit = this.jointDefs.map((_, i) => {
        const fr = model.actuators[i] && model.actuators[i].forcerange;
        return fr && fr.length >= 2 ? fr[1] : 100;
      });
    }

    this.pd = new PDController(n, params, this.jointDefs);
    this._defaultPD = this.getPDSettings();
    this._buildSceneGraph();
    this._lastQpos = new Float64Array(n);
    this.requestRender();
  }

  // ---------- Control Interface ----------

  setTargetPosition(jointIndex, target) {
    if (!this.pd || jointIndex < 0 || jointIndex >= this.pd.n) return;
    this.pd.target[jointIndex] = target;
  }

  setAllTargetPositions(targetArray) {
    if (!this.pd) return;
    for (let i = 0; i < this.pd.n && i < targetArray.length; i++) {
      this.pd.target[i] = targetArray[i];
    }
  }

  /** Copies (safe to keep). For per-frame reads use `qpos` / `qtarget`. */
  getTargetPositions() { return this.pd ? Array.from(this.pd.target) : []; }
  getCurrentPositions() { return this.pd ? Array.from(this.pd.qpos) : []; }
  getCurrentVelocities() { return this.pd ? Array.from(this.pd.qvel) : []; }

  /** Live, read-only views of the simulation state (no allocation). */
  get qpos() { return this.pd ? this.pd.qpos : null; }
  get qtarget() { return this.pd ? this.pd.target : null; }

  // ---------- Model Info ----------

  /** Show or hide a MuJoCo geom group (0 and 1 are shown by default). */
  setGeomGroupVisible(group, visible) {
    if (visible) this._visibleGroups.add(group); else this._visibleGroups.delete(group);
    return this._rebuildGeoms();
  }

  /** Overlay the collision geoms (contype/conaffinity set) in a translucent brick colour. */
  setShowCollision(on) {
    this._showCollision = !!on;
    return this._rebuildGeoms();
  }

  /** Draw calls and triangles of the last frame (renderer.info). */
  getRenderInfo() {
    const r = this.renderer.info.render;
    return { calls: r.calls, triangles: r.triangles, geometries: this.renderer.info.memory.geometries };
  }

  getJointCount() { return this.jointDefs.length; }
  getJointNames() { return this.jointDefs.map((j) => j.name); }
  getJointRanges() { return this.jointDefs.map((j) => [...j.range]); }

  /** Current PD settings, e.g. to initialise UI controls. */
  getPDSettings() {
    if (!this.pd) return null;
    return {
      kp: Array.from(this.pd.kp),
      kd: Array.from(this.pd.kd),
      effortLimit: Array.from(this.pd.effortLimit),
      maxVelocity: this.pd.maxVelocity,
      maxAcceleration: this.pd.maxAcceleration,
    };
  }

  /** Undo setPDGains / setLimits: back to the gains the model was loaded with. */
  restoreDefaultPD() {
    const s = this._defaultPD;
    if (!s || !this.pd) return;
    this.setPDGains(s.kp, s.kd);
    this.setLimits(s.effortLimit, s.maxVelocity, s.maxAcceleration);
  }

  // ---------- Simulation Control ----------

  reset() {
    if (this.pd) this.pd.reset();
    this._applyJointAngles();
    this.requestRender();
  }

  setPaused(p) { this.paused = !!p; }
  isRunning() { return !this.paused; }

  // ---------- PD Parameter Adjustment ----------

  setPDGains(kpArray, kdArray) {
    if (!this.pd) return;
    for (let i = 0; i < this.pd.n; i++) {
      if (kpArray && i < kpArray.length) this.pd.kp[i] = kpArray[i];
      if (kdArray && i < kdArray.length) this.pd.kd[i] = kdArray[i];
    }
  }

  setLimits(effortLimit, maxVel, maxAcc) {
    if (!this.pd) return;
    if (effortLimit) {
      for (let i = 0; i < this.pd.n && i < effortLimit.length; i++) {
        this.pd.effortLimit[i] = effortLimit[i];
      }
    }
    if (maxVel !== undefined) this.pd.maxVelocity = maxVel;
    if (maxAcc !== undefined) this.pd.maxAcceleration = maxAcc;
  }

  // ---------- Frame loop hooks ----------

  /** Ask for a redraw on the next animation frame. */
  requestRender() { this._needsRender = true; }

  /**
   * Run `cb(moved)` once per animation frame after the physics step, while the
   * viewer is visible. `moved` is true when any joint moved this frame.
   */
  onFrame(cb) { this._frameHooks.push(cb); }

  // ---------- Cleanup ----------

  dispose() {
    this._disposed = true;
    if (this._animFrameId) cancelAnimationFrame(this._animFrameId);
    if (this._resizeObserver) this._resizeObserver.disconnect();
    if (this._intersectionObserver) this._intersectionObserver.disconnect();
    this._disposeModel();
    for (const m of this._materials.values()) m.dispose();
    for (const g of this._primitives.values()) g.dispose();
    for (const g of this._meshGeometries.values()) if (g.dispose) g.dispose();
    if (this.controls) this.controls.dispose();
    if (this.renderer) {
      this.renderer.dispose();
      this.renderer.domElement.remove();
    }
  }

  // =====================================================================
  // Private methods
  // =====================================================================

  _updateSize() {
    const w = this.container.clientWidth || 300;
    const h = this.container.clientHeight || 300;
    this.renderer.setSize(w, h);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
  }

  _setupLights() {
    this.scene.add(new THREE.AmbientLight(0xffffff, 0.25));
    this.scene.add(new THREE.HemisphereLight(0xcccccc, 0x222222, 0.4));

    const key = new THREE.DirectionalLight(0xffffff, 0.9);
    key.position.set(2, -2, 4);
    key.castShadow = true;
    key.shadow.mapSize.set(1024, 1024);
    Object.assign(key.shadow.camera, { near: 0.1, far: 10, left: -1.5, right: 1.5, top: 1.5, bottom: -1.5 });
    // The arm's 100-segment tubes self-shadow; without a bias they show ring-shaped acne.
    key.shadow.bias = -0.0005;
    key.shadow.normalBias = 0.004;
    this.scene.add(key);

    const fill = new THREE.DirectionalLight(0xffffff, 0.3);
    fill.position.set(-1, 2, 2);
    this.scene.add(fill);
  }

  /** Yellow checker floor (matches the MuJoCo sim floor); fog hides its edges. */
  _addGround() {
    const size = 512, tiles = 32, tile = size / tiles;
    const canvas = document.createElement('canvas');
    canvas.width = canvas.height = size;
    const ctx = canvas.getContext('2d');
    for (let r = 0; r < tiles; r++) {
      for (let c = 0; c < tiles; c++) {
        ctx.fillStyle = (r + c) % 2 === 0 ? '#c9b873' : '#a89650';
        ctx.fillRect(c * tile, r * tile, tile, tile);
      }
    }
    const tex = new THREE.CanvasTexture(canvas);
    tex.wrapS = tex.wrapT = THREE.RepeatWrapping;
    tex.repeat.set(8, 8);
    tex.anisotropy = this.renderer.capabilities.getMaxAnisotropy(); // crisp at grazing angles

    const ground = new THREE.Mesh(
      new THREE.PlaneGeometry(30, 30),
      new THREE.MeshStandardMaterial({ map: tex, roughness: 0.85, metalness: 0.05 }),
    );
    ground.receiveShadow = true;
    this.scene.add(ground);
  }

  // ---------- Scene graph from MJCF ----------

  /** Fetch and parse every mesh file the visible geoms need (cached per file + scale). */
  async _loadMeshes(model) {
    const wanted = new Set();
    for (const g of model.geoms) {
      if (g.type === 'mesh' && g.mesh && model.meshes[g.mesh] && (this._drawn(g, model) || this._showCollision)) wanted.add(g.mesh);
    }
    await Promise.all([...wanted].map((name) => this._meshGeometry(model.meshes[name])));
  }

  _meshGeometry(asset) {
    const key = `${asset.file}|${asset.scale.join(' ')}`;
    let entry = this._meshGeometries.get(key);
    if (!entry) {
      entry = fetch(asset.file)
        .then((r) => {
          if (!r.ok) throw new Error(`Mesh ${asset.file}: HTTP ${r.status}`);
          return r.arrayBuffer();
        })
        .then((buf) => meshGeometry(parseSTL(buf), asset.scale))
        .then((geo) => { this._meshGeometries.set(key, geo); return geo; })
        .catch((err) => { this._meshGeometries.delete(key); throw err; });
      this._meshGeometries.set(key, entry);
    }
    return entry;
  }

  /** Colour, specular and shininess of a geom as MuJoCo draws it; null when invisible. */
  _look(g, model = this.model) {
    const mat = g.material ? model.materials[g.material] : null;
    const rgba = g.rgba || (mat ? mat.rgba : [0.5, 0.5, 0.5, 1]);
    if (!(rgba[3] > 0)) return null;
    return { rgba, specular: mat ? mat.specular : 0.5, shininess: mat ? mat.shininess : 0.5 };
  }

  /** Drawn in the normal view: a visible group and not fully transparent. */
  _drawn(g, model = this.model) {
    return g.type !== 'plane' && this._visibleGroups.has(g.group) && this._look(g, model) !== null;
  }

  _buildSceneGraph() {
    const { bodies } = this.model;
    this._modelRoot = new THREE.Group();
    this.scene.add(this._modelRoot);

    const groups = { __worldbody__: this._modelRoot };
    for (const body of bodies) {
      const grp = new THREE.Group();
      grp.name = body.name;
      if (body.pos) grp.position.fromArray(body.pos);
      if (body.quat) {
        // MuJoCo quat = [w, x, y, z]; three.js Quaternion(x, y, z, w)
        grp.quaternion.set(body.quat[1], body.quat[2], body.quat[3], body.quat[0]).normalize();
      } else if (body.euler) {
        grp.rotation.set(body.euler[0], body.euler[1], body.euler[2], 'XYZ');
      }
      groups[body.name] = grp;
      (groups[body.parent] || this._modelRoot).add(grp);
    }
    this._groups = groups;

    // Per-joint data for _applyJointAngles, computed once instead of every frame.
    // Hinges rotate about their axis through the joint's pos (body frame).
    this._joints = this.jointDefs.map((jd) => {
      const group = groups[jd.body] || null;
      return {
        group,
        restQuat: group ? group.quaternion.clone() : null,
        restPos: group ? group.position.clone() : null,
        pivot: new THREE.Vector3().fromArray(jd.pos || [0, 0, 0]),
        axis: new THREE.Vector3().fromArray(jd.axis).normalize(),
      };
    });
    this._buildGeoms();
  }

  /**
   * One mesh per (body, look): every drawn geom of a body with the same
   * colour/material is baked into a single geometry (static within the body).
   */
  _buildGeoms() {
    const buckets = new Map();
    const add = (g, look, collision, given = null) => {
      const placed = given || this._placedGeometry(g);
      if (!placed) return;
      const key = `${g.body}|${collision ? 'collision' : `${look.rgba.join(' ')}|${look.specular}|${look.shininess}`}`;
      let b = buckets.get(key);
      if (!b) buckets.set(key, (b = { body: g.body, look, collision, items: [] }));
      b.items.push(placed);
    };
    const lookKey = (g) => {
      if (!this._drawn(g)) return null;
      const l = this._look(g);
      return `${l.rgba.join(' ')}|${l.specular}|${l.shininess}`;
    };
    const chains = cylinderChains(this.model.geoms, lookKey);
    const chainGeometries = [];
    const inChain = new Set();
    for (const run of chains.values()) run.geoms.forEach((g) => inChain.add(g));
    for (const g of this.model.geoms) {
      const run = chains.get(g);
      if (run) {
        const geometry = buildTubeGeometry(run.points, run.radius, 28, 0, true);
        chainGeometries.push(geometry);
        add(g, this._look(g), false, { geometry, matrix: null });
      } else if (!inChain.has(g) && this._drawn(g)) add(g, this._look(g), false);
      if (this._showCollision && (g.contype || g.conaffinity) && g.type !== 'plane') add(g, null, true);
    }
    this._geomMeshes = [];
    for (const b of buckets.values()) {
      const geo = b.items.length === 1 && b.items[0].matrix === null ? b.items[0].geometry
        : mergeGeometries(b.items.map((it) => ({ geometry: it.geometry, matrix: it.matrix || new THREE.Matrix4() })));
      if (geo !== b.items[0].geometry) this._modelGeometries.push(geo);
      const mesh = new THREE.Mesh(geo, b.collision ? this._collisionMaterial() : this._material(b.look));
      mesh.castShadow = !b.collision;
      mesh.receiveShadow = !b.collision;
      (this._groups[b.body] || this._modelRoot).add(mesh);
      this._geomMeshes.push(mesh);
    }
    // Swept tubes either became a mesh of their own or were baked into a merged one.
    const used = new Set(this._geomMeshes.map((m) => m.geometry));
    for (const g of chainGeometries) {
      if (used.has(g)) this._modelGeometries.push(g); else g.dispose();
    }
  }

  /** Drop and rebuild the geom meshes (e.g. after a group toggle); body poses stay. */
  async _rebuildGeoms() {
    if (!this.model) return;
    await this._loadMeshes(this.model);
    for (const m of this._geomMeshes || []) {
      m.parent.remove(m);
      if (this._modelGeometries.includes(m.geometry)) {
        m.geometry.dispose();
        this._modelGeometries.splice(this._modelGeometries.indexOf(m.geometry), 1);
      }
    }
    this._buildGeoms();
    this.requestRender();
  }

  /** Shared material per look. MJCF colours are display (sRGB) values, as MuJoCo shows them. */
  _material(look) {
    const key = `${look.rgba.join(' ')}|${look.specular}|${look.shininess}`;
    let m = this._materials.get(key);
    if (!m) {
      const [r, g, b, a] = look.rgba;
      const transparent = a < 1.0;
      m = new THREE.MeshStandardMaterial({
        color: new THREE.Color(r, g, b).convertSRGBToLinear(),
        opacity: a,
        transparent,
        roughness: Math.min(0.9, Math.max(0.25, 0.78 - 0.5 * look.shininess)),
        metalness: Math.min(0.5, 0.1 + 0.35 * look.specular),
        side: transparent ? THREE.DoubleSide : THREE.FrontSide,
      });
      this._materials.set(key, m);
    }
    return m;
  }

  _collisionMaterial() {
    let m = this._materials.get('collision');
    if (!m) {
      m = new THREE.MeshBasicMaterial({ color: 0xd0826f, opacity: 0.28, transparent: true, depthWrite: false });
      this._materials.set('collision', m);
    }
    return m;
  }

  /** Shared geometry per primitive shape + size (geometry is never mutated after creation). */
  _primitive(key, make) {
    let g = this._primitives.get(key);
    if (!g) { g = make(); this._primitives.set(key, g); }
    return g;
  }

  /**
   * A geom's shared geometry and its placement in the body frame
   * ({ geometry, matrix }), or null for geoms the viewer does not draw.
   */
  _placedGeometry(g) {
    let geometry;
    switch (g.type) {
      case 'plane':
        return null; // the viewer draws its own ground
      case 'mesh': {
        const asset = g.mesh && this.model.meshes[g.mesh];
        geometry = asset && this._meshGeometries.get(`${asset.file}|${asset.scale.join(' ')}`);
        if (!geometry || geometry instanceof Promise) return null;
        break;
      }
      case 'box': {
        const sx = g.size[0] * 2, sy = g.size[1] * 2, sz = g.size.length >= 3 ? g.size[2] * 2 : sx;
        geometry = this._primitive(`box ${sx} ${sy} ${sz}`, () => new THREE.BoxGeometry(sx, sy, sz));
        break;
      }
      case 'sphere': {
        const r = g.size[0];
        geometry = this._primitive(`sphere ${r}`, () => new THREE.SphereGeometry(r, 24, 16));
        break;
      }
      case 'cylinder': {
        // MuJoCo: size = [radius, half_length], axis Z (three.js cylinders are along Y).
        const r = g.size[0], h = g.size.length >= 2 ? g.size[1] : 0.05;
        geometry = this._primitive(`cylinder ${r} ${h}`, () => new THREE.CylinderGeometry(r, r, h * 2, 24).rotateX(Math.PI / 2));
        break;
      }
      case 'capsule': {
        const r = g.size[0];
        if (g.fromto && g.fromto.length === 6) {
          const p0 = new THREE.Vector3().fromArray(g.fromto, 0);
          const p1 = new THREE.Vector3().fromArray(g.fromto, 3);
          const dir = p1.clone().sub(p0);
          const len = dir.length();
          geometry = this._primitive(`capsule ${r} ${len / 2}`, () => buildCapsuleGeometry(r, len / 2));
          const q = new THREE.Quaternion();
          if (len > 1e-8) q.setFromUnitVectors(new THREE.Vector3(0, 0, 1), dir.normalize());
          const matrix = new THREE.Matrix4().compose(p0.add(p1).multiplyScalar(0.5), q, new THREE.Vector3(1, 1, 1));
          return { geometry, matrix };
        }
        const h = g.size.length >= 2 ? g.size[1] : 0.05;
        geometry = this._primitive(`capsule ${r} ${h}`, () => buildCapsuleGeometry(r, h));
        break;
      }
      default:
        geometry = this._primitive('fallback', () => new THREE.SphereGeometry(0.01, 12, 8));
    }
    const q = new THREE.Quaternion();
    if (g.quat) q.set(g.quat[1], g.quat[2], g.quat[3], g.quat[0]).normalize();
    else if (g.euler) q.setFromEuler(new THREE.Euler(g.euler[0], g.euler[1], g.euler[2], 'XYZ'));
    const p = g.pos || [0, 0, 0];
    const identity = !p[0] && !p[1] && !p[2] && q.w === 1;
    return { geometry, matrix: identity ? null : new THREE.Matrix4().compose(new THREE.Vector3().fromArray(p), q, new THREE.Vector3(1, 1, 1)) };
  }

  // ---------- Joint angle application ----------

  _applyJointAngles() {
    if (!this.pd) return;
    const q = this._scratchQuat || (this._scratchQuat = new THREE.Quaternion());
    const v = this._scratchVec || (this._scratchVec = new THREE.Vector3());
    for (let i = 0; i < this._joints.length; i++) {
      const j = this._joints[i];
      if (!j.group) continue;
      // Rotation R about the hinge axis through the joint pos p (body frame):
      // orientation = rest * R, position = rest_pos + rest * (p - R p).
      q.setFromAxisAngle(j.axis, this.pd.qpos[i]);
      v.copy(j.pivot).applyQuaternion(q).negate().add(j.pivot).applyQuaternion(j.restQuat);
      j.group.position.copy(j.restPos).add(v);
      j.group.quaternion.copy(j.restQuat).multiply(q);
    }
  }

  /** True (and remembers the pose) if any joint moved since the last call. */
  _jointsMoved() {
    const qpos = this.pd.qpos, last = this._lastQpos;
    let moved = false;
    for (let i = 0; i < qpos.length; i++) {
      if (Math.abs(qpos[i] - last[i]) > MOVE_EPS) { moved = true; last[i] = qpos[i]; }
    }
    return moved;
  }

  // ---------- Animation loop ----------

  _startLoop() {
    let lastTime = performance.now();

    const loop = (now) => {
      if (this._disposed) return;
      this._animFrameId = requestAnimationFrame(loop);

      const dt = (now - lastTime) / 1000;
      lastTime = now;
      if (!this._visible) return;

      let moved = false;
      if (!this.paused && this.pd) {
        const steps = Math.round(Math.min(dt, 1 / 30) / this.pd.dt);
        for (let s = 0; s < steps; s++) this.pd.step();
        moved = this._jointsMoved();
        if (moved) {
          this._applyJointAngles();
          this._needsRender = true;
        }
      }

      if (this.controls) this.controls.update(); // damping; emits 'change' while the camera moves
      for (const hook of this._frameHooks) hook(moved);

      if (this._needsRender) {
        this._needsRender = false;
        this.renderer.render(this.scene, this.camera);
        this.stats.renders++;
      }
    };

    this._animFrameId = requestAnimationFrame(loop);
  }

  // ---------- Cleanup helpers ----------

  _disposeModel() {
    if (this._modelRoot) this.scene.remove(this._modelRoot);
    for (const g of this._modelGeometries) g.dispose();
    this._modelGeometries = [];
    this._geomMeshes = [];
    this._groups = null;
    this._modelRoot = null;
    this._joints = [];
    this.jointDefs = [];
    this.pd = null;
    this.model = null;
  }
}

// ---------------------------------------------------------------------------
// Export to global scope (classic script)
// ---------------------------------------------------------------------------
if (typeof window !== 'undefined') {
  window.MuJoCoViewer = MuJoCoViewer;
  window.MJCFParser = MJCFParser;
  window.PDController = PDController;
}
