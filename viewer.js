/**
 * Lynx Robot 3D Viewer
 *
 * three.js MJCF viewer: parses MuJoCo XML, builds a matching scene graph, and
 * moves the joints with the controller it is given: the measured servo response
 * (lynx-servo.js; kinematic, no contacts / gravity).
 *
 * Globals used: THREE (r128) and THREE.OrbitControls, both vendored in vendor/.
 * Exposes window.MuJoCoViewer, window.MJCFParser.
 *
 * Rendering is on demand: a frame is drawn only when the camera moved, a joint
 * moved, the canvas resized or a model loaded, and never while the viewer is
 * scrolled off screen. An idle page therefore costs (almost) nothing.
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

    // Assets the renderer needs: mesh files (+ scale) and materials (rgba, specular, shininess).
    const meshes = {}, materials = {};
    for (const el of mujoco.querySelectorAll('asset > mesh')) {
      meshes[el.getAttribute('name')] = { file: el.getAttribute('file'), scale: MJCFParser._parseVec3(el.getAttribute('scale')) || [1, 1, 1] };
    }
    for (const el of mujoco.querySelectorAll('asset > material')) {
      materials[el.getAttribute('name')] = {
        rgba: MJCFParser._parseFloats(el.getAttribute('rgba')) || [1, 1, 1, 1],
        specular: parseFloat(el.getAttribute('specular') || '0.5'),
        shininess: parseFloat(el.getAttribute('shininess') || '0.5'),
      };
    }
    // MuJoCo: a geom's own rgba wins over its material's only when it is written.
    for (const g of geoms) {
      const mat = g.material && materials[g.material];
      if (mat && !g.rgbaSet) g.rgba = mat.rgba;
    }

    return { bodies, joints, geoms, actuators, timestep, useRadians, meshes, materials };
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
      quat: MJCFParser._parseQuat(el.getAttribute('quat')) || MJCFParser._quatFromZ(MJCFParser._parseVec3(el.getAttribute('zaxis'))),
      rgba: MJCFParser._parseFloats(el.getAttribute('rgba')) || [0.5, 0.5, 0.5, 1],
      rgbaSet: el.hasAttribute('rgba'),
      mesh: el.getAttribute('mesh') || null,
      material: el.getAttribute('material') || null,
      name: el.getAttribute('name') || '',
      body: bodyName,
      group: parseInt(el.getAttribute('group') || '0', 10),
      fromto: MJCFParser._parseFloats(el.getAttribute('fromto')),
      contype: el.hasAttribute('contype') ? parseInt(el.getAttribute('contype'), 10) : 1,
      conaffinity: el.hasAttribute('conaffinity') ? parseInt(el.getAttribute('conaffinity'), 10) : 1,
      margin: parseFloat(el.getAttribute('margin') || '0'),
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

  /** MuJoCo's zaxis: the shortest rotation taking +Z to `z`, as [w, x, y, z]. */
  static _quatFromZ(z) {
    if (!z) return null;
    const q = new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(0, 0, 1), new THREE.Vector3().fromArray(z).normalize());
    return [q.w, q.x, q.y, q.z];
  }

  static _parseEuler(s, useRadians) {
    const p = MJCFParser._parseVec3(s);
    if (!p) return null;
    return useRadians ? p : p.map((v) => v * Math.PI / 180);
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
function buildTubeGeometry(pts, radius, radialSegments = 20, capRings = 5) {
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
  for (let i = 0; i < n; i++) {
    const t = tangents[i];
    if (i > 0) normal = normal.sub(t.clone().multiplyScalar(normal.dot(t))).normalize();
    pushRing(pts[i], t, normal, radius, 0);
    stitch(ring - 1, ring);
    ring++;
  }
  // End cap: from the full radius in to the pole (beyond pts[n-1]).
  const tEnd = tangents[n - 1];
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
 * Group consecutive fromto-capsules of one body that form a chain (same radius
 * and colour, each starting where the previous ended) so a whole B-spline tube
 * link renders as one mesh instead of ~50.
 */
function groupCapsuleChains(geoms) {
  const chains = [];
  let cur = null;
  const EPS = 1e-6;
  for (const g of geoms) {
    const ok = g.type === 'capsule' && g.fromto && g.fromto.length === 6;
    if (!ok) { cur = null; continue; }
    const a = g.fromto.slice(0, 3), b = g.fromto.slice(3, 6);
    const continues = cur && cur.body === g.body && cur.radius === g.size[0] && cur.rgbaKey === g.rgba.join(' ') &&
      Math.abs(cur.last[0] - a[0]) < EPS && Math.abs(cur.last[1] - a[1]) < EPS && Math.abs(cur.last[2] - a[2]) < EPS;
    if (continues) {
      cur.points.push(b);
      cur.geoms.push(g);
      cur.last = b;
    } else {
      cur = { body: g.body, radius: g.size[0], rgba: g.rgba, rgbaKey: g.rgba.join(' '), points: [a, b], geoms: [g], last: b };
      chains.push(cur);
    }
  }
  return chains;
}

/**
 * The builder's tube visuals: per tube body, the lynx_tube{j}_seg_{k}_visual
 * cylinders in segment order (the end segments included), joined into one
 * centre line so the tube renders as one smooth mesh; the clamp visuals at both
 * ends (lynx_tube{j}_seg_{k}_clamp) are drawn as meshes.
 */
const TUBE_VISUAL_RE = /^lynx_tube(\d+)_seg_(\d+)_visual$/;
/** three.js finish of the Lynx tube materials (same values as MuJoCode's lynxFinish). */
const TUBE_FINISH = { lynx_tube_cf: { roughness: 0.3, metalness: 0.1 }, lynx_tube_print: { roughness: 0.85, metalness: 0 } };
function groupTubeSegments(geoms) {
  const byBody = new Map();
  for (const g of geoms) {
    const m = g.type === 'cylinder' && TUBE_VISUAL_RE.exec(g.name);
    if (!m) continue;
    if (!byBody.has(g.body)) byBody.set(g.body, []);
    byBody.get(g.body).push({ g, k: Number(m[2]) });
  }
  const tubes = [];
  for (const [body, list] of byBody) {
    list.sort((a, b) => a.k - b.k);
    const points = [];
    for (const { g } of list) {
      const q = g.quat ? new THREE.Quaternion(g.quat[1], g.quat[2], g.quat[3], g.quat[0]).normalize() : new THREE.Quaternion();
      const half = new THREE.Vector3(0, 0, g.size[1]).applyQuaternion(q);
      const c = new THREE.Vector3().fromArray(g.pos);
      if (!points.length) points.push(c.clone().sub(half));
      points.push(c.clone().add(half));
    }
    const first = list[0].g;
    tubes.push({ body, radius: first.size[0], rgba: first.rgba, material: first.material, points, geoms: list.map((x) => x.g) });
  }
  return tubes;
}

/** Binary STL -> non-indexed geometry with flat normals, vertices scaled. */
function parseBinarySTL(buffer, scale) {
  const view = new DataView(buffer);
  const n = view.getUint32(80, true);
  if (84 + n * 50 !== buffer.byteLength) throw new Error('Not a binary STL');
  const pos = new Float32Array(n * 9), nor = new Float32Array(n * 9);
  const [sx, sy, sz] = scale;
  for (let i = 0; i < n; i++) {
    const o = 84 + i * 50;
    const v = [];
    for (let k = 0; k < 3; k++) {
      const b = o + 12 + k * 12;
      v.push([view.getFloat32(b, true) * sx, view.getFloat32(b + 4, true) * sy, view.getFloat32(b + 8, true) * sz]);
    }
    // Face normal from the winding (the stored normals are not always reliable).
    const ux = v[1][0] - v[0][0], uy = v[1][1] - v[0][1], uz = v[1][2] - v[0][2];
    const wx = v[2][0] - v[0][0], wy = v[2][1] - v[0][1], wz = v[2][2] - v[0][2];
    let nx = uy * wz - uz * wy, ny = uz * wx - ux * wz, nz = ux * wy - uy * wx;
    const l = Math.hypot(nx, ny, nz) || 1;
    nx /= l; ny /= l; nz /= l;
    for (let k = 0; k < 3; k++) {
      pos.set(v[k], i * 9 + k * 3);
      nor[i * 9 + k * 3] = nx; nor[i * 9 + k * 3 + 1] = ny; nor[i * 9 + k * 3 + 2] = nz;
    }
  }
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.BufferAttribute(pos, 3));
  geo.setAttribute('normal', new THREE.BufferAttribute(nor, 3));
  geo.computeBoundingSphere();
  return geo;
}

/** Mesh files are fetched once per page and shared by every model. */
const STL_CACHE = new Map();   // "file|scale" -> Promise<BufferGeometry>
function loadSTL(file, scale) {
  const key = `${file}|${scale.join(' ')}`;
  if (!STL_CACHE.has(key)) {
    STL_CACHE.set(key, fetch(file).then((r) => {
      if (!r.ok) throw new Error(`Mesh ${file}: HTTP ${r.status}`);
      return r.arrayBuffer();
    }).then((buf) => parseBinarySTL(buf, scale)).catch((err) => { STL_CACHE.delete(key); throw err; }));
  }
  return STL_CACHE.get(key);
}

// ---------------------------------------------------------------------------
// MuJoCoViewer: three.js 3D viewer
// ---------------------------------------------------------------------------

const MOVE_EPS = 1e-5; // rad; smaller motion does not trigger a redraw (a settled servo model dithers by about 2e-6)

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
    this.controller = null;    // ServoController (lynx-servo.js)
    this.jointDefs = [];       // hinge joints, in actuator order
    this._joints = [];         // per joint: { group, restQuat, axis }
    this._modelRoot = null;
    this._modelGeometries = []; // geometries owned by the current model (tubes)

    // Shared across models: materials by rgba, primitive geometries by shape/size.
    this._materials = new Map();
    this._primitives = new Map();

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
      // A plain wheel scrolls the page; only Ctrl/Cmd + wheel (a trackpad pinch arrives as ctrl+wheel) reaches
      // OrbitControls and zooms. The capture listener on the container runs before the canvas's own listener.
      const hint = document.createElement('div');
      hint.className = 'lc-zoom-hint'; hint.setAttribute('aria-hidden', 'true');
      hint.textContent = /Mac|iPhone|iPad/.test(navigator.platform) ? 'Hold ⌘ and scroll to zoom' : 'Hold Ctrl and scroll to zoom';
      this.container.appendChild(hint);
      let hintTimer = 0;
      this.container.addEventListener('wheel', (e) => {
        if (e.ctrlKey || e.metaKey) { hint.classList.remove('is-on'); return; }
        e.stopPropagation();
        hint.classList.add('is-on'); clearTimeout(hintTimer);
        hintTimer = setTimeout(() => hint.classList.remove('is-on'), 1200);
      }, { capture: true });
    }
    this.resetView();

    this._setupLights();
    this._addGround();
    this.setBackground(getComputedStyle(this.container).getPropertyValue('--scene-bg').trim() || null);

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
      // The checker floor dims with a dark backdrop instead of glowing against it.
      if (this._ground) this._ground.material.color.setScalar(c.getHSL({}).l < 0.4 ? 0.42 : 1);
      this.requestRender();
    } catch (e) { /* keep the previous colour */ }
  }

  /** Put the camera back to the default three-quarter view of the table. */
  resetView() {
    this.camera.position.set(1.18, -1.32, 1.86);
    if (this.controls) {
      this.controls.target.set(0, 0, 0.92);
      this.controls.update();
    } else {
      this.camera.lookAt(0, 0, 0.92);
    }
    this.requestRender();
  }

  // ---------- Model Loading ----------

  /**
   * Load an MJCF model and set up its controller.
   * @param {string} mjcfString  raw XML
   * @param {(n: number) => object} makeController  joint count -> controller (see ServoController)
   */
  async loadModel(mjcfString, makeController) {
    const model = MJCFParser.parse(mjcfString);   // parse first: a bad model keeps the old one
    const token = (this._loadToken = (this._loadToken || 0) + 1);
    this._meshGeometries = await this._loadMeshes(model);
    if (token !== this._loadToken) return false;  // a newer model arrived while the meshes loaded
    this._disposeModel();
    this.model = model;
    this.jointDefs = model.joints.filter((j) => j.type === 'hinge');

    const n = this.jointDefs.length;
    this.controller = makeController(n);
    this._buildSceneGraph();
    this._lastQpos = new Float64Array(n);
    this.requestRender();
    return true;
  }

  /** Geometries of every mesh a visible geom uses: { meshName: BufferGeometry }. */
  async _loadMeshes(model) {
    const names = new Set(model.geoms.filter((g) => g.type === 'mesh' && MuJoCoViewer._visible(g)).map((g) => g.mesh));
    const out = {};
    await Promise.all([...names].map(async (name) => {
      const asset = model.meshes[name];
      if (!asset) throw new Error(`Mesh asset "${name}" is not defined`);
      out[name] = await loadSTL(asset.file, asset.scale);
    }));
    return out;
  }

  /** MuJoCo's default viewer draws groups 0-2; fully transparent geoms draw nothing. */
  static _visible(g) { return g.group < 3 && g.rgba[3] > 0; }

  // ---------- Control Interface ----------

  setTargetPosition(jointIndex, target) {
    if (!this.controller || jointIndex < 0 || jointIndex >= this.controller.n) return;
    this.controller.setTarget(jointIndex, target);
  }

  setAllTargetPositions(targetArray) {
    if (!this.controller) return;
    for (let i = 0; i < this.controller.n && i < targetArray.length; i++) {
      this.controller.setTarget(i, targetArray[i]);
    }
  }

  /** Copies (safe to keep). For per-frame reads use `qpos` / `qtarget`. */
  getTargetPositions() { return this.controller ? Array.from(this.controller.target) : []; }
  getCurrentPositions() { return this.controller ? Array.from(this.controller.qpos) : []; }

  /** Live, read-only views of the simulation state (no allocation). */
  get qpos() { return this.controller ? this.controller.qpos : null; }
  get qtarget() { return this.controller ? this.controller.target : null; }

  // ---------- Model Info ----------

  getJointCount() { return this.jointDefs.length; }
  getJointNames() { return this.jointDefs.map((j) => j.name); }
  getJointRanges() { return this.jointDefs.map((j) => [...j.range]); }

  // ---------- Simulation Control ----------

  reset() {
    if (this.controller) this.controller.reset();
    this._applyJointAngles();
    this.requestRender();
  }

  setPaused(p) { this.paused = !!p; }
  isRunning() { return !this.paused; }

  // ---------- Frame loop hooks ----------

  /** Ask for a redraw on the next animation frame. */
  requestRender() { this._needsRender = true; }

  /**
   * Run `cb(moved)` once per animation frame after the arm moved, while the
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
    Object.assign(key.shadow.camera, { near: 0.1, far: 10, left: -2, right: 2, top: 2, bottom: -2 });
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
    this._ground = ground;
  }

  // ---------- Scene graph from MJCF ----------

  _buildSceneGraph() {
    const { bodies, geoms } = this.model;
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

    // Per-joint data for _applyJointAngles, computed once instead of every frame.
    this._joints = this.jointDefs.map((jd) => {
      const group = groups[jd.body] || null;
      return {
        group,
        restQuat: group ? group.quaternion.clone() : null,
        restPos: group ? group.position.clone() : null,
        // MuJoCo hinges turn about their own `pos` in the body frame (the Lynx builder puts it at the motor's pivot).
        pivot: new THREE.Vector3().fromArray(jd.pos || [0, 0, 0]),
        axis: new THREE.Vector3().fromArray(jd.axis).normalize(),
      };
    });

    // Tube links: one mesh per tube (builder cylinders or legacy capsule chains); everything else one mesh per geom.
    const visible = geoms.filter((g) => MuJoCoViewer._visible(g));
    const drawnAsTube = new Set();
    for (const tube of groupTubeSegments(visible)) {
      const geo = buildTubeGeometry(tube.points, tube.radius, 24, 2);
      this._modelGeometries.push(geo);
      this._addMesh(new THREE.Mesh(geo, this._material(tube.rgba, tube.material)), groups[tube.body]);
      tube.geoms.forEach((g) => drawnAsTube.add(g));
    }
    for (const chain of groupCapsuleChains(visible)) {
      if (chain.geoms.length < 2) continue;
      const geo = buildTubeGeometry(chain.points.map((p) => new THREE.Vector3().fromArray(p)), chain.radius);
      this._modelGeometries.push(geo);
      this._addMesh(new THREE.Mesh(geo, this._material(chain.rgba)), groups[chain.body]);
      chain.geoms.forEach((g) => drawnAsTube.add(g));
    }
    for (const g of visible) {
      if (drawnAsTube.has(g)) continue;
      const mesh = this._createGeomMesh(g);
      if (mesh) this._addMesh(mesh, groups[g.body]);
    }
  }

  _addMesh(mesh, parent) {
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    (parent || this._modelRoot).add(mesh);
  }

  /**
   * Shared material per rgba colour (and MJCF material finish: MuJoCo's
   * shininess / specular mapped onto roughness / metalness).
   */
  _material(rgba, materialName) {
    const mat = materialName && this.model && this.model.materials[materialName];
    // Lynx tubes (cf70-astar): the finishes MuJoCode's renderer uses, rather than the generic mapping below
    // (glossy clear-coated carbon fibre; matt printed PETG-CF).
    const fin = TUBE_FINISH[materialName];
    const key = rgba.join(' ') + (mat ? ` ${mat.specular} ${mat.shininess}` : '') + (fin ? ` ${materialName}` : '');
    let m = this._materials.get(key);
    if (!m) {
      const transparent = rgba[3] < 1.0;
      m = new THREE.MeshStandardMaterial({
        color: new THREE.Color(rgba[0], rgba[1], rgba[2]),
        opacity: rgba[3],
        transparent,
        roughness: fin ? fin.roughness : mat ? 0.92 - 0.6 * mat.shininess : 0.55,
        metalness: fin ? fin.metalness : mat ? 0.15 + 0.5 * mat.specular : 0.15,
        side: transparent ? THREE.DoubleSide : THREE.FrontSide,
      });
      this._materials.set(key, m);
    }
    return m;
  }

  /** Shared geometry per primitive shape + size (geometry is never mutated after creation). */
  _primitive(key, make) {
    let g = this._primitives.get(key);
    if (!g) { g = make(); this._primitives.set(key, g); }
    return g;
  }

  _createGeomMesh(g) {
    let geometry;
    switch (g.type) {
      case 'plane':
        return null; // the viewer draws its own ground
      case 'mesh': {
        geometry = this._meshGeometries && this._meshGeometries[g.mesh];
        if (!geometry) return null;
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
          const key = `capsule ${r} ${len / 2}`;
          geometry = this._primitive(key, () => buildCapsuleGeometry(r, len / 2));
          const mesh = new THREE.Mesh(geometry, this._material(g.rgba));
          mesh.position.copy(p0).add(p1).multiplyScalar(0.5);
          if (len > 1e-8) mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), dir.normalize());
          return mesh;
        }
        const h = g.size.length >= 2 ? g.size[1] : 0.05;
        geometry = this._primitive(`capsule ${r} ${h}`, () => buildCapsuleGeometry(r, h));
        break;
      }
      default:
        geometry = this._primitive('fallback', () => new THREE.SphereGeometry(0.01, 12, 8));
    }

    const mesh = new THREE.Mesh(geometry, this._material(g.rgba, g.material));
    if (g.pos) mesh.position.fromArray(g.pos);
    if (g.quat) mesh.quaternion.set(g.quat[1], g.quat[2], g.quat[3], g.quat[0]).normalize();
    else if (g.euler) mesh.rotation.set(g.euler[0], g.euler[1], g.euler[2], 'XYZ');
    return mesh;
  }

  // ---------- Joint angle application ----------

  _applyJointAngles() {
    if (!this.controller) return;
    const q = this._scratchQuat || (this._scratchQuat = new THREE.Quaternion());
    for (let i = 0; i < this._joints.length; i++) {
      const j = this._joints[i];
      if (!j.group) continue;
      // MuJoCo hinge about `pivot` (body frame): orientation = rest * R, and the body origin moves by
      // rest * (pivot - R * pivot), so the pivot itself stays put.
      q.setFromAxisAngle(j.axis, this.controller.qpos[i]);
      const off = this._scratchVec || (this._scratchVec = new THREE.Vector3());
      off.copy(j.pivot).applyQuaternion(q).negate().add(j.pivot).applyQuaternion(j.restQuat);
      j.group.position.copy(j.restPos).add(off);
      j.group.quaternion.copy(j.restQuat).multiply(q);
    }
  }

  /**
   * Show joint i's axis (a brass rod through its pivot) and turning direction (a ring with an arrowhead),
   * drawn over the arm; null clears it. Lives in the joint's body, so it follows the pose.
   */
  highlightJoint(i) {
    if (this._hl) {
      this._hl.parent && this._hl.parent.remove(this._hl);
      this._hl.traverse((o) => { if (o.geometry) o.geometry.dispose(); });
      this._hl = null;
    }
    const j = i === null || i === undefined ? null : this._joints[i];
    if (j && j.group) {
      if (!this._hlMat) this._hlMat = new THREE.MeshBasicMaterial({ color: 0xc9a567, depthTest: false, transparent: true, opacity: 0.95 });
      const mat = this._hlMat, Y = new THREE.Vector3(0, 1, 0), Z = new THREE.Vector3(0, 0, 1);
      const g = new THREE.Group();
      const rod = new THREE.Mesh(new THREE.CylinderGeometry(0.0045, 0.0045, 0.32, 10), mat);
      rod.quaternion.setFromUnitVectors(Y, j.axis);
      const R = 0.095, sweep = Math.PI * 1.55;
      const ring = new THREE.Mesh(new THREE.TorusGeometry(R, 0.004, 8, 56, sweep), mat);
      const head = new THREE.Mesh(new THREE.ConeGeometry(0.014, 0.034, 14), mat);
      head.position.set(R * Math.cos(sweep), R * Math.sin(sweep), 0);
      head.quaternion.setFromUnitVectors(Y, new THREE.Vector3(-Math.sin(sweep), Math.cos(sweep), 0));
      ring.add(head);
      ring.quaternion.setFromUnitVectors(Z, j.axis);
      g.add(rod, ring);
      g.position.copy(j.pivot);
      g.traverse((o) => { o.renderOrder = 999; });
      j.group.add(g);
      this._hl = g;
    }
    this._needsRender = true;
  }

  /** True (and remembers the pose) if any joint moved since the last call. */
  _jointsMoved() {
    const qpos = this.controller.qpos, last = this._lastQpos;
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
      if (!this.paused && this.controller) {
        this.controller.step(Math.min(dt, 0.1));   // a longer frame (a hidden tab) does not make the arm jump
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
    this._modelRoot = null;
    this._joints = [];
    this.jointDefs = [];
    this.controller = null;
    this.model = null;
  }
}

// ---------------------------------------------------------------------------
// Export to global scope (classic script)
// ---------------------------------------------------------------------------
if (typeof window !== 'undefined') {
  window.MuJoCoViewer = MuJoCoViewer;
  window.MJCFParser = MJCFParser;
}
