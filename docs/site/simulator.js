import * as THREE from "three";
import { BendGuide } from "./bend-guide.js?v=46";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { bindKeys } from "./keyboard.js?v=47";
import { WallGuard } from "./wall-guard.js?v=46";
import { WallSlide } from "./wall-slide.js?v=46";
import { Airway } from "./airway.js?v=42";
import { loadMeshes } from "./mesh-pack.js?v=42";
import loadMujoco from "./vendor/mujoco/mujoco.js";

const $ = (selector) => document.querySelector(selector);
const ASSET_VERSION = "45";
const MODEL_URL = `sim/bronchoscope_web.xml?v=46`;
const SURFACE = "part/bronchus.stl";

const MODEL_ASSETS = [
  "base_link.STL",
  "slid_base.STL",
  "slid_M.STL",
  "qudong1.STL",
  "qudong2.STL",
  "part/lung_wall_protected40k_v3_iter01.stl",
];
const MAX_BEND_RAD = THREE.MathUtils.degToRad(160);
const TENDON_RADIUS = 0.00154;
const INSERTION_LIMIT_M = 0.577;
const INSERTION_RATE_MPS = 0.20;
const FREE_INSERTION_LEAD_M = 0.002;
const CONTACT_INSERTION_RATE_MPS = 0.06;
const CONTACT_INSERTION_LEAD_M = 0.00045;
const FREE_VELOCITY_DAMPING_PER_S = 12;
const CONTACT_VELOCITY_DAMPING_PER_S = 24;
const AIRWAY_LIMIT_NOTICE_MS = 1250;

const MAIN_RENDER_INTERVAL_MS = 1000 / 30;
const TIP_RENDER_INTERVAL_MS = 1000 / 15;
const FREE_SLEEP_TIMEOUT_MS = 2500;
const MOTOR_HISTORY_SECONDS = 4;
const MOTOR_SAMPLE_INTERVAL_MS = 40;
const MOTOR_COLORS = ["#e85bbd", "#ff8a55", "#f2c14e", "#5ed39a", "#4ecdc4", "#5c91ff", "#b07cff"];
const PASSIVE_GUIDE_FRONT_M = 0.5690000348619164;
const PASSIVE_FOLLOW_WEIGHTS = [.010, .025, .045, .075, .105, .140, .175, .200];
const TIP_CURVATURE_RAMP = [0, .104, .352, .648, .896, 1];
const PASSIVE_FOLLOW_RATIO = 0.55;
const PASSIVE_FOLLOW_STIFFNESS = 0.58;
const PASSIVE_FOLLOW_DAMPING = 0.012;
const PASSIVE_FOLLOW_MAX_TORQUE = 2.5;
const PASSIVE_FOLLOW_FILTER_S = 0.025;
const PROXIMAL_WIRE_ANGLES = [0, 120, 240].map(THREE.MathUtils.degToRad);
const DISTAL_WIRE_ANGLES = [60, 180, 300].map(THREE.MathUtils.degToRad);

const state = {
  ready: false,
  paused: false,
  lungVisible: false,
  followTip: false,
  proximal: { x: 0, y: 0 },
  distal: { x: 0, y: 0 },
  insertionTarget: 0,
  insertionCommand: 0,
  passiveDebugLocked: false,
  bendsLocked: false,
  physicsSleeping: false,
  lastControlChange: 0,
  steeringScale: 1,
  feedBlocked: false,
  boundaryLimitedUntil: 0,
};

let mujoco;
let model;
let data;
let modelView;
let tendonView;
let airway;
let timestep;
let previewing = false;
let playing = false;
let progress = 0;
let mainDirty = true;
let tipDirty = true;
let routeLength;
let optics = false;
let cameraPreset = "airway";
let scene;
let camera;
let tipCamera;
let renderer;
let tipRenderer;
let orbit;
let tipSiteId = -1;
let interfaceSiteId = -1;
let insertionQposAddress = -1;
let insertionDofAddress = -1;
let actuatorIds = [];
let actuatorBaselines = [];
let distalFeedback = new THREE.Vector2();
let passiveGuideJoints = [];
let passiveFollowerJoints = [];
let activeBaseBodyId = -1;
let proximalEndBodyId = -1;
let filteredActiveRotation = new THREE.Vector3();
let lungFlexId = -1;
let lungCollisionMasks = null;
let frameId = null;
let windowInView = !("IntersectionObserver" in window);
let suspendedAt = null;
let inactiveDuration = 0;
let lastFrame = 0;
let telemetryDeadline = 0;
let motorSampleDeadline = 0;
let mainRenderDeadline = 0;
let tipRenderDeadline = 0;
let motorHistory = [];
let guide;
let guidePaths;
let showBearing = true;
let routeSamples;
let assisted = false;
const lastTrim = { proximal: new THREE.Vector2(), distal: new THREE.Vector2() };
let guard;
let slide;
let incrementalFeed = false;
let retryDelay = 0;
let retryWindow = 0;
let slidingUntil = 0;
let keyboard;
let airwayPose;
let stepQposSnapshot;
const stepRotation = new THREE.Vector3();
const drivenProximal = new THREE.Vector2();
const drivenDistal = new THREE.Vector2();
// Sparse, previously verified insertion poses for recovering from a jammed
// bend. At most one pose per 0.5 mm of feed (~1.6 MB for the whole stroke).
const retreat = [];
const RETREAT_SPACING = .0005;
let trail;
let trailIndex = 0;
let trailSize = 0;

function setLoad(percent, title, detail) {
  $("#load-progress").style.width = `${percent}%`;
  $("#load-title").textContent = title;
  $("#load-detail").textContent = detail;
}

function setText(node, value) {
  if (node.textContent !== value) node.textContent = value;
}

function setRuntime(label, type = "") {
  setText($("#runtime-state"), label);
  const dot = $("#runtime-dot");
  if (dot.className !== type) dot.className = type;
}

function setControlsEnabled(enabled) {
  $(".control-rail").inert = !enabled;
  $("#sim-window").classList.toggle("pending", !enabled);
  ["#insertion", "#pause-sim", "#reset-sim", "#toggle-lung", "#toggle-passive-lock", "#focus-tip"].forEach((selector) => {
    $(selector).disabled = !enabled;
  });
  ["#proximal-pad", "#distal-pad"].forEach((selector) => {
    $(selector).setAttribute("aria-disabled", String(!enabled));
  });
}

function geometryFor(type, size) {
  let geometry;
  let rotateToZ = false;
  if (type === 2) {
    geometry = new THREE.SphereGeometry(size[0], 18, 12);
  } else if (type === 3) {
    geometry = new THREE.CapsuleGeometry(size[0], size[1] * 2, 6, 12);
    rotateToZ = true;
  } else if (type === 4) {
    geometry = new THREE.SphereGeometry(1, 18, 12);
    geometry.scale(size[0], size[1], size[2]);
  } else if (type === 5) {
    geometry = new THREE.CylinderGeometry(size[0], size[0], size[1] * 2, 18);
    rotateToZ = true;
  } else if (type === 6) {
    geometry = new THREE.BoxGeometry(size[0] * 2, size[1] * 2, size[2] * 2);
  } else {
    return null;
  }
  if (rotateToZ) geometry.rotateX(Math.PI / 2);
  return geometry;
}

function compiledMeshGeometry(meshId) {
  const vertexAddress = model.mesh_vertadr[meshId];
  const vertexCount = model.mesh_vertnum[meshId];
  const faceAddress = model.mesh_faceadr[meshId];
  const faceCount = model.mesh_facenum[meshId];
  const positions = new Float32Array(
    model.mesh_vert.slice(vertexAddress * 3, (vertexAddress + vertexCount) * 3),
  );
  const indices = new Uint32Array(
    model.mesh_face.slice(faceAddress * 3, (faceAddress + faceCount) * 3),
  );
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.BufferAttribute(positions, 3));
  geometry.setIndex(new THREE.BufferAttribute(indices, 1));
  geometry.computeVertexNormals();
  geometry.computeBoundingSphere();
  return geometry;
}

class MuJoCoGeometryView {
  constructor(targetScene) {
    this.items = [];
    const meshCache = new Map();
    const meshType = mujoco.mjtObj.mjOBJ_MESH.value;
    const table = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM.value, "front_object_table");
    for (let geomId = 0; geomId < model.ngeom; geomId += 1) {
      if (geomId === table) continue;
      const rgba = Array.from(model.geom_rgba.slice(geomId * 4, geomId * 4 + 4));
      if (rgba[3] < 0.025 || model.geom_group[geomId] >= 3) continue;
      const size = Array.from(model.geom_size.slice(geomId * 3, geomId * 3 + 3));
      const geomType = model.geom_type[geomId];
      let geometry = geometryFor(geomType, size);
      if (geomType === 7) {
        const meshId = model.geom_dataid[geomId];
        const meshName = mujoco.mj_id2name(model, meshType, meshId);
        if (meshName === "visual_mesh") continue;
        if (!meshCache.has(meshId)) meshCache.set(meshId, compiledMeshGeometry(meshId));
        geometry = meshCache.get(meshId);
      }
      if (!geometry) continue;

      const material = new THREE.MeshStandardMaterial({
        color: new THREE.Color(rgba[0], rgba[1], rgba[2]),
        roughness: 0.42,
        metalness: 0.05,
        transparent: rgba[3] < 0.99,
        opacity: rgba[3],
        side: THREE.DoubleSide,
      });
      const mesh = new THREE.Mesh(geometry, material);
      const holder = new THREE.Group();
      holder.matrixAutoUpdate = false;
      holder.add(mesh);
      targetScene.add(holder);
      this.items.push({ geomId, holder });
    }
  }

  sync() {
  const { geom_xmat, geom_xpos } = data;
    const matrix = new THREE.Matrix4();
    this.items.forEach(({ geomId, holder }) => {
      const p = geomId * 3;
      const r = geomId * 9;
      matrix.set(
        geom_xmat[r], geom_xmat[r + 1], geom_xmat[r + 2], geom_xpos[p],
        geom_xmat[r + 3], geom_xmat[r + 4], geom_xmat[r + 5], geom_xpos[p + 1],
        geom_xmat[r + 6], geom_xmat[r + 7], geom_xmat[r + 8], geom_xpos[p + 2],
        0, 0, 0, 1,
      );
      holder.matrix.copy(matrix);
    });
  }
}

class TendonView {
  constructor(targetScene) {
    const siteType = mujoco.mjtObj.mjOBJ_SITE.value;
    this.wires = Array.from({ length: 6 }, (_, index) => {
      const prefix = `wire_${index + 1}_`;
      const siteIds = [];
      for (let siteId = 0; siteId < model.nsite; siteId += 1) {
        const name = mujoco.mj_id2name(model, siteType, siteId);
        if (name?.startsWith(prefix)) siteIds.push(siteId);
      }
      const geometry = new THREE.BufferGeometry();
      geometry.setAttribute("position", new THREE.BufferAttribute(new Float32Array(siteIds.length * 3), 3));
      const color = index < 3 ? 0xed3ab7 : 0xff8a25;
      const line = new THREE.Line(geometry, new THREE.LineBasicMaterial({ color, transparent: true, opacity: 0.92 }));
      line.frustumCulled = false;
      targetScene.add(line);
      return { siteIds, geometry };
    });
  }

  sync() {
  const { site_xpos } = data;
    this.wires.forEach(({ siteIds, geometry }) => {
      const positions = geometry.attributes.position.array;
      siteIds.forEach((siteId, index) => {
        const source = siteId * 3;
        const target = index * 3;
        positions[target] = site_xpos[source];
        positions[target + 1] = site_xpos[source + 1];
        positions[target + 2] = site_xpos[source + 2];
      });
      geometry.attributes.position.needsUpdate = true;
      geometry.computeBoundingSphere();
    });
  }
}

function setupScene() {
  scene = new THREE.Scene();
  scene.background = new THREE.Color(0x152336);
  scene.fog = new THREE.FogExp2(0x152336, 1.4);

  camera = new THREE.PerspectiveCamera(42, 1, 0.0005, 8);
  camera.up.set(0, 0, 1);
  camera.position.set(-0.04, -0.72, 1.28);
  tipCamera = new THREE.PerspectiveCamera(70, 1, 0.0001, .75);
  tipCamera.up.set(0, 0, 1);

  const compact = window.matchMedia("(pointer: coarse), (max-width: 760px)").matches;
  const pixelRatio = Math.min(window.devicePixelRatio || 1, compact ? 1.5 : 2);
  renderer = new THREE.WebGLRenderer({ canvas: $("#mujoco-canvas"), antialias: true, alpha: false });
  renderer.setPixelRatio(pixelRatio);
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.15;

  tipRenderer = new THREE.WebGLRenderer({ canvas: $("#tip-canvas"), antialias: true, alpha: false });
  tipRenderer.setPixelRatio(pixelRatio);
  tipRenderer.outputColorSpace = THREE.SRGBColorSpace;
  tipRenderer.toneMapping = THREE.ACESFilmicToneMapping;
  tipRenderer.toneMappingExposure = 1.25;

  orbit = new OrbitControls(camera, renderer.domElement);
  orbit.target.set(-0.05, 0.005, 1.075);
  orbit.addEventListener("start", () => { cameraPreset = null; });
  orbit.addEventListener("change", () => { mainDirty = true; });
  orbit.enableDamping = true;
  orbit.dampingFactor = 0.08;
  orbit.minDistance = 0.035;
  orbit.maxDistance = 2.2;

  scene.add(new THREE.HemisphereLight(0xb7d8ff, 0x172033, 1.7));
  const keyLight = new THREE.DirectionalLight(0xffffff, 2.8);
  keyLight.position.set(0.2, -0.25, 1.45);
  scene.add(keyLight);
  const rimLight = new THREE.DirectionalLight(0x76baff, 1.6);
  rimLight.position.set(0.1, 0.3, 1.1);
  scene.add(rimLight);

  const grid = new THREE.GridHelper(2.4, 96, 0x466282, 0x354f6b);
  grid.rotation.x = Math.PI / 2;
  grid.position.z = 0.985;
  grid.material.transparent = true;
  grid.material.opacity = 0.45;
  scene.add(grid);
}

function invalidate() {
  mainDirty = tipDirty = true;
}

function createAirway(bytes, texture, routes) {
  const id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY.value, "pipe");
  if (id < 0) throw new Error("Missing airway body");
  const origin = new THREE.Vector3().fromArray(data.xpos, id * 3);
  const q = data.xquat;
  const i = id * 4;
  const rotation = new THREE.Quaternion(q[i + 1], q[i + 2], q[i + 3], q[i]).normalize();
  airway = new Airway(scene, bytes, texture, routes, origin, rotation);
  const select = $("#sim-path");
  function selectPath() {
    stopPreview();
    const route = Number(select.value || 7);
    airway.select(route);
    routeSamples = airway.curve.getSpacedPoints(Math.ceil(airway.curve.getLength() * 1000));
    if (guide) guide.select(guidePaths[route], airway.surface.matrixWorld);
    if (assisted) resetSimulation();
    routeLength = Number(select.dataset.length) || airway.curve.getLength() * 1000;
    updateProgress();
    invalidate();
  }
  select.addEventListener("pathchange", selectPath);
  selectPath();
}

function setOptics(enabled) {
  optics = enabled;
  orbit.minDistance = enabled ? .006 : .035;
  $("#view-optics").setAttribute("aria-pressed", String(enabled));
}

function showOverview(bench = false) {
  setOptics(false);
  cameraPreset = bench ? "bench" : "airway";
  setFollow(false);
  const center = airway.bounds.getCenter(new THREE.Vector3());
  if (bench) center.set(-.04, .005, 1.035);
  const canvas = renderer.domElement;
  const aspect = canvas.clientWidth / Math.max(1, canvas.clientHeight);
  const distance = bench ? Math.min(2.2, 1.54 / aspect + .12) : Math.max(.345, .45 / aspect);
  camera.up.set(0, 0, 1);
  orbit.target.copy(center);
  camera.position.set(-.16, -.74, .82).normalize().multiplyScalar(distance).add(center);
  orbit.update();
  invalidate();
}

function setFollow(enabled) {
  state.followTip = enabled;
  $("#focus-tip").textContent = enabled ? "Stop following" : "Follow tip";
  $("#focus-tip").classList.toggle("active", enabled);
  $("#focus-tip").setAttribute("aria-pressed", String(enabled));
}

function updateProgress() {
  const label = (routeLength * (previewing ? progress : 1)).toFixed(1) + " mm";
  setText($("#preview-value"), label);
  $("#preview-position").value = Math.round(progress * 1000);
  $("#preview-position").setAttribute("aria-valuetext", (progress * routeLength).toFixed(1) + " mm along path");
  setText($("#preview-play"), playing ? "Pause path" : previewing ? (progress >= 1 ? "Replay" : "Play path") : "Preview path");
}

function startPreview(play) {
  if (!state.lungVisible) return;
  if (play && progress >= 1) progress = 0;
  playing = play;
  if (!previewing) {
    previewing = true;
    airway.cursor.visible = true;
    $("#preview-end").disabled = false;
    $("#scope-title").textContent = "PATH CAMERA";
    $("#pause-sim").disabled = true;
    $("#pause-sim").textContent = "Robot held";
    setRuntime("Camera preview");
    showOverview();
  }
  updateProgress();
  invalidate();
}

function stopPreview() {
  if (!previewing) return;
  playing = previewing = false;
  progress = 0;
  airway.cursor.visible = false;
  $("#preview-end").disabled = true;
  $("#scope-title").textContent = "TIP CAMERA";
  $("#pause-sim").disabled = false;
  $("#pause-sim").textContent = state.paused ? "Resume simulation" : "Pause simulation";
  setRuntime(state.paused ? "Paused" : state.physicsSleeping ? "Settled" : "Running live", state.paused ? "" : "ready");
  updateProgress();
  invalidate();
}

function zoomScope(zoom) {
  $("#sim-window").classList.toggle("zoom-scope", zoom);
  $("#scope-zoom").setAttribute("aria-expanded", String(zoom));
  $("#scope-zoom").setAttribute("aria-label", (zoom ? "Shrink" : "Enlarge") + " endoscopic view");
  invalidate();
}

class CompassControl {
  constructor(pad, stateKey, angleOutput, directionOutput) {
    this.pad = $(pad);
    this.knob = this.pad.querySelector(".compass-knob");
    this.vector = state[stateKey];
    this.stateKey = stateKey;
    this.angleOutput = $(angleOutput);
    this.status = this.pad.closest(".compass-card").querySelector(".control-heading em");
    this.wireLabel = this.status.textContent;
    this.directionOutput = $(directionOutput);
    this.pointerId = null;
    this.pad.setAttribute("aria-describedby", `${this.angleOutput.id} ${this.directionOutput.id}`);
    const letters = stateKey === "proximal" ? "W A S D 8 4 2 6" : "I J K L";
    this.pad.setAttribute("aria-keyshortcuts", letters + " ArrowLeft ArrowRight Space Home");

    this.pad.addEventListener("pointerdown", (event) => {
      if (!state.ready || state.bendsLocked || this.pointerId !== null || event.button !== 0) return;
      this.pad.focus({ preventScroll: true });
      this.pointerId = event.pointerId;
      this.pad.setPointerCapture(event.pointerId);
      this.updateFromPointer(event);
    });
    this.pad.addEventListener("pointermove", (event) => {
      if (event.pointerId === this.pointerId) this.updateFromPointer(event);
    });
    const release = (event) => {
      if (event.pointerId === this.pointerId) this.pointerId = null;
    };
    this.pad.addEventListener("pointerup", release);
    this.pad.addEventListener("pointercancel", release);
    this.pad.addEventListener("lostpointercapture", release);
    this.pad.addEventListener("dblclick", () => {
      if (state.ready) this.set(0, 0);
    });
    this.pad.addEventListener("keydown", (event) => {
      if (/^Numpad[8426]$/.test(event.code)) return;
      if (!state.ready || event.altKey || event.metaKey || event.ctrlKey) return;
      const increments = {
        ArrowLeft: [-1, 0],
        ArrowRight: [1, 0],
      };
      if (event.key === " " || event.code === "Space" || event.key === "Home") {
        event.preventDefault();
        this.set(0, 0);
      } else if (increments[event.key]) {
        event.preventDefault();
        const [dx, dy] = increments[event.key];
        this.nudge(dx, dy, event.shiftKey, event.repeat);
      }
    });
  }

  updateFromPointer(event) {
    const box = this.pad.getBoundingClientRect();
    const radius = box.width / 2;
    this.set((event.clientX - box.left - radius) / (radius * 0.78), (event.clientY - box.top - radius) / (radius * 0.78));
  }

  nudge(dx, dy, fine, held) {
    if (state.bendsLocked) return;
    const { x, y } = this.vector;
    if (assisted) {
      const step = fine ? .02 : .08;
      this.set(x + dx * step, y + dy * step);
      return;
    }
    // The dial maps radius squared to bend. Step in degrees so a tap
    // works at center and a reverse tap cancels the same command.
    const limit = THREE.MathUtils.radToDeg(MAX_BEND_RAD) / 2;
    const radius = Math.hypot(x, y);
    const step = fine ? .5 : held ? 4 : 2;
    const bx = limit * radius * x + step * dx;
    const by = limit * radius * y + step * dy;
    const angle = Math.hypot(bx, by);
    if (angle < 1e-8) return this.set(0, 0);
    const scale = Math.sqrt(Math.min(1, angle / limit)) / angle;
    this.set(bx * scale, by * scale);
  }

  refreshStatus() {
    const bent = Math.hypot(this.vector.x, this.vector.y) > 1e-8;
    const label = state.bendsLocked ? "LOCKED" : assisted ? "TRIM" : bent ? "HELD" : this.wireLabel;
    setText(this.status, label);
    this.status.classList.toggle("latched", state.bendsLocked || (bent && !assisted));
    this.pad.setAttribute("aria-disabled", String(state.bendsLocked));
  }

  set(x, y, internal = false) {
    if (!internal) {
      if (state.bendsLocked) return;
      wakePhysics();
      if (state.lungVisible && state.insertionTarget > data.qpos[insertionQposAddress] + .00025) {
        // A turn can take several frames to reach the tip. Give it time to
        // open a path, then try the outstanding feed target at contact speed.
        if (state.feedBlocked && !retryWindow) retryDelay = .16;
        retryWindow = .8;
      }
    }
    const magnitude = Math.hypot(x, y);
    const scale = magnitude > 1 ? 1 / magnitude : 1;
    this.vector.x = x * scale;
    this.vector.y = y * scale;
    this.refreshStatus();
    const direction = Math.atan2(this.vector.y, this.vector.x);
    this.knob.style.left = `${50 + 39 * this.vector.x}%`;
    this.knob.style.top = `${50 + 39 * this.vector.y}%`;

    const bend = THREE.MathUtils.radToDeg(0.5 * MAX_BEND_RAD * Math.hypot(this.vector.x, this.vector.y) ** 2);
    setText(this.angleOutput, assisted ? `Trim ${Math.round(Math.min(1, magnitude) * 100)}%` : `${bend.toFixed(1)} deg`);
    setText(this.directionOutput, bend < 0.1 ? "CENTER" : `${((THREE.MathUtils.radToDeg(-direction) + 360) % 360).toFixed(0)} deg`);
  }
}

const proximalCompass = new CompassControl("#proximal-pad", "proximal", "#proximal-angle", "#proximal-direction");
const distalCompass = new CompassControl("#distal-pad", "distal", "#distal-angle", "#distal-direction");

// Lock the requested manual bends only. Feed, dynamics and wall checks
// remain active, including the normal contact-related unloading.
function setBendLock(locked) {
  keyboard.clearSteering();
  state.bendsLocked = locked;
  const button = $("#bend-lock");
  button.setAttribute("aria-pressed", String(locked));
  button.textContent = locked ? "Unlock bends (B)" : "Lock bends (B)";
  for (const dial of [proximalCompass, distalCompass]) {
    if (dial.pointerId !== null) {
      if (dial.pad.hasPointerCapture(dial.pointerId)) dial.pad.releasePointerCapture(dial.pointerId);
      dial.pointerId = null;
    }
    dial.refreshStatus();
  }
}

function toggleBendLock() {
  if (!state.ready || assisted) return;
  setBendLock(!state.bendsLocked);
}

function centerBends() {
  setBendLock(false);
  proximalCompass.set(0, 0);
  distalCompass.set(0, 0);
}

function wakePhysics() {
  stopPreview();
  invalidate();
  state.physicsSleeping = false;
  state.lastControlChange = activeTime();
  if (state.ready && !state.paused && !state.feedBlocked) setRuntime("Running live", "ready");
}

function sleepPhysics(actualInsertion) {
  state.physicsSleeping = true;
  state.insertionCommand = actualInsertion;
  data.qvel.fill(0);
  data.qacc.fill(0);
  data.qacc_warmstart.fill(0);
  applyControls();
  mujoco.mj_forward(model, data);
  setRuntime(state.feedBlocked ? "Wall limit" : "Settled", state.feedBlocked ? "" : "ready");
}

function actuatorId(name) {
  const id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR.value, name);
  if (id < 0) throw new Error(`Actuator not found: ${name}`);
  return id;
}

function motorVector(vector) {
  const result = new THREE.Vector2(vector.x, vector.y);
  const magnitude = Math.min(1, result.length());
  if (result.length() > 1) result.normalize();
  result.multiplyScalar(0.5 * magnitude);
  result.x *= -1;
  result.y *= -1;
  return result;
}

function setTendonTriplet(firstActuator, vector, wireAngles) {
  const magnitude = vector.length();
  const direction = magnitude > 1e-9 ? Math.atan2(vector.y, vector.x) : 0;
  const bend = MAX_BEND_RAD * magnitude * state.steeringScale;
  wireAngles.forEach((wireAngle, index) => {
    const actuatorIndex = firstActuator + index;
    const actuator = actuatorIds[actuatorIndex];
    const lower = model.actuator_ctrlrange[actuator * 2];
    const upper = model.actuator_ctrlrange[actuator * 2 + 1];
    const target = actuatorBaselines[actuatorIndex]
      - TENDON_RADIUS * bend * Math.cos(wireAngle - direction);
    data.ctrl[actuator] = THREE.MathUtils.clamp(target, lower, upper);
  });
}

function relativeRotationVector(firstSiteId, secondSiteId) {
  const firstOffset = firstSiteId * 9;
  const secondOffset = secondSiteId * 9;
  const first = data.site_xmat.slice(firstOffset, firstOffset + 9);
  const second = data.site_xmat.slice(secondOffset, secondOffset + 9);
  const relative = new Float64Array(9);
  for (let row = 0; row < 3; row += 1) {
    for (let column = 0; column < 3; column += 1) {
      for (let index = 0; index < 3; index += 1) {
        relative[row * 3 + column] += first[index * 3 + row]
          * second[index * 3 + column];
      }
    }
  }
  const cosine = THREE.MathUtils.clamp(
    (relative[0] + relative[4] + relative[8] - 1) / 2,
    -1,
    1,
  );
  const angle = Math.acos(cosine);
  if (angle < 1e-8) return new THREE.Vector3();
  const scale = angle / Math.max(2 * Math.sin(angle), 1e-8);
  return new THREE.Vector3(
    (relative[7] - relative[5]) * scale,
    (relative[2] - relative[6]) * scale,
    (relative[3] - relative[1]) * scale,
  );
}

function bodyRelativeRotationVector(firstBodyId, secondBodyId) {
  const firstOffset = firstBodyId * 9;
  const secondOffset = secondBodyId * 9;
  const first = data.xmat.slice(firstOffset, firstOffset + 9);
  const second = data.xmat.slice(secondOffset, secondOffset + 9);
  const relative = new Float64Array(9);
  for (let row = 0; row < 3; row += 1) {
    for (let column = 0; column < 3; column += 1) {
      for (let index = 0; index < 3; index += 1) {
        relative[row * 3 + column] += first[index * 3 + row]
          * second[index * 3 + column];
      }
    }
  }
  const cosine = THREE.MathUtils.clamp(
    (relative[0] + relative[4] + relative[8] - 1) / 2,
    -1,
    1,
  );
  const angle = Math.acos(cosine);
  if (angle < 1e-8) return new THREE.Vector3();
  const scale = angle / Math.max(2 * Math.sin(angle), 1e-8);
  return new THREE.Vector3(
    (relative[7] - relative[5]) * scale,
    (relative[2] - relative[6]) * scale,
    (relative[3] - relative[1]) * scale,
  );
}

function quaternionRotationVector(qposAddress) {
  const { qpos } = data;
  let w = qpos[qposAddress];
  let x = qpos[qposAddress + 1];
  let y = qpos[qposAddress + 2];
  let z = qpos[qposAddress + 3];
  if (w < 0) {
    w = -w;
    x = -x;
    y = -y;
    z = -z;
  }
  const vectorNorm = Math.hypot(x, y, z);
  if (vectorNorm < 1e-10) return new THREE.Vector3();
  const angle = 2 * Math.atan2(vectorNorm, THREE.MathUtils.clamp(w, -1, 1));
  return new THREE.Vector3(x, y, z).multiplyScalar(angle / vectorNorm);
}

function slew(drive, request, elapsed) {
  const dx = request.x - drive.x, dy = request.y - drive.y;
  const fraction = Math.min(1, elapsed * 2.5 / Math.max(1e-9, Math.hypot(dx, dy)));
  drive.x += dx * fraction;
  drive.y += dy * fraction;
}

function applyControls(elapsed = 0) {
  if (!state.ready) return;
  slew(drivenProximal, state.proximal, elapsed);
  slew(drivenDistal, state.distal, elapsed);
  const proximalMotor = motorVector(drivenProximal);
  const distalDesired = motorVector(drivenDistal);
  const distalRotation = relativeRotationVector(interfaceSiteId, tipSiteId);
  const measuredDistal = new THREE.Vector2(
    0.00838 * distalRotation.y + 0.40178 * distalRotation.z,
    -0.40419 * distalRotation.y,
  );
  if (elapsed && state.steeringScale === 1) distalFeedback.addScaledVector(distalDesired.clone().sub(measuredDistal), 0.03);
  if (distalFeedback.length() > 0.3) distalFeedback.setLength(0.3);
  const distalMotor = new THREE.Vector2(
    0.94 * proximalMotor.x - 0.026 * proximalMotor.y,
    0.92 * proximalMotor.y,
  ).add(distalDesired).add(distalFeedback);
  if (distalMotor.length() > 2) distalMotor.setLength(2);

  setTendonTriplet(0, proximalMotor, PROXIMAL_WIRE_ANGLES);
  setTendonTriplet(3, distalMotor, DISTAL_WIRE_ANGLES);
  data.ctrl[actuatorIds[6]] = state.insertionCommand;
}

function resetSimulation() {
  if (!state.ready) return;
  keyboard.clear();
  setBendLock(false);
  if (guard.patch.active.size) guard.restoreWall();
  lastTrim.proximal.set(0, 0);
  lastTrim.distal.set(0, 0);
  mujoco.mj_resetDataKeyframe(model, data, 0);
  state.insertionTarget = 0;
  incrementalFeed = false;
  state.insertionCommand = 0;
  state.physicsSleeping = false;
  state.lastControlChange = activeTime();
  state.steeringScale = 1;
  state.feedBlocked = false;
  state.boundaryLimitedUntil = retryDelay = retryWindow = slidingUntil = 0;
  distalFeedback.set(0, 0);
  filteredActiveRotation.set(0, 0, 0);
  trailSize = retreat.length = 0;
  drivenProximal.set(0, 0);
  drivenDistal.set(0, 0);
  motorHistory = [];
  $("#insertion").value = "0";
  $("#insertion-value").textContent = "0.0 mm";
  proximalCompass.set(0, 0);
  distalCompass.set(0, 0);
  applyControls();
  enforcePassiveBaseGuide();
  mujoco.mj_forward(model, data);
  guard.accept(data, true);
  rememberDepth();
  if (!state.lungVisible) airwayPose = { qpos: data.qpos.slice(), proximal: { ...state.proximal }, distal: { ...state.distal }, scale: 1, locked: state.passiveDebugLocked };
  updateTipCamera();
  showOverview(!state.lungVisible);
}

function initializePassiveGuide() {
  // Measure guide exits at home, including v1's five short transition joints.
  const names = [];
  for (let id = 0; id < model.njnt; id++) {
    const name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT.value, id);
    if (name?.startsWith("cable_stiffJ_")) names.push(name);
  }
  const base = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY.value, "slid_base");
  if (base < 0) throw new Error("Missing slider base");
  passiveGuideJoints = names.map(name => {
    const id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT.value, name);
    if (id < 0) throw new Error("Missing guide joint " + name);
    return {
      id, qpos: model.jnt_qposadr[id],
      dof: model.jnt_dofadr[id],
      guideExit: PASSIVE_GUIDE_FRONT_M - (data.xanchor[id * 3] - data.xpos[base * 3]),
      maximumAngle: model.jnt_range[id * 2 + 1],
    };
  });
}

function initializePassiveFollower() {
  // Spread each original span's total curvature over its new links.
  const upstreamCount = passiveGuideJoints.length - 20 - TIP_CURVATURE_RAMP.length;
  passiveFollowerJoints = passiveGuideJoints.slice(20).map((joint, index) => {
    const span = index < 2 ? index : 2 + Math.floor((index - 2) / 5);
    return {
      ...joint,
      weight: (PASSIVE_FOLLOW_WEIGHTS[span] ?? 0) * PASSIVE_FOLLOW_RATIO / (index < 2 ? 1 : 5),
      blend: TIP_CURVATURE_RAMP[index - upstreamCount],
    };
  });
  activeBaseBodyId = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY.value, "active_tdcr_base");
  proximalEndBodyId = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY.value, "seg2_body");
  if (activeBaseBodyId < 0 || proximalEndBodyId < 0) {
    throw new Error("Active-segment reference bodies are missing from the model.");
  }
}

function applyPassiveFollower() {
  if (state.passiveDebugLocked) return;
  const { qvel, qfrc_applied } = data;
  const activeRotation = bodyRelativeRotationVector(activeBaseBodyId, proximalEndBodyId);
  activeRotation.x = 0;
  const alpha = THREE.MathUtils.clamp(
    timestep / (PASSIVE_FOLLOW_FILTER_S + timestep),
    0,
    1,
  );
  filteredActiveRotation.lerp(activeRotation, alpha);

  const upstream = quaternionRotationVector(passiveFollowerJoints[passiveFollowerJoints.length - TIP_CURVATURE_RAMP.length - 1].qpos);
  upstream.x = 0;
  passiveFollowerJoints.forEach(({ qpos, dof, maximumAngle, weight, blend }) => {
    const shortLink = blend !== undefined;
    const desired = shortLink
      ? upstream.clone().multiplyScalar(5 / 6).lerp(
          filteredActiveRotation.clone().multiplyScalar(.0036111 / .021), blend)
      : filteredActiveRotation.clone().multiplyScalar(weight);
    if (maximumAngle > 0 && desired.length() > maximumAngle) desired.setLength(maximumAngle);
    const current = quaternionRotationVector(qpos);
    const torque = current.multiplyScalar(shortLink ? -.42 : -PASSIVE_FOLLOW_STIFFNESS)
      .addScaledVector(desired, shortLink ? .66 : PASSIVE_FOLLOW_STIFFNESS);
    const damping = shortLink ? .008 : PASSIVE_FOLLOW_DAMPING;
    torque.x -= damping * qvel[dof];
    torque.y -= damping * qvel[dof + 1];
    torque.z -= damping * qvel[dof + 2];
    if (torque.length() > PASSIVE_FOLLOW_MAX_TORQUE) torque.setLength(PASSIVE_FOLLOW_MAX_TORQUE);
    qfrc_applied[dof] += torque.x;
    qfrc_applied[dof + 1] += torque.y;
    qfrc_applied[dof + 2] += torque.z;
  });
}

function enforcePassiveBaseGuide() {
  if (insertionQposAddress < 0) return;
  const { qpos, qvel, qacc, qacc_warmstart, qfrc_applied } = data;
  const insertion = qpos[insertionQposAddress];
  passiveGuideJoints.forEach(({ qpos: address, dof, guideExit }) => {
    if (!state.passiveDebugLocked && insertion > guideExit) return;
    qpos[address] = 1;
    qpos[address + 1] = 0;
    qpos[address + 2] = 0;
    qpos[address + 3] = 0;
    for (let axis = 0; axis < 3; axis += 1) {
      qvel[dof + axis] = 0;
      qacc[dof + axis] = 0;
      qacc_warmstart[dof + axis] = 0;
      qfrc_applied[dof + axis] = 0;
    }
  });
}

function setLungEnabled(enabled) {
  if (!enabled) {
    // Free-space practice cannot become a starting pose inside the wall.
    airwayPose = {
      qpos: data.qpos.slice(), proximal: { ...state.proximal }, distal: { ...state.distal },
      scale: state.steeringScale, locked: state.passiveDebugLocked,
    };
    if (state.feedBlocked) stopFeedAtPose();
    state.feedBlocked = false;
    state.steeringScale = 1;
  } else if (airwayPose) {
    data.qpos.set(airwayPose.qpos);
    data.qvel.fill(0);
    data.qacc_warmstart.fill(0);
    data.qfrc_applied.fill(0);
    state.passiveDebugLocked = airwayPose.locked;
    updateLockButton();
    state.steeringScale = airwayPose.scale;
    proximalCompass.set(airwayPose.proximal.x, airwayPose.proximal.y, true);
    distalCompass.set(airwayPose.distal.x, airwayPose.distal.y, true);
    stopFeedAtPose();
    state.feedBlocked = false;
    drivenProximal.copy(airwayPose.proximal);
    drivenDistal.copy(airwayPose.distal);
    distalFeedback.set(0, 0);
    filteredActiveRotation.set(0, 0, 0);
    applyControls();
    airwayPose = null;
  }
  trailSize = 0;
  state.lungVisible = enabled;
  airway.visible = enabled;
  $(".path-tools").inert = !enabled;
  $("#view-airway").disabled = !enabled;
  $("#scope-zoom").disabled = !enabled;
  if (!enabled) zoomScope(false);
  $("#scope-title").textContent = enabled ? "TIP CAMERA" : "AIRWAY OFF";
  invalidate();
  if (lungFlexId >= 0 && lungCollisionMasks) {
    model.flex_contype[lungFlexId] = enabled ? lungCollisionMasks.contype : 0;
    model.flex_conaffinity[lungFlexId] = enabled ? lungCollisionMasks.conaffinity : 0;
  }
  mujoco.mj_forward(model, data);
  if (enabled && !guard.accept(data, true)) throw new Error("Invalid airway pose");
  $("#toggle-lung").textContent = `Airway model: ${enabled ? "on" : "off"}`;
  $("#toggle-lung").classList.toggle("active", enabled);
  $("#toggle-lung").setAttribute("aria-pressed", String(enabled));
  state.boundaryLimitedUntil = retryDelay = retryWindow = slidingUntil = 0;
  $("#boundary-status").classList.remove("limited");
  $("#boundary-status").classList.toggle("disabled", !enabled);
  $("#boundary-label").textContent = enabled
    ? "WALL GUARD ON"
    : "FREE SPACE";
  $("#airway-mode-note").innerHTML = enabled
    ? "<b>Airway contact on</b><br>Steer gently before the fork. If the tip stops, turn to resume or retract a few millimetres."
    : "<b>Free-space practice</b><br>Turning the airway back on restores your last pose in the airway. Reset returns to the entrance.";
}

function handleCameraKey(event) {
  // The keypad steers even if Num Lock maps a key to an arrow.
  if (/^Numpad[8426]$/.test(event.code)) return;
  if (!state.ready || event.target !== event.currentTarget || event.altKey || event.metaKey || event.ctrlKey) return;
  const offset = camera.position.clone().sub(orbit.target);
  const angle = Math.PI / 24;
  switch (event.key) {
    case "Home":
      event.preventDefault();
      focusMainCameraOnTip();
      return;
    case "ArrowLeft":
    case "ArrowRight":
      offset.applyAxisAngle(camera.up, event.key === "ArrowLeft" ? angle : -angle);
      break;
    case "PageUp":
    case "PageDown": {
      const side = new THREE.Vector3().crossVectors(camera.up, offset).normalize();
      const polar = offset.angleTo(camera.up);
      const target = THREE.MathUtils.clamp(polar + (event.key === "PageUp" ? -angle : angle), 0.01, Math.PI - 0.01);
      offset.applyAxisAngle(side, target - polar);
      break;
    }
    case "+":
    case "=":
    case "-":
      offset.multiplyScalar(event.key === "-" ? 1.12 : 1 / 1.12);
      break;
    default:
      return;
  }
  event.preventDefault();
  cameraPreset = null;
  camera.position.copy(orbit.target).add(offset);
  orbit.update();
}

function updateLockButton() {
  $("#toggle-passive-lock").textContent = `Passive section: ${state.passiveDebugLocked ? "locked" : "follow"}`;
  $("#toggle-passive-lock").classList.toggle("active", state.passiveDebugLocked);
  $("#toggle-passive-lock").setAttribute("aria-pressed", String(state.passiveDebugLocked));
}

function nudgeFeed(change, held = false) {
  const slider = $("#insertion");
  const depth = data.qpos[insertionQposAddress] * 1000;
  const requested = Number(slider.value);
  // Take over a long slider move at the current pose. Limit the lead of
  // held keys so release stops promptly, even if rendering slows down.
  const pending = (requested - depth) * Math.sign(change);
  const start = state.feedBlocked || pending < -1.25 || (!incrementalFeed && pending > 1)
    ? depth : requested;
  if (held && start === requested && pending > 1.25 && !state.feedBlocked) return;
  slider.value = start + change;
  slider.dispatchEvent(new Event("input"));
  incrementalFeed = true;
}

function setWallYield(enabled) {
  guide.yielding = enabled;
  $("#wall-yield").setAttribute("aria-pressed", String(enabled));
  $("#wall-yield").textContent = enabled ? "Wall: flexible (F)" : "Wall: rigid (F)";
  if (assisted) {
    $("#airway-mode-note").innerHTML = enabled
      ? "<b>Guided kinematics · flexible wall</b><br>Local wall motion up to 0.15 mm. Illustrative only. F resets to rigid."
      : "<b>Guided kinematics · rigid wall</b><br>Hold ↑ / ↓ to move. Use the dials to trim. F allows up to 0.15 mm of wall motion.";
  }
}

function toggleWall() {
  if (!assisted || previewing) return;
  setWallYield(!guide.yielding);
  if (!guide.yielding) resetSimulation();
  $("#scene-stage").focus({ preventScroll: true });
}

function toggleGuide() {
  if (!state.ready || !guide) return;
  stopPreview();
  if (!state.lungVisible) setLungEnabled(true);
  if (state.passiveDebugLocked) {
    state.passiveDebugLocked = false;
    updateLockButton();
  }
  assisted = !assisted;
  $("#wall-yield").hidden = !assisted;
  $("#bend-lock").hidden = assisted;
  $("#sim-window").classList.toggle("assisted", assisted);
  $("#bend-guide").setAttribute("aria-pressed", String(assisted));
  $("#bend-guide").textContent = assisted ? "Bend assist: on (G)" : "Bend assist: off (G)";
  $("#toggle-lung").disabled = $("#toggle-passive-lock").disabled = assisted;
  if (!assisted) $("#airway-mode-note").innerHTML =
    "<b>Airway contact on</b><br>Steer gently before the fork. Turn or retract if the tip stops.";
  setWallYield(false);
  resetSimulation();
  $("#scene-stage").focus({ preventScroll: true });
}

function setupControls() {
  $("#bend-lock").addEventListener("click", toggleBendLock);
  $("#wall-yield").addEventListener("click", toggleWall);
  $("#bend-guide").addEventListener("click", toggleGuide);
  keyboard = bindKeys($("#sim-window"), {
    enabled: () => state.ready && windowInView,
    proximal: proximalCompass,
    distal: distalCompass,
    feed: nudgeFeed,
    pause: () => $(previewing ? "#preview-play" : "#pause-sim").click(),
    reset: resetSimulation,
    lock: toggleBendLock,
    center: centerBends,
    guide: toggleGuide,
    wall: toggleWall,
    hint() {
      if (assisted || previewing || !state.lungVisible) return;
      showBearing = !showBearing;
      invalidate();
    },
  });
  $("#scope-zoom").addEventListener("click", () => zoomScope(!$("#sim-window").classList.contains("zoom-scope")));
  document.addEventListener("keydown", event => {
    if (event.key === "Escape" && !$("dialog[open]")) zoomScope(false);
  });
  $("#view-airway").addEventListener("click", () => showOverview());
  $("#view-bench").addEventListener("click", () => showOverview(true));
  $("#view-tip").addEventListener("click", () => focusMainCameraOnTip());
  $("#view-optics").addEventListener("click", () => focusMainCameraOnTip(!optics));
  $("#preview-play").addEventListener("click", () => startPreview(!playing));
  $("#preview-end").addEventListener("click", () => {
    stopPreview();
    $("#preview-play").focus({ preventScroll: true });
  });
  $("#preview-position").addEventListener("input", event => {
    progress = Number(event.target.value) / 1000;
    startPreview(false);
  });
  for (const [selector, change] of [["#retract", -1], ["#advance", 1]]) {
    $(selector).addEventListener("click", () => nudgeFeed(change));
  }
  $("#scene-stage").addEventListener("keydown", handleCameraKey);
  $("#insertion").addEventListener("input", (event) => {
    wakePhysics();
    state.feedBlocked = false;
    retryDelay = retryWindow = 0;
    state.boundaryLimitedUntil = 0;
    incrementalFeed = false;
    const millimetres = Number(event.target.value);
    state.insertionTarget = millimetres / 1000;
    $("#insertion-value").textContent = `${millimetres.toFixed(1)} mm`;
  });
  $("#pause-sim").addEventListener("click", () => {
    keyboard.clear();
    state.paused = !state.paused;
    $("#pause-sim").textContent = state.paused ? "Resume simulation" : "Pause simulation";
    const runningLabel = state.feedBlocked ? "Wall limit" : state.physicsSleeping ? "Settled" : "Running live";
    setRuntime(state.paused ? "Paused" : runningLabel, state.paused ? "" : "ready");
  });
  $("#reset-sim").addEventListener("click", resetSimulation);
  $("#toggle-lung").addEventListener("click", () => {
    wakePhysics();
    setBendLock(false);
    setLungEnabled(!state.lungVisible);
  });
  $("#toggle-passive-lock").addEventListener("click", () => {
    wakePhysics();
    stepQposSnapshot.set(data.qpos);
    stepRotation.copy(filteredActiveRotation);
    state.passiveDebugLocked = !state.passiveDebugLocked;
    filteredActiveRotation.set(0, 0, 0);
    enforcePassiveBaseGuide();
    mujoco.mj_forward(model, data);
    if (state.lungVisible && !guard.accept(data)) {
      state.passiveDebugLocked = !state.passiveDebugLocked;
      restorePhysicsStep(data.time);
      showLimit(activeTime());
    }
    trailSize = 0;
    updateLockButton();
  });
  $("#focus-tip").addEventListener("click", () => {
    stopPreview();
    if (!state.followTip) focusMainCameraOnTip();
    setFollow(!state.followTip);
  });

  $("#retry-sim").addEventListener("click", () => {
    if (location.hash !== "#simulation") history.replaceState(history.state, "", "#simulation");
    location.reload();
  });
}

setupControls();

function resizeRenderer(targetRenderer, targetCamera) {
  const canvas = targetRenderer.domElement;
  const width = Math.max(1, canvas.clientWidth);
  const height = Math.max(1, canvas.clientHeight);
  const dpr = targetRenderer.getPixelRatio();
  // Three.js floors the drawing-buffer dimensions, including fractional DPRs.
  if (canvas.width !== Math.floor(width * dpr) || canvas.height !== Math.floor(height * dpr)) {
    targetRenderer.setSize(width, height, false);
    targetCamera.aspect = width / height;
    targetCamera.updateProjectionMatrix();
  }
}

// Project a short look-ahead on the original route through the tip camera.
// This cue never changes a control or pose. Hide it if the operator has
// entered a different branch or the reference falls behind the camera.
function updateBearing(tip) {
  const ring = $("#look-ahead");
  ring.hidden = true;
  if (!showBearing || assisted || !state.lungVisible) return;
  let closest = 0, best = Infinity;
  for (let i = 0; i < routeSamples.length; i++) {
    const d = tip.distanceToSquared(routeSamples[i]);
    if (d < best) { closest = i; best = d; }
  }
  if (best > .012 ** 2 || tip.distanceToSquared(airway.target.position) <= .005 ** 2) return;
  const aim = routeSamples[Math.min(closest + 12, routeSamples.length - 1)].clone();
  tipCamera.updateMatrixWorld();
  aim.applyMatrix4(tipCamera.matrixWorldInverse);
  if (aim.z >= 0) return;
  aim.applyMatrix4(tipCamera.projectionMatrix);
  const radius = Math.hypot(aim.x, aim.y);
  const scale = Math.max(1, radius / .8);
  ring.style.left = (50 + 50 * aim.x / scale) + "%";
  ring.style.top = (50 - 50 * aim.y / scale) + "%";
  ring.classList.toggle("edge", radius > .8);
  ring.style.setProperty("--angle", (Math.atan2(-aim.y, aim.x) + Math.PI / 4) + "rad");
  ring.hidden = false;
}

function updateTipCamera() {
  if (tipSiteId < 0) return;
  if (previewing) {
    $("#look-ahead").hidden = true;
    airway.preview(tipCamera, progress);
    return;
  }
  const p = tipSiteId * 3;
  const r = tipSiteId * 9;
  const position = new THREE.Vector3(data.site_xpos[p], data.site_xpos[p + 1], data.site_xpos[p + 2]);
  const forward = new THREE.Vector3(data.site_xmat[r], data.site_xmat[r + 3], data.site_xmat[r + 6]).normalize();
  const up = new THREE.Vector3(data.site_xmat[r + 2], data.site_xmat[r + 5], data.site_xmat[r + 8]).normalize();
  tipCamera.position.copy(position).addScaledVector(forward, -.001);
  tipCamera.up.copy(up);
  tipCamera.lookAt(position.clone().addScaledVector(forward, 0.1));
  updateBearing(position);
  if (optics) {
    const shift = position.addScaledVector(forward, -.003).sub(orbit.target);
    orbit.target.add(shift);
    camera.position.add(shift);
  } else if (state.followTip) {
    orbit.target.lerp(position, 0.12);
  }
}

function focusMainCameraOnTip(detail = false) {
  setOptics(detail);
  cameraPreset = null;
  stopPreview();
  invalidate();
  if (tipSiteId < 0 || interfaceSiteId < 0) return;
  const tipOffset = tipSiteId * 3;
  const interfaceOffset = interfaceSiteId * 3;
  const tip = new THREE.Vector3().fromArray(data.site_xpos, tipOffset);
  const interfacePosition = new THREE.Vector3().fromArray(data.site_xpos, interfaceOffset);
  const axis = tip.clone().sub(interfacePosition).normalize();
  const rotationOffset = tipSiteId * 9;
  const up = new THREE.Vector3(
    data.site_xmat[rotationOffset + 2],
    data.site_xmat[rotationOffset + 5],
    data.site_xmat[rotationOffset + 8],
  ).normalize();
  if (detail) {
    // View the bore along the local axis of the actual MJCF shell.
    axis.set(data.site_xmat[rotationOffset], data.site_xmat[rotationOffset + 3],
      data.site_xmat[rotationOffset + 6]).normalize();
  }
  const side = new THREE.Vector3().crossVectors(axis, up);
  if (side.lengthSq() < 1e-8) side.set(0, 1, 0);
  side.normalize();

  const target = detail ? tip.clone().addScaledVector(axis, -.003) : interfacePosition.clone().lerp(tip, .55);
  camera.position.copy(target)
    .addScaledVector(side, detail ? .009 : .075)
    .addScaledVector(up, detail ? .003 : .03)
    .addScaledVector(axis, detail ? .011 : -.012);
  camera.up.copy(up);
  orbit.target.copy(target);
  camera.lookAt(target);
  orbit.update();
}

function updateTelemetry(now) {
  if (now < telemetryDeadline || tipSiteId < 0) return;
  telemetryDeadline = now + 90;
  const offset = tipSiteId * 3;
  setText($("#sim-time"), `${data.time.toFixed(2)} s`);
  setText($("#tip-x"), `${(data.site_xpos[offset] * 1000).toFixed(1)} mm`);
  setText($("#tip-y"), `${(data.site_xpos[offset + 1] * 1000).toFixed(1)} mm`);
  setText($("#tip-z"), `${(data.site_xpos[offset + 2] * 1000).toFixed(1)} mm`);
  const distance = new THREE.Vector3().fromArray(data.site_xpos, offset).distanceTo(airway.target.position);
  setText($("#to-target"), state.lungVisible ? (distance * 1000).toFixed(1) + " mm" : "–");
  const wall = assisted ? { count: 0 } : airwayContactMetrics();
  setText($("#contacts"), assisted ? "–" : String(wall.count));
  const limited = state.lungVisible && (now < state.boundaryLimitedUntil || state.feedBlocked);
  const withdrawing = state.insertionTarget < data.qpos[insertionQposAddress] - .00025;
  $("#boundary-status").classList.toggle("limited", limited && !(assisted && distance <= .005));
  setText($("#boundary-label"), !state.lungVisible ? "FREE SPACE" : limited ? (withdrawing ? "BACKING OUT" : "WALL LIMIT · TURN OR RETRACT") : data.time < slidingUntil ? "SLIDING" : wall.count ? "WALL CONTACT" : "WALL GUARD ON");
  if (assisted) {
    const mode = guide.yielding ? "FLEXIBLE WALL" : "RIGID WALL";
    setText($("#boundary-label"), (distance <= .005 ? "WITHIN 5 MM" : limited ? "WALL LIMIT" : "GUIDED") + " · " + mode);
  }
  setText($("#feed-actual"), (Math.max(0, data.qpos[insertionQposAddress]) * 1000).toFixed(1) + " mm");
}

function airwayContactMetrics() {
  let count = 0;
  let penetration = 0;
  if (!state.lungVisible || lungFlexId < 0 || !data.ncon) return { count, penetration };
  // Both the contact snapshot and each element are owned Embind handles.
  const contacts = data.contact;
  try {
    const n = Math.min(data.ncon, contacts.size());
    for (let i = 0; i < n; i++) {
      const contact = contacts.get(i);
      try {
        const flex = contact.flex;
        if (flex[0] !== lungFlexId && flex[1] !== lungFlexId) continue;
        count++;
        penetration = Math.max(penetration, -contact.dist);
      } finally {
        contact.delete();
      }
    }
  } finally {
    contacts.delete();
  }
  return { count, penetration };
}

function restorePhysicsStep(time) {
  data.qpos.set(stepQposSnapshot);
  filteredActiveRotation.copy(stepRotation);
  data.time = time;
  data.qvel.fill(0);
  data.qacc.fill(0);
  data.qacc_warmstart.fill(0);
  data.qfrc_applied.fill(0);
  mujoco.mj_forward(model, data);
}

function stopFeedAtPose() {
  const depth = THREE.MathUtils.clamp(data.qpos[insertionQposAddress], 0, INSERTION_LIMIT_M);
  state.insertionTarget = state.insertionCommand = depth;
  $("#insertion").value = depth * 1000;
  $("#insertion-value").textContent = (depth * 1000).toFixed(1) + " mm";
}

function showLimit(now) {
  state.boundaryLimitedUntil = now + AIRWAY_LIMIT_NOTICE_MS;
  telemetryDeadline = 0;
  invalidate();
}

function rememberDepth() {
  const depth = data.qpos[insertionQposAddress];
  while (retreat.length > 1 && retreat.at(-1).depth > depth) retreat.pop();
  if (!retreat.length || depth - retreat.at(-1).depth >= RETREAT_SPACING) {
    retreat.push({ depth, pose: data.qpos.slice() });
  }
}

// A single-step rollback can leave the shaft wedged at a branch. Unload
// into a recent verified pose, keeping the original simulation timestamp.
function releaseWall(time) {
  const depth = stepQposSnapshot[insertionQposAddress];
  const withdrawing = state.insertionTarget < depth - .00025;
  if (withdrawing && retreat.length) {
    // A high-curvature jam may reject even the first withdrawal step. Recover
    // at a slightly shallower depth that this same insertion already reached.
    // Never interpolate a shortcut through the wall or load a free-space pose.
    const backTo = Math.max(state.insertionTarget, depth - .001);
    while (retreat.length > 1 && retreat.at(-1).depth > backTo) retreat.pop();
    const earlier = retreat.at(-1);
    if (earlier.depth < depth) {
      stepQposSnapshot.set(earlier.pose);
      trailSize = 0;
    }
  }
  for (let i = 1; i <= trailSize; i++) {
    const pose = trail[(trailIndex + trail.length - i) % trail.length];
    if (pose[insertionQposAddress] > depth + .0002) break;
    stepQposSnapshot.set(pose);
    if (depth - pose[insertionQposAddress] >= .0003 || i >= 2) break;
  }
  trailSize = 0;
  restorePhysicsStep(time);
  guard.accept(data, true);
}

function limitBoundaryControl(now) {
  showLimit(now);
  // Keep the requested dial positions. Unload both tendon groups together,
  // clear the feedback integrator and cancel latent forward travel.
  state.steeringScale = Math.max(.6, state.steeringScale * .94);
  distalFeedback.set(0, 0);
  filteredActiveRotation.set(0, 0, 0);
  state.insertionCommand = data.qpos[insertionQposAddress];
  if (!state.feedBlocked) retryDelay = .065;
  state.feedBlocked = state.insertionTarget > state.insertionCommand + .00025;
  applyControls();
}

function normalizedMotorSignals() {
  return actuatorIds.map((actuator, index) => {
    const lower = model.actuator_ctrlrange[actuator * 2];
    const upper = model.actuator_ctrlrange[actuator * 2 + 1];
    if (index < 6) {
      const baseline = actuatorBaselines[index];
      const span = Math.max(Math.abs(upper - baseline), Math.abs(lower - baseline), 1e-9);
      return THREE.MathUtils.clamp((data.ctrl[actuator] - baseline) / span, -1, 1);
    }
    return THREE.MathUtils.clamp((data.ctrl[actuator] - lower) / Math.max(upper - lower, 1e-9), 0, 1);
  });
}

function drawMotorChart(now) {
  if (now < motorSampleDeadline) return;
  motorSampleDeadline = now + MOTOR_SAMPLE_INTERVAL_MS;
  const canvas = $("#motor-chart");
  const context = canvas.getContext("2d");
  const width = Math.max(1, canvas.clientWidth);
  const height = Math.max(1, canvas.clientHeight);
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const pixelWidth = Math.round(width * dpr);
  const pixelHeight = Math.round(height * dpr);
  if (canvas.width !== pixelWidth || canvas.height !== pixelHeight) {
    canvas.width = pixelWidth;
    canvas.height = pixelHeight;
  }
  context.setTransform(dpr, 0, 0, dpr, 0, 0);
  context.clearRect(0, 0, width, height);

  const left = 24;
  const right = width - 7;
  const top = 8;
  const bottom = height - 16;
  context.strokeStyle = "rgba(116, 139, 170, 0.18)";
  context.lineWidth = 1;
  [-1, -0.5, 0, 0.5, 1].forEach((value) => {
    const y = top + ((1 - value) / 2) * (bottom - top);
    context.beginPath();
    context.moveTo(left, y);
    context.lineTo(right, y);
    context.stroke();
  });
  context.fillStyle = "#687a93";
  context.font = '10px "SFMono-Regular", Consolas, monospace';
  context.textAlign = "right";
  context.fillText("+1", left - 4, top + 3);
  context.fillText("0", left - 4, (top + bottom) / 2 + 3);
  context.fillText("-1", left - 4, bottom + 3);

  motorHistory.push({ timestamp: now / 1000, values: normalizedMotorSignals() });
  const latestTime = now / 1000;
  const windowStart = latestTime - MOTOR_HISTORY_SECONDS;
  while (motorHistory.length && motorHistory[0].timestamp < windowStart) motorHistory.shift();

  MOTOR_COLORS.forEach((color, motorIndex) => {
    context.beginPath();
    context.strokeStyle = color;
    context.lineWidth = motorIndex === 6 ? 1.7 : 1.35;
    let started = false;
    motorHistory.forEach((sample) => {
      const x = left + ((sample.timestamp - windowStart) / MOTOR_HISTORY_SECONDS) * (right - left);
      const y = top + ((1 - sample.values[motorIndex]) / 2) * (bottom - top);
      if (!started) {
        context.moveTo(x, y);
        started = true;
      } else {
        context.lineTo(x, y);
      }
    });
    if (started) context.stroke();
  });
  context.fillStyle = "#586b84";
  context.textAlign = "left";
  context.fillText("-4 s", left, height - 4);
  context.textAlign = "right";
  context.fillText("now", right, height - 4);
}

// Freeze the chart, control timeout and contact notices together while the demo
// is out of view. A user's explicit pause is independent of page visibility.
function activeTime(timestamp = performance.now()) {
  return (suspendedAt ?? timestamp) - inactiveDuration;
}

function syncAnimation() {
  if (!state.ready) return;
  const now = performance.now();
  if (document.hidden || !windowInView || $("dialog[open]")) {
    keyboard.clear();
    suspendedAt ??= now;
    if (frameId !== null) cancelAnimationFrame(frameId);
    frameId = null;
    return;
  }
  if (frameId !== null) return;
  if (suspendedAt !== null) {
    inactiveDuration += now - suspendedAt;
    suspendedAt = null;
  }
  invalidate();
  lastFrame = activeTime(now);
  mainRenderDeadline = tipRenderDeadline = telemetryDeadline = 0;
  frameId = requestAnimationFrame(animate);
}

function observeVisibility() {
  const resize = new ResizeObserver(entries => {
    if (cameraPreset && entries.some(entry => entry.target === renderer.domElement)) {
      showOverview(cameraPreset === "bench");
    }
    invalidate();
  });
  resize.observe(renderer.domElement);
  resize.observe(tipRenderer.domElement);
  document.addEventListener("visibilitychange", syncAnimation);
  const dialogs = new MutationObserver(syncAnimation);
  document.querySelectorAll("dialog").forEach((dialog) => {
    dialogs.observe(dialog, { attributes: true, attributeFilter: ["open"] });
  });
  if ("IntersectionObserver" in window) {
    const observer = new IntersectionObserver((entries) => {
      windowInView = entries[entries.length - 1].isIntersecting;
      syncAnimation();
    });
    observer.observe($("#sim-window"));
  }
  syncAnimation();
}

function useTrim(p, d) {
  proximalCompass.set(p.x, p.y, true);
  distalCompass.set(d.x, d.y, true);
}

function advanceGuide(depth, withdrawing) {
  let ok = guide.tryStep(data, depth, state.proximal, state.distal);
  if (!ok && withdrawing) {
    // Release trim gradually if it is pinning the tip against a branch.
    // Every retry still has to pass the same swept wall checks.
    for (const scale of [.75, .5, .25, 0]) {
      if (!lastTrim.proximal.lengthSq() && !lastTrim.distal.lengthSq()) break;
      const p = lastTrim.proximal.clone().multiplyScalar(scale);
      const d = lastTrim.distal.clone().multiplyScalar(scale);
      if (guide.tryStep(data, depth, p, d)) {
        useTrim(p, d);
        ok = true;
        break;
      }
    }
  }
  if (ok) {
    lastTrim.proximal.copy(state.proximal);
    lastTrim.distal.copy(state.distal);
  } else {
    // Discard rejected steering as well as the pose, especially before ↓.
    useTrim(lastTrim.proximal, lastTrim.distal);
  }
  return ok;
}

function stepGuided(elapsed) {
  const q = data.qpos;
  const tip = new THREE.Vector3();
  let depth = q[insertionQposAddress];
  const error = state.insertionTarget - depth;
  const distance = THREE.MathUtils.clamp(error, -.10 * elapsed, .10 * elapsed);
  // Solve and check the entire shaft at small intervals on both strokes.
  const steps = Math.max(1, Math.ceil(Math.abs(distance) / .0004));
  let stopped = false;
  for (let i = 0; i < steps; i++) {
    if (distance >= 0 && tip.fromArray(data.site_xpos, 3 * tipSiteId).distanceTo(airway.target.position) <= .0015) {
      useTrim(lastTrim.proximal, lastTrim.distal);
      stopped = true;
      break;
    }
    const next = depth + distance / steps;
    if (!advanceGuide(next, distance < 0)) {
      stopped = true;
      break;
    }
    depth = next;
  }
  data.time += elapsed;
  state.insertionCommand = depth;
  data.ctrl[actuatorIds[6]] = depth;
  state.feedBlocked = stopped;
  const reached = tip.fromArray(data.site_xpos, 3 * tipSiteId).distanceTo(airway.target.position) <= .005;
  if (stopped) stopFeedAtPose();
  state.physicsSleeping = stopped || Math.abs(state.insertionTarget - depth) < 1e-8;
  setRuntime(reached ? "Within 5 mm" : stopped ? "Wall limit" : "Guided", stopped && !reached ? "" : "ready");
  invalidate();
}

function animate(timestamp) {
  frameId = requestAnimationFrame(animate);
  const now = activeTime(timestamp);
  const elapsed = Math.min(0.032, Math.max(0, (now - lastFrame) / 1000));
  const delta = Math.min(.15, Math.max(0, (now - lastFrame) / 1000));
  lastFrame = now;
  keyboard.tick(delta);
  if (playing) {
    progress = Math.min(1, progress + delta * .018 / airway.curve.getLength());
    if (progress >= 1) playing = false;
    updateProgress();
    invalidate();
  }
  if (assisted && !previewing && !state.paused && !state.physicsSleeping) {
    stepGuided(elapsed);
  } else if (!previewing && !state.paused && !state.physicsSleeping) {
    invalidate();
    const actualInsertion = insertionQposAddress >= 0
      ? data.qpos[insertionQposAddress]
      : state.insertionCommand;
    // A rejected step rolls back data.time. Count active frame time so
    // repeated rejections cannot freeze or continually postpone a retry.
    retryDelay = Math.max(0, retryDelay - elapsed);
    retryWindow = Math.max(0, retryWindow - elapsed);
    if (state.feedBlocked && retryDelay === 0 && retryWindow > 0) {
      state.feedBlocked = false;
      state.boundaryLimitedUntil = 0;
    }
    const inAirwayContact = data.time < slidingUntil || airwayContactMetrics().count > 0;
    const target = state.feedBlocked ? Math.min(actualInsertion, state.insertionTarget) : state.insertionTarget;
    if (!state.feedBlocked) state.steeringScale = Math.min(1, state.steeringScale + elapsed * 1.2);
    applyControls(elapsed);

    const steps = Math.max(1, Math.min(24, Math.round(elapsed / timestep)));
    let contactedDuringStep = inAirwayContact;
    let boundaryLimited = false;
    for (let index = 0; index < steps; index++) {
      const previousTime = data.time;
      const depth = data.qpos[insertionQposAddress];
      const step = timestep * (contactedDuringStep ? CONTACT_INSERTION_RATE_MPS : INSERTION_RATE_MPS);
      const lead = contactedDuringStep ? CONTACT_INSERTION_LEAD_M : FREE_INSERTION_LEAD_M;
      state.insertionCommand = THREE.MathUtils.clamp(
        state.insertionCommand + THREE.MathUtils.clamp(target - state.insertionCommand, -step, step),
        Math.max(0, depth - lead), Math.min(INSERTION_LIMIT_M, depth + lead),
      );
      data.ctrl[actuatorIds[6]] = state.insertionCommand;
      stepQposSnapshot.set(data.qpos);
      stepRotation.copy(filteredActiveRotation);
      data.qfrc_applied.fill(0);
      enforcePassiveBaseGuide();
      applyPassiveFollower();
      mujoco.mj_step(model, data);
      enforcePassiveBaseGuide();
      if (!state.lungVisible) continue;

      // mj_step integrates qpos after evaluating contact. Refresh the rendered
      // transforms for this substep, even when withdrawing or straightening.
      mujoco.mj_kinematics(model, data);
      if (!guard.accept(data)) {
        if (!slide.resolve(data, stepQposSnapshot, timestep, state.passiveDebugLocked ? 0 : data.qpos[insertionQposAddress])) {
          releaseWall(previousTime);
          limitBoundaryControl(now);
          boundaryLimited = true;
          break;
        }
        contactedDuringStep = true;
        slidingUntil = data.time + .08;
      }
      rememberDepth();
      trail[trailIndex].set(stepQposSnapshot);
      trailIndex = (trailIndex + 1) % trail.length;
      trailSize = Math.min(trail.length, trailSize + 1);
      // Only flex contacts affect feed speed. The support and guide can
      // produce several unrelated contacts even at the home pose.
      if (!contactedDuringStep && data.ncon && airwayContactMetrics().count) contactedDuringStep = true;
    }

    const dampingRate = contactedDuringStep
      ? CONTACT_VELOCITY_DAMPING_PER_S
      : FREE_VELOCITY_DAMPING_PER_S;
    const damping = Math.exp(-dampingRate * elapsed);
    const velocities = data.qvel;
    for (let index = 0; index < velocities.length; index += 1) {
      if (index !== insertionDofAddress || contactedDuringStep) {
        velocities[index] *= damping;
        if (Math.abs(velocities[index]) < 1e-6) velocities[index] = 0;
      }
    }
    if (contactedDuringStep) data.qacc_warmstart.fill(0);

    const actualAfterStep = insertionQposAddress >= 0
      ? data.qpos[insertionQposAddress]
      : state.insertionCommand;
    const controlQuietFor = now - state.lastControlChange;
    const insertionSettled = state.feedBlocked || Math.abs(state.insertionTarget - actualAfterStep) < 0.0005;
    if (insertionSettled
      && controlQuietFor >= FREE_SLEEP_TIMEOUT_MS) {
      sleepPhysics(actualAfterStep);
    } else if (state.feedBlocked || boundaryLimited || now < state.boundaryLimitedUntil) {
      setRuntime(state.insertionTarget < actualAfterStep - .00025 ? "Retracting" : "Wall limit");
    } else if (contactedDuringStep) {
      setRuntime(data.time < slidingUntil ? "Sliding" : "Wall contact", "ready");
    } else {
      setRuntime("Running live", "ready");
    }
  }
  const renderMain = mainDirty && now >= mainRenderDeadline;
  const renderTip = tipDirty && now >= tipRenderDeadline;
  if (renderMain || renderTip) {
    guard.patch.syncNormals();
    modelView.sync();
    tendonView.sync();
    updateTipCamera();
  }
  if (renderMain) {
    mainDirty = false;
    mainRenderDeadline = now + MAIN_RENDER_INTERVAL_MS;
    orbit.update();
    resizeRenderer(renderer, camera);
    // Isolate the shell in this view only. Contact and the live tip
    // camera keep using the airway while inspecting the channel.
    if (optics) airway.group.visible = false;
    renderer.render(scene, camera);
    if (optics) airway.group.visible = state.lungVisible;
  }
  if (renderTip) {
    tipDirty = false;
    tipRenderDeadline = now + TIP_RENDER_INTERVAL_MS;
    resizeRenderer(tipRenderer, tipCamera);
    tipRenderer.render(airway.scope, tipCamera);
  }
  updateTelemetry(now);
  if (!assisted && (renderMain || (!state.paused && !previewing && !state.physicsSleeping))) drawMotorChart(now);
}

async function loadModel() {
  const [engine, xml, meshes, texture, routes, guides] = await Promise.all([
    loadMujoco(),
    fetch(MODEL_URL).then(response => {
      if (!response.ok) throw new Error("Failed to load robot model");
      return response.text();
    }),
    loadMeshes([...MODEL_ASSETS, SURFACE], ASSET_VERSION),
    new THREE.TextureLoader().loadAsync("assets/mucosa.png"),
    fetch("assets/routes3d.json").then(response => response.json()),
    fetch("assets/guide.json?v=46").then(r => r.ok ? r.json() : null).catch(() => null),
  ]);
  guidePaths = guides;
  mujoco = engine;
  setLoad(72, "Building the robot", "Compiling the model and its airway contact surface");
  const fs = mujoco.FS;
  fs.mkdir("/working");
  fs.mkdir("/working/part");
  const xmlPath = "/working/bronchoscope_web.xml";
  fs.writeFile(xmlPath, xml);
  for (const path of MODEL_ASSETS) fs.writeFile("/working/" + path, meshes.get(path));
  try {
    model = mujoco.MjModel.from_xml_path(xmlPath);

  } finally {
    fs.unlink(xmlPath);
    for (const path of MODEL_ASSETS) fs.unlink("/working/" + path);
  }
  const opt = model.opt;
  timestep = opt.timestep;
  opt.delete();
  return { surface: meshes.get(SURFACE), texture, routes };
}

async function initialize() {
  try {
    setControlsEnabled(false);
    setupScene();
    setLoad(22, "Loading MuJoCo 4.2", "Downloading the robot, airway mesh and endoscopic texture");
    const { surface, texture, routes } = await loadModel();

    data = new mujoco.MjData(model);
    stepQposSnapshot = new Float64Array(model.nq);
    trail = Array.from({ length: 24 }, () => new Float64Array(model.nq));
    mujoco.mj_resetDataKeyframe(model, data, 0);
    mujoco.mj_forward(model, data);

    actuatorIds = ["act_t1", "act_t2", "act_t3", "act_t4", "act_t5", "act_t6", "act_slid_M"].map(actuatorId);
    actuatorBaselines = actuatorIds.slice(0, 6).map((id) => data.ctrl[id]);
    tipSiteId = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE.value, "tip_center");
    interfaceSiteId = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE.value, "interface_center");
    const insertionJointId = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT.value, "slid_M");
    insertionQposAddress = insertionJointId >= 0 ? model.jnt_qposadr[insertionJointId] : -1;
    insertionDofAddress = insertionJointId >= 0 ? model.jnt_dofadr[insertionJointId] : -1;
    initializePassiveGuide();
    initializePassiveFollower();
    lungFlexId = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_FLEX.value, "bronchial_wall_nonconvex");
    if (lungFlexId < 0) throw new Error("The non-convex airway collision boundary is missing from the model.");
    lungCollisionMasks = {
      contype: model.flex_contype[lungFlexId],
      conaffinity: model.flex_conaffinity[lungFlexId],
    };
    if (tipSiteId < 0) throw new Error("The tip_center site is missing from the model.");
    if (interfaceSiteId < 0) throw new Error("The interface_center site is missing from the model.");

    modelView = new MuJoCoGeometryView(scene);
    tendonView = new TendonView(scene);
    createAirway(surface, texture, routes);
    guard = new WallGuard(airway, model, mujoco);
    slide = new WallSlide(mujoco, model, guard, passiveFollowerJoints);
    if (!guard.accept(data, true)) throw new Error("The initial scope position intersects the airway.");
    rememberDepth();
    // An interrupted download of the optional reference must not block manual steering.
    if (Array.isArray(guidePaths) && guidePaths.length === routes.length && guidePaths.every((points, i) =>
      Array.isArray(points) && points.length > 2 &&
      points.every(p => Array.isArray(p) && p.length === 3 && p.every(Number.isFinite)) &&
      points.at(-1).every((v, axis) => v === routes[i].at(-1)[axis]))) {
      guide = new BendGuide(mujoco, model, data, insertionQposAddress, tipSiteId, guard, passiveGuideJoints);
      guide.select(guidePaths[Number($("#sim-path").value || 7)], airway.surface.matrixWorld);
    } else {
      $("#bend-guide").disabled = true;
      $("#bend-guide").textContent = "Bend assist unavailable · reload to retry";
    }

    setLoad(96, "Preparing controls", "Connecting the dual compasses, insertion axis, and tip camera");
    state.ready = true;
    applyControls();
    setLungEnabled(true);
    guard.patch.syncNormals();
    modelView.sync();
    tendonView.sync();
    updateTipCamera();
    showOverview();

    setControlsEnabled(true);
    $("#load-panel").hidden = true;
    $("#load-panel").style.display = "none";
    setRuntime("Running live", "ready");
    state.lastControlChange = activeTime();
    observeVisibility();
  } catch (error) {
    console.error(error);
    state.ready = false;
    slide?.dispose();
    data?.delete();
    model?.delete();
    setControlsEnabled(false);
    $("#load-panel").hidden = true;
    $("#load-panel").style.display = "none";
    $("#scene-error").hidden = false;
    const message = error?.message || String(error);
    $("#error-message").textContent = /WebGL/i.test(message)
      ? "This simulation needs WebGL 2. Enable hardware acceleration or try a browser with WebGL 2 support."
      : message;
    setRuntime("Startup failed", "error");
  }
}

initialize();
