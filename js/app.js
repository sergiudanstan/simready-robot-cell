import * as THREE from "three";
import { OrbitControls } from "three/addons/OrbitControls.js";
import { GLTFLoader } from "three/addons/GLTFLoader.js";
import { IO_INPUTS, IO_OUTPUTS, PARTS, PLC_LINES, RUN_DEFS, STEPS } from "./data.js";
import { FRAME_DT, simulateRun } from "./sim.js";

const canvas = document.getElementById("c3d");
const loadingEl = document.getElementById("loading");
const runSel = document.getElementById("runSel");
const bannerLabel = document.getElementById("bannerLabel");
const bannerText = document.getElementById("bannerText");
const hudEl = document.getElementById("hud");
const presetsEl = document.getElementById("presets");
const playBtn = document.getElementById("play");
const nextStepBtn = document.getElementById("nextStep");
const speedSel = document.getElementById("speed");
const scrubEl = document.getElementById("scrub");
const timeEl = document.getElementById("time");
const stepNameEl = document.getElementById("stepName");
const explodeEl = document.getElementById("explode");
const tSigBtn = document.getElementById("tSig");
const tSafeBtn = document.getElementById("tSafe");
const tReachBtn = document.getElementById("tReach");

const tabPart = document.getElementById("tab-part");
const tabIo = document.getElementById("tab-io");
const tabPlc = document.getElementById("tab-plc");
const tabSeq = document.getElementById("tab-seq");
const tabRun = document.getElementById("tab-run");

// ── Three.js Scene & Renderer ────────────────────────────────────────────────────────────
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, powerPreference: "high-performance" });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.15;
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x181512);
scene.fog = new THREE.Fog(0x181512, 9.5, 22.0);

const camera = new THREE.PerspectiveCamera(42, 1, 0.05, 50);
const controls = new OrbitControls(camera, canvas);
controls.enableDamping = true;
controls.dampingFactor = 0.08;
controls.maxPolarAngle = Math.PI * 0.495;

// Warm industrial factory studio lighting
scene.add(new THREE.HemisphereLight(0xfff4e6, 0x2a2420, 0.95));
const keyLight = new THREE.DirectionalLight(0xfff5e8, 1.85);
keyLight.position.set(3.5, 6.0, 4.2);
keyLight.castShadow = true;
keyLight.shadow.mapSize.set(2048, 2048);
keyLight.shadow.camera.near = 0.5;
keyLight.shadow.camera.far = 16;
keyLight.shadow.camera.left = -4.5;
keyLight.shadow.camera.right = 4.5;
keyLight.shadow.camera.top = 4.5;
keyLight.shadow.camera.bottom = -4.5;
keyLight.shadow.bias = -0.0005;
scene.add(keyLight);

const fillLight = new THREE.DirectionalLight(0xaad4ff, 0.65);
fillLight.position.set(-4.0, 3.2, -2.5);
scene.add(fillLight);

// Concrete industrial floor + safety zone markings
const floor = new THREE.Mesh(
  new THREE.PlaneGeometry(24, 24),
  new THREE.MeshStandardMaterial({ color: 0x201d1a, roughness: 0.92, metalness: 0.05 })
);
floor.rotation.x = -Math.PI / 2;
floor.receiveShadow = true;
scene.add(floor);

const grid = new THREE.GridHelper(16, 32, 0x453a32, 0x2c2621);
grid.position.y = 0.002;
scene.add(grid);

// Yellow hazard floor tape around cell perimeter
function addFloorTape(x1, z1, x2, z2) {
  const dx = x2 - x1, dz = z2 - z1;
  const len = Math.hypot(dx, dz);
  const tape = new THREE.Mesh(
    new THREE.PlaneGeometry(len, 0.065),
    new THREE.MeshBasicMaterial({ color: 0xeab308 })
  );
  tape.rotation.x = -Math.PI / 2;
  tape.rotation.z = -Math.atan2(dz, dx);
  tape.position.set((x1 + x2) / 2, 0.004, (z1 + z2) / 2);
  scene.add(tape);
}
addFloorTape(-1.55, 1.15, 2.75, 1.15);
addFloorTape(-1.55, -1.25, -1.55, 1.15);
addFloorTape(-1.55, -1.25, 2.75, -1.25);
addFloorTape(2.75, -1.25, 2.75, 1.15);

// ── Dynamic Scene State ──────────────────────────────────────────────────────────────────
let layout = null;
let currentRun = null;
let simTime = 0;
let playing = true;
let showSignals = true;
let showSafety = false;
let showReach = false;
let explodeVal = 0;
let lastFrameIdx = -1;

// Articulated UR5e pivot nodes
const ur5ePivots = {};
// Stack light meshes
const stackMeshes = {};
// Explodable groups
const explodeEntries = [];
// Workpiece meshes
let workpieceMeshes = [];
// Overlay groups
const signalGroup = new THREE.Group();
const safetyGroup = new THREE.Group();
const reachGroup = new THREE.Group();
scene.add(signalGroup, safetyGroup, reachGroup);

let photoBeamMesh = null;
let curtainMesh = null;
let beltArrows = [];

// Click-to-inspect raycaster
const raycaster = new THREE.Raycaster();
const pointer = new THREE.Vector2();
let selectedPartKey = null;

function mapNodeToPartKey(name) {
  const n = (name || "").toLowerCase();
  if (n.startsWith("robot_ur5e")) return "robot_ur5e";
  if (n.startsWith("packing_table")) return "packing_table";
  if (n.startsWith("conveyor")) return "conveyor";
  if (n.startsWith("klt_tote")) return "klt_tote";
  if (n.startsWith("blue_crate")) return "blue_crate";
  if (n.startsWith("pallet")) return "pallet";
  if (n.startsWith("guard_fence")) return "guard_fence";
  if (n.startsWith("barrier_fence")) return "barrier_fence";
  if (n.startsWith("stack_light")) return "stack_light";
  if (n.startsWith("photo_eye")) return "photo_eye";
  if (n.startsWith("workpiece_a")) return "workpiece_a";
  if (n.startsWith("workpiece_b")) return "workpiece_b";
  return null;
}

function buildUR5eHierarchy(root, basePos) {
  // Collect meshes belonging to each UR5e link from loaded GLB
  const buckets = {
    ur5e_base: [],
    ur5e_shoulder: [],
    ur5e_upperarm: [],
    ur5e_forearm: [],
    ur5e_wrist1: [],
    ur5e_wrist2: [],
    ur5e_wrist3: [],
    gripper_body: [],
    finger_left: [],
    finger_right: [],
  };

  const toMove = [];
  root.traverse((obj) => {
    if (!obj.name || !obj.name.startsWith("robot_ur5e__")) return;
    if (obj.name.includes("__gripper_collar")) {
      toMove.push(["gripper_body", obj]);
      return;
    }
    for (const key of Object.keys(buckets)) {
      if (obj.name.includes(`__${key}`)) {
        toMove.push([key, obj]);
        break;
      }
    }
  });

  // Build exact pivot chain matching js/sim.js fkUR5e()
  const gBase = new THREE.Group();
  gBase.position.set(basePos[0], basePos[1], basePos[2]);
  gBase.rotation.y = Math.PI;
  scene.add(gBase);

  const gJ1 = new THREE.Group();
  gJ1.position.set(0, 0.163, 0);
  gBase.add(gJ1);

  const gJ2Static = new THREE.Group();
  gJ2Static.position.set(0, 0, -0.138);
  gJ2Static.rotation.z = -Math.PI / 2;
  gJ1.add(gJ2Static);
  const gJ2 = new THREE.Group();
  gJ2Static.add(gJ2);

  const gJ3 = new THREE.Group();
  gJ3.position.set(0, 0.425, 0.131);
  gJ2.add(gJ3);

  const gJ4Static = new THREE.Group();
  gJ4Static.position.set(0, 0.392, 0);
  gJ4Static.rotation.z = -Math.PI / 2;
  gJ3.add(gJ4Static);
  const gJ4 = new THREE.Group();
  gJ4Static.add(gJ4);

  const gJ5 = new THREE.Group();
  gJ5.position.set(0, 0, -0.127);
  gJ4.add(gJ5);

  const gJ6 = new THREE.Group();
  gJ6.position.set(0, 0.100, 0);
  gJ5.add(gJ6);

  const gTool = new THREE.Group();
  gTool.position.set(0, 0, -0.100);
  gTool.rotation.y = Math.PI;
  gJ6.add(gTool);

  const gFingerL = new THREE.Group();
  const gFingerR = new THREE.Group();
  gTool.add(gFingerL, gFingerR);

  const parentMap = {
    ur5e_base: gBase,
    ur5e_shoulder: gJ1,
    ur5e_upperarm: gJ2,
    ur5e_forearm: gJ3,
    ur5e_wrist1: gJ4,
    ur5e_wrist2: gJ5,
    ur5e_wrist3: gJ6,
    gripper_body: gTool,
    finger_left: gFingerL,
    finger_right: gFingerR,
  };

  for (const [key, obj] of toMove) {
    obj.position.set(0, 0, 0);
    obj.rotation.set(0, 0, 0);
    obj.scale.set(1, 1, 1);
    parentMap[key].add(obj);
  }

  ur5ePivots.j1 = gJ1;
  ur5ePivots.j2 = gJ2;
  ur5ePivots.j3 = gJ3;
  ur5ePivots.j4 = gJ4;
  ur5ePivots.j5 = gJ5;
  ur5ePivots.j6 = gJ6;
  ur5ePivots.fingerL = gFingerL;
  ur5ePivots.fingerR = gFingerR;
}

function buildOverlays() {
  // 1. Photo-eye laser beam (Signals overlay)
  const p = layout.pick_pos;
  const beamGeo = new THREE.CylinderGeometry(0.004, 0.004, 0.52, 10);
  beamGeo.rotateX(Math.PI / 2);
  const beamMat = new THREE.MeshBasicMaterial({ color: 0x4ade80, transparent: true, opacity: 0.8 });
  photoBeamMesh = new THREE.Mesh(beamGeo, beamMat);
  photoBeamMesh.position.set(p[0] + 0.06, p[1] + 0.04, p[2]);
  signalGroup.add(photoBeamMesh);

  // Conveyor direction chevrons along the 90° arc
  const arc = layout.conveyor_arc;
  const arrowGeo = new THREE.ConeGeometry(0.032, 0.085, 6);
  arrowGeo.rotateX(Math.PI / 2);
  const arrowMat = new THREE.MeshBasicMaterial({ color: 0x22d3ee, transparent: true, opacity: 0.85 });
  beltArrows = [];
  for (let i = 0; i < 6; i++) {
    const m = new THREE.Mesh(arrowGeo, arrowMat);
    signalGroup.add(m);
    beltArrows.push({ mesh: m, offset: i / 6 });
  }

  // 2. Safety light curtain plane (Safety overlay)
  const sc = layout.safety_curtain;
  const w = sc.x_max - sc.x_min;
  const curtMat = new THREE.MeshBasicMaterial({
    color: 0xfbbf24,
    transparent: true,
    opacity: 0.16,
    side: THREE.DoubleSide,
    depthWrite: false,
  });
  curtainMesh = new THREE.Mesh(new THREE.PlaneGeometry(w, sc.height), curtMat);
  curtainMesh.position.set((sc.x_min + sc.x_max) / 2, sc.height / 2, sc.z);
  safetyGroup.add(curtainMesh);
  // Light curtain posts
  const postMat = new THREE.MeshStandardMaterial({ color: 0xfacc15, roughness: 0.4, metalness: 0.3 });
  for (const x of [sc.x_min, sc.x_max]) {
    const post = new THREE.Mesh(new THREE.BoxGeometry(0.045, sc.height, 0.045), postMat);
    post.position.set(x, sc.height / 2, sc.z);
    safetyGroup.add(post);
  }
  safetyGroup.visible = showSafety;

  // 3. UR5e 850 mm working reach dome (Reach overlay)
  const rb = layout.robot_base;
  const dome = new THREE.Mesh(
    new THREE.SphereGeometry(0.85, 28, 18, 0, Math.PI * 2, 0, Math.PI * 0.65),
    new THREE.MeshBasicMaterial({ color: 0x22d3ee, wireframe: true, transparent: true, opacity: 0.25 })
  );
  dome.position.set(rb[0], rb[1] + 0.163, rb[2]);
  reachGroup.add(dome);
  reachGroup.visible = showReach;
}

function buildWorkpieces(count, types) {
  for (const m of workpieceMeshes) scene.remove(m);
  workpieceMeshes = [];
  const matA = new THREE.MeshStandardMaterial({ color: 0x3b82f6, metalness: 0.55, roughness: 0.32 });
  const matB = new THREE.MeshStandardMaterial({ color: 0xf97316, metalness: 0.45, roughness: 0.35 });
  const geoA = new THREE.BoxGeometry(0.050, 0.044, 0.050);
  const geoB = new THREE.CylinderGeometry(0.024, 0.024, 0.044, 24);

  for (let i = 0; i < count; i++) {
    const isB = types[i] === "B";
    const mesh = new THREE.Mesh(isB ? geoB : geoA, isB ? matB : matA);
    mesh.name = isB ? `workpiece_b_${i}` : `workpiece_a_${i}`;
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    mesh.visible = false;
    scene.add(mesh);
    workpieceMeshes.push(mesh);
  }
}

// ── UI Rendering Helpers ─────────────────────────────────────────────────────────────────
function renderPartTab(key) {
  const p = PARTS[key];
  if (!p) {
    tabPart.innerHTML = `<p class="dim">Click any SimReady fixture, robot link, or workpiece in the 3D cell to inspect its metadata and source asset.</p>`;
    return;
  }
  tabPart.innerHTML = `
    <h3>${p.title}</h3>
    <div class="kv">
      <div class="k">Cell Tag</div><div class="tag mono">${p.tag}</div>
      <div class="k">Source</div><div class="mono">${p.source}</div>
      <div class="k">Asset ID</div><div class="mono">${p.asset}</div>
      <div class="k">License</div><div>${p.license}</div>
    </div>
    <p>${p.role}</p>
  `;
}

function renderIoTab(frame) {
  const io = frame.io;
  const inHtml = IO_INPUTS.map((d) => {
    const key = d.addr.replace(".", "_");
    const on = !!io[key];
    const isFault = (key === "I0_3" || key === "I0_4") && !on;
    return `<div class="io ${on ? "on" : ""} ${isFault ? "fault on" : ""}" title="${d.desc}">
      <span>${d.sym}</span><span class="a">${d.addr}</span>
    </div>`;
  }).join("");
  const outHtml = IO_OUTPUTS.map((d) => {
    const key = d.addr.replace(".", "_");
    const on = !!io[key];
    const cls = key === "Q0_5" && on ? "fault on" : on ? "out on" : "";
    return `<div class="io ${cls}" title="${d.desc}">
      <span>${d.sym}</span><span class="a">${d.addr}</span>
    </div>`;
  }).join("");
  const jHtml = frame.q
    .map((rad, i) => `<div class="jbox mono"><b>J${i + 1}</b> ${(rad * 180 / Math.PI).toFixed(1)}°</div>`)
    .join("");
  tabIo.innerHTML = `
    <h4>PLC Digital Inputs (DI)</h4><div class="iogrid">${inHtml}</div>
    <h4>PLC Digital Outputs (DO)</h4><div class="iogrid">${outHtml}</div>
    <h4>UR5e Joint Angles</h4><div class="jgrid">${jHtml}</div>
    <h4>TCP World Position (m)</h4>
    <div class="mono dim">X: ${frame.tcp[0].toFixed(3)} &nbsp; Y: ${frame.tcp[1].toFixed(3)} &nbsp; Z: ${frame.tcp[2].toFixed(3)}</div>
  `;
}

function renderPlcTab(frame) {
  const isErr = frame.stepId === "S9" && frame.io.Q0_5;
  tabPlc.innerHTML = `<div class="prog">${PLC_LINES.map((l) => {
    const cur = l.step === frame.stepId;
    const cls = cur ? (isErr ? "err" : "cur") : "";
    return `<div class="${cls}">${l.code.replace(/</g, "&lt;")}</div>`;
  }).join("")}</div>`;
}

function renderSeqTab(frame) {
  tabSeq.innerHTML = `<table class="seq">${STEPS.map((s) => {
    const cur = s.id === frame.stepId ? "cur" : "";
    return `<tr class="${cur}"><td class="mono tag">${s.id}</td><td><b>${s.name}</b><br><span class="dim">${s.desc}</span></td></tr>`;
  }).join("")}</table>`;
}

function renderRunLog(frame) {
  tabRun.innerHTML = `<div class="events">${currentRun.events
    .map((e) => {
      const past = e.t <= frame.t ? "" : "past";
      const flt = e.fault ? "fault" : "";
      return `<div class="${past} ${flt}" data-t="${e.t}"><span class="t">${e.t.toFixed(2)}s</span>${e.msg}</div>`;
    })
    .join("")}</div>`;
  tabRun.querySelectorAll("[data-t]").forEach((el) => {
    el.onclick = () => {
      simTime = parseFloat(el.dataset.t);
      playing = false;
      playBtn.textContent = "Play";
      applyFrame();
    };
  });
}

function setCameraPreset(camDef) {
  camera.position.set(...camDef.pos);
  controls.target.set(...camDef.target);
  controls.update();
}

function applyFrame() {
  if (!currentRun || !currentRun.frames.length) return;
  const idx = Math.min(currentRun.frames.length - 1, Math.max(0, Math.floor(simTime / FRAME_DT)));
  const f = currentRun.frames[idx];

  // 1. Articulate UR5e joints
  if (ur5ePivots.j1) {
    ur5ePivots.j1.rotation.y = f.q[0];
    ur5ePivots.j2.rotation.z = -f.q[1];
    ur5ePivots.j3.rotation.z = -f.q[2];
    ur5ePivots.j4.rotation.z = -f.q[3];
    ur5ePivots.j5.rotation.y = f.q[4];
    ur5ePivots.j6.rotation.z = -f.q[5];
    const stroke = 0.017 + f.gripOpen * 0.021; // 17..38 mm half-gap
    ur5ePivots.fingerL.position.x = -stroke;
    ur5ePivots.fingerR.position.x = stroke;
  }

  // 2. Update workpieces
  f.parts.forEach((p, i) => {
    const m = workpieceMeshes[i];
    if (!m) return;
    m.visible = p.visible;
    m.position.set(p.pos[0], p.pos[1], p.pos[2]);
    m.rotation.y = p.yaw;
  });

  // 3. Update stack light emissive glow
  if (stackMeshes.green) {
    stackMeshes.green.material.emissive.setHex(f.io.Q0_3 ? 0x22c55e : 0x000000);
    stackMeshes.green.material.emissiveIntensity = f.io.Q0_3 ? 1.8 : 0.0;
  }
  if (stackMeshes.amber) {
    stackMeshes.amber.material.emissive.setHex(f.io.Q0_4 ? 0xf59e0b : 0x000000);
    stackMeshes.amber.material.emissiveIntensity = f.io.Q0_4 ? 1.8 : 0.0;
  }
  if (stackMeshes.red) {
    stackMeshes.red.material.emissive.setHex(f.io.Q0_5 ? 0xef4444 : 0x000000);
    stackMeshes.red.material.emissiveIntensity = f.io.Q0_5 ? 1.8 : 0.0;
  }

  // 4. Update Signals & Safety overlays
  if (photoBeamMesh) {
    photoBeamMesh.material.color.setHex(f.io.I0_0 ? 0xfbbf24 : 0x4ade80);
    photoBeamMesh.material.opacity = f.io.I0_0 ? 0.95 : 0.45;
  }
  const arc = layout.conveyor_arc;
  for (const a of beltArrows) {
    const frac = (a.offset + f.beltPhase) % 1.0;
    const th = arc.theta_start + (arc.theta_end - arc.theta_start) * frac;
    a.mesh.position.set(
      arc.center[0] + arc.radius * Math.cos(th),
      arc.y + 0.025,
      arc.center[2] + arc.radius * Math.sin(th)
    );
    // Tangent along decreasing theta
    const tx = Math.sin(th), tz = -Math.cos(th);
    a.mesh.rotation.y = Math.atan2(tx, tz);
    a.mesh.visible = f.io.Q0_0;
  }
  if (curtainMesh) {
    curtainMesh.material.color.setHex(f.curtainBreach ? 0xff4444 : 0xfbbf24);
    curtainMesh.material.opacity = f.curtainBreach ? 0.38 : 0.15;
    if (f.curtainBreach) safetyGroup.visible = true;
    else safetyGroup.visible = showSafety;
  }

  // 5. Explode slider offset
  for (const e of explodeEntries) {
    e.obj.position.copy(e.base).addScaledVector(e.dir, explodeVal * 0.45);
  }

  // 6. Timeline & HUD updates
  scrubEl.value = Math.round((simTime / Math.max(0.01, currentRun.duration)) * 1000);
  timeEl.textContent = `${f.t.toFixed(2)} s`;
  stepNameEl.textContent = f.faultText ? `FAULT: ${f.faultText}` : f.stepLabel;
  hudEl.innerHTML = `
    <div>
      <span class="lamp g ${f.io.Q0_3 ? "on" : ""}"></span>
      <span class="lamp a ${f.io.Q0_4 ? "on" : ""}"></span>
      <span class="lamp r ${f.io.Q0_5 ? "on" : ""}"></span>
      <b>${f.stepId}</b> · KLT: <b>${f.kltCount}/4</b> · Crate: <b>${f.crateCount}</b>
    </div>
    <div class="dim mono">Belt: ${f.io.Q0_0 ? "RUN" : "STOP"} · Grip: ${f.io.Q0_2 ? "CLOSED" : "OPEN"} · Eye: ${f.io.I0_0 ? "ON" : "OFF"}</div>
  `;

  if (idx !== lastFrameIdx) {
    lastFrameIdx = idx;
    renderIoTab(f);
    renderPlcTab(f);
    renderSeqTab(f);
    renderRunLog(f);
  }
}

function selectRun(runId) {
  const def = RUN_DEFS.find((r) => r.id === runId) || RUN_DEFS[0];
  currentRun = simulateRun(def.id, layout);
  const firstParts = currentRun.frames[0].parts;
  buildWorkpieces(firstParts.length, firstParts.map((p) => p.type));
  simTime = 0;
  lastFrameIdx = -1;
  bannerLabel.textContent = def.badge;
  bannerLabel.className = "pill" + (def.id === "grip_fault" || def.id === "estop" ? " fault" : def.id === "light_curtain" || def.id === "bin_full" ? " hold" : "");
  bannerText.textContent = def.desc;
  applyFrame();
}

// ── Event Listeners ──────────────────────────────────────────────────────────────────────
document.querySelectorAll("#tabs button").forEach((btn) => {
  btn.onclick = () => {
    document.querySelectorAll("#tabs button").forEach((b) => b.classList.remove("on"));
    document.querySelectorAll(".tab").forEach((t) => t.classList.remove("on"));
    btn.classList.add("on");
    document.getElementById(`tab-${btn.dataset.tab}`).classList.add("on");
  };
});

playBtn.onclick = () => {
  playing = !playing;
  playBtn.textContent = playing ? "Pause" : "Play";
};
nextStepBtn.onclick = () => {
  if (!currentRun) return;
  const idx = Math.floor(simTime / FRAME_DT);
  const curStep = currentRun.frames[Math.min(idx, currentRun.frames.length - 1)].stepId;
  for (let i = idx + 1; i < currentRun.frames.length; i++) {
    if (currentRun.frames[i].stepId !== curStep) {
      simTime = currentRun.frames[i].t;
      applyFrame();
      return;
    }
  }
  simTime = 0;
  applyFrame();
};
scrubEl.oninput = () => {
  if (!currentRun) return;
  simTime = (parseFloat(scrubEl.value) / 1000) * currentRun.duration;
  applyFrame();
};
explodeEl.oninput = () => {
  explodeVal = parseFloat(explodeEl.value);
  applyFrame();
};
tSigBtn.onclick = () => {
  showSignals = !showSignals;
  tSigBtn.classList.toggle("on", showSignals);
  signalGroup.visible = showSignals;
};
tSafeBtn.onclick = () => {
  showSafety = !showSafety;
  tSafeBtn.classList.toggle("on", showSafety);
  safetyGroup.visible = showSafety;
};
tReachBtn.onclick = () => {
  showReach = !showReach;
  tReachBtn.classList.toggle("on", showReach);
  reachGroup.visible = showReach;
};
window.addEventListener("keydown", (e) => {
  if (e.code === "Space" && e.target.tagName !== "INPUT" && e.target.tagName !== "SELECT") {
    e.preventDefault();
    playBtn.click();
  }
});

canvas.addEventListener("pointerdown", (e) => {
  const rect = canvas.getBoundingClientRect();
  pointer.x = ((e.clientX - rect.left) / rect.width) * 2 - 1;
  pointer.y = -((e.clientY - rect.top) / rect.height) * 2 + 1;
  raycaster.setFromCamera(pointer, camera);
  const hits = raycaster.intersectObjects(scene.children, true);
  for (const h of hits) {
    let cur = h.object;
    while (cur) {
      const pk = mapNodeToPartKey(cur.name);
      if (pk) {
        selectedPartKey = pk;
        renderPartTab(pk);
        document.querySelector('#tabs button[data-tab="part"]').click();
        return;
      }
      cur = cur.parent;
    }
  }
});

function resize() {
  const w = canvas.clientWidth, h = canvas.clientHeight;
  if (w > 0 && h > 0) {
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
  }
}
window.addEventListener("resize", resize);

// ── Boot Sequence ────────────────────────────────────────────────────────────────────────
async function boot() {
  for (const r of RUN_DEFS) {
    const opt = document.createElement("option");
    opt.value = r.id;
    opt.textContent = r.title;
    runSel.appendChild(opt);
  }
  runSel.onchange = () => selectRun(runSel.value);

  const resp = await fetch("./assets/layout.json");
  layout = await resp.json();

  for (const cam of layout.cameras) {
    const b = document.createElement("button");
    b.textContent = cam.label;
    b.onclick = () => setCameraPreset(cam);
    presetsEl.appendChild(b);
  }
  setCameraPreset(layout.cameras[0]);

  const loader = new GLTFLoader();
  loader.load(
    "./assets/cell.glb",
    (gltf) => {
      const root = gltf.scene;
      root.traverse((obj) => {
        if (obj.isMesh) {
          obj.castShadow = true;
          obj.receiveShadow = true;
        }
        if (obj.name === "stack_light__green") stackMeshes.green = obj;
        if (obj.name === "stack_light__amber") stackMeshes.amber = obj;
        if (obj.name === "stack_light__red") stackMeshes.red = obj;
      });
      scene.add(root);

      // Register explode directions for major fixtures
      const explodeDirs = {
        conveyor: new THREE.Vector3(-1.2, 0.2, 0),
        klt_tote: new THREE.Vector3(0, 0.65, 0.4),
        blue_crate: new THREE.Vector3(0.2, 0.65, -0.4),
        pallet: new THREE.Vector3(1.1, 0.1, 0),
        guard_fence: new THREE.Vector3(0, 0.2, -1.2),
        barrier_fence: new THREE.Vector3(-0.8, 0.2, 0.8),
      };
      root.traverse((obj) => {
        if (!obj.name || obj.name.startsWith("robot_ur5e__")) return;
        for (const [k, dir] of Object.entries(explodeDirs)) {
          if (obj.name.startsWith(k)) {
            explodeEntries.push({ obj, base: obj.position.clone(), dir });
            break;
          }
        }
      });

      buildUR5eHierarchy(root, layout.robot_base);
      buildOverlays();
      loadingEl.classList.add("hidden");
      playBtn.textContent = "Pause";
      selectRun("nominal");
      resize();
      window.__cellDebug = {
        ready: true,
        setState(opts = {}) {
          if (opts.run) {
            runSel.value = opts.run;
            selectRun(opts.run);
          }
          if (opts.playing !== undefined) {
            playing = !!opts.playing;
            playBtn.textContent = playing ? "Pause" : "Play";
          }
          if (opts.time !== undefined) {
            simTime = Math.max(0, Math.min(currentRun.duration, opts.time));
          }
          if (opts.camera) {
            const c = layout.cameras.find((x) => x.id === opts.camera);
            if (c) setCameraPreset(c);
          }
          if (opts.signals !== undefined) {
            showSignals = !!opts.signals;
            tSigBtn.classList.toggle("on", showSignals);
            signalGroup.visible = showSignals;
          }
          if (opts.safety !== undefined) {
            showSafety = !!opts.safety;
            tSafeBtn.classList.toggle("on", showSafety);
            safetyGroup.visible = showSafety;
          }
          if (opts.reach !== undefined) {
            showReach = !!opts.reach;
            tReachBtn.classList.toggle("on", showReach);
            reachGroup.visible = showReach;
          }
          if (opts.explode !== undefined) {
            explodeVal = opts.explode;
            explodeEl.value = String(explodeVal);
          }
          if (opts.tab) {
            const b = document.querySelector(`#tabs button[data-tab="${opts.tab}"]`);
            if (b) b.click();
          }
          applyFrame();
          renderer.render(scene, camera);
        },
        findStepTime(stepId, occurrence = 0) {
          let seen = -1;
          let prev = "";
          for (const fr of currentRun.frames) {
            if (fr.stepId === stepId && prev !== stepId) {
              seen++;
              if (seen === occurrence) return fr.t + 0.25;
            }
            prev = fr.stepId;
          }
          return 0;
        },
      };
    },
    undefined,
    (err) => {
      console.error(err);
      loadingEl.textContent = `Failed to load assets/cell.glb: ${err?.stack || err}`;
    }
  );

  let lastTs = performance.now();
  function animate(ts) {
    requestAnimationFrame(animate);
    const dt = Math.min(0.05, (ts - lastTs) / 1000);
    lastTs = ts;
    if (playing && currentRun) {
      simTime += dt * parseFloat(speedSel.value);
      if (simTime > currentRun.duration) simTime = 0;
      applyFrame();
    }
    controls.update();
    renderer.render(scene, camera);
  }
  requestAnimationFrame(animate);
}

boot();
