import assert from "node:assert/strict";
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { RUN_DEFS } from "../js/data.js";
import { fkUR5e, simulateRun, solveIK, UR5E_HOME_Q } from "../js/sim.js";

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const repoDir = path.resolve(__dirname, "..");

// 1. Validate assets/cell.glb and assets/layout.json
const glbPath = path.join(repoDir, "assets", "cell.glb");
const layoutPath = path.join(repoDir, "assets", "layout.json");
assert.ok(fs.existsSync(glbPath), "assets/cell.glb must exist");
assert.ok(fs.existsSync(layoutPath), "assets/layout.json must exist");

const glbStat = fs.statSync(glbPath);
const glbBuf = fs.readFileSync(glbPath);
const glbHeader = glbBuf.subarray(0, 4).toString("ascii");
assert.equal(glbHeader, "glTF", "cell.glb must have valid glTF magic header");
const mb = glbStat.size / (1024 * 1024);
assert.ok(mb > 0.5 && mb < 25, `cell.glb size (${mb.toFixed(2)} MB) should be between 0.5 and 25 MB`);

// Inspect glTF JSON bounds for vertical stack light, pedestal, and floor-anchored photo-eye
const jsonLen = glbBuf.readUInt32LE(12);
const gltfJson = JSON.parse(glbBuf.subarray(20, 20 + jsonLen).toString("utf8"));
function getNodePosAccessorBounds(nodeName) {
  const node = gltfJson.nodes.find((n) => n.name === nodeName);
  assert.ok(node, `Missing glTF node ${nodeName}`);
  const mesh = gltfJson.meshes[node.mesh];
  const acc = gltfJson.accessors[mesh.primitives[0].attributes.POSITION];
  return { min: acc.min, max: acc.max };
}
const postB = getNodePosAccessorBounds("stack_light__post");
assert.ok(postB.max[1] - postB.min[1] > 0.40, "stack_light__post must be vertical (+Y)");
assert.ok(postB.max[0] - postB.min[0] < 0.05, "stack_light__post X diameter must be slim");
const pedB = getNodePosAccessorBounds("robot_ur5e__pedestal");
assert.ok(Math.abs(pedB.max[1] - pedB.min[1] - 0.045) < 0.003, "robot pedestal must stand vertically (height 45 mm)");
const gB = getNodePosAccessorBounds("stack_light__green");
const aB = getNodePosAccessorBounds("stack_light__amber");
const rB = getNodePosAccessorBounds("stack_light__red");
assert.ok(gB.min[1] < aB.min[1] && aB.min[1] < rB.min[1], "stack light tiers must stack vertically green < amber < red");
const footB = getNodePosAccessorBounds("photo_eye__foot");
assert.ok(Math.abs(footB.min[1]) < 0.002, "photo_eye__foot must rest flush on floor (y=0)");
console.log(`PASS  assets/cell.glb valid glTF binary (${mb.toFixed(2)} MB) + vertical stack light, pedestal & photo-eye stand`);

const layout = JSON.parse(fs.readFileSync(layoutPath, "utf8"));
assert.equal(layout.klt_slots.length, 4, "layout.json must define 4 KLT slots");
assert.equal(layout.crate_slots.length, 2, "layout.json must define 2 blue crate slots");

// 2. Verify 6-DOF UR5e IK convergence (< 5 mm position error, downward tool axis)
const ikTargets = [
  ["pick_pos", [layout.pick_pos[0], layout.pick_pos[1] + 0.024, layout.pick_pos[2]]],
  ...layout.klt_slots.map((s, i) => [`klt_slot_${i}`, [s[0], s[1] + 0.024, s[2]]]),
  ...layout.crate_slots.map((s, i) => [`crate_slot_${i}`, [s[0], s[1] + 0.028, s[2]]]),
];
for (const [label, target] of ikTargets) {
  const q = solveIK(target, layout.robot_base, UR5E_HOME_Q, 0.0);
  assert.ok(q.every(Number.isFinite), `IK finite for ${label}`);
  const fk = fkUR5e(q, layout.robot_base);
  const errMm = Math.hypot(fk.pos[0] - target[0], fk.pos[1] - target[1], fk.pos[2] - target[2]) * 1000;
  assert.ok(errMm < 5.0, `IK error for ${label} too large: ${errMm.toFixed(2)} mm`);
  assert.ok(fk.zAxis[1] < -0.95, `TCP must point downward for ${label} (zAxis.y=${fk.zAxis[1].toFixed(3)})`);
  console.log(`PASS  IK ${label.padEnd(14)} err=${errMm.toFixed(2)} mm  down=${fk.zAxis[1].toFixed(3)}`);
}

// 3. Verify all 5 industrial simulation runs
for (const def of RUN_DEFS) {
  const res = simulateRun(def.id, layout);
  assert.ok(res.frames.length > 50, `Run ${def.id} must produce frames`);
  for (const f of res.frames) {
    assert.ok(f.q.every(Number.isFinite), `NaN joint in run ${def.id} at t=${f.t}`);
    assert.ok(f.tcp.every(Number.isFinite), `NaN tcp in run ${def.id} at t=${f.t}`);
  }
  const last = res.frames[res.frames.length - 1];
  if (def.id === "nominal") {
    assert.equal(res.summary.kltCount, 4, "Nominal run must kit 4 Type-A parts into KLT tote");
    assert.equal(res.summary.crateCount, 2, "Nominal run must sort 2 Type-B parts into Blue Crate");
    assert.equal(res.summary.faulted, false, "Nominal run must have 0 faults");
  } else if (def.id === "light_curtain") {
    assert.equal(res.summary.faulted, true);
    assert.equal(last.io.I0_3, false, "Light curtain breach must drop I0.3 SAFETY_OK");
    assert.equal(last.io.Q0_4, true, "Light curtain breach must illuminate amber stack lamp");
  } else if (def.id === "grip_fault") {
    assert.equal(res.summary.faulted, true);
    assert.equal(last.io.Q0_5, true, "Gripper fault must illuminate red stack lamp");
  } else if (def.id === "bin_full") {
    assert.equal(res.summary.kltCount, 4, "Bin full run must fill all 4 KLT slots");
    assert.equal(last.io.Q0_4, true, "Bin full run must hold with amber stack lamp");
  } else if (def.id === "estop") {
    assert.equal(res.summary.faulted, true);
    assert.equal(last.io.I0_4, false, "E-Stop must drop I0.4 ESTOP_NC");
    assert.equal(last.io.Q0_1, false, "E-Stop must de-energize robot drive Q0.1");
    assert.equal(last.io.Q0_5, true, "E-Stop must illuminate red stack lamp");
  }
  console.log(
    `PASS  Run ${def.id.padEnd(14)} frames=${String(res.frames.length).padStart(4)}  dur=${res.duration.toFixed(1)}s  KLT=${res.summary.kltCount}  Crate=${res.summary.crateCount}  fault=${res.summary.faulted}`
  );
}

console.log("\nAll industrial robot cell checks passed.");
