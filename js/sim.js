// Pure ES module discrete-time industrial robot cell simulator (zero DOM/Three.js dependencies).
// Runs identically in the browser and in Node.js verification tests.

export const FRAME_DT = 0.02; // 50 Hz simulation frames

// ── Minimal 4x4 matrix math (column-major / row-major consistent helpers) ────────────────
function matId() {
  return [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
}
function matMul(a, b) {
  const out = new Array(16).fill(0);
  for (let r = 0; r < 4; r++) {
    for (let c = 0; c < 4; c++) {
      out[r * 4 + c] =
        a[r * 4 + 0] * b[0 * 4 + c] +
        a[r * 4 + 1] * b[1 * 4 + c] +
        a[r * 4 + 2] * b[2 * 4 + c] +
        a[r * 4 + 3] * b[3 * 4 + c];
    }
  }
  return out;
}
function matTrans(x, y, z) {
  return [1, 0, 0, x, 0, 1, 0, y, 0, 0, 1, z, 0, 0, 0, 1];
}
function matRotX(a) {
  const c = Math.cos(a), s = Math.sin(a);
  return [1, 0, 0, 0, 0, c, -s, 0, 0, s, c, 0, 0, 0, 0, 1];
}
function matRotY(a) {
  const c = Math.cos(a), s = Math.sin(a);
  return [c, 0, s, 0, 0, 1, 0, 0, -s, 0, c, 0, 0, 0, 0, 1];
}
function matRotZ(a) {
  const c = Math.cos(a), s = Math.sin(a);
  return [c, -s, 0, 0, s, c, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
}

// ── UR5e Forward Kinematics in Three.js world frame (+Y up) ──────────────────────────────
// Matches the exact pivot chain constructed in js/app.js from ur5e.xml converted via USD_TO_THREE.
export const UR5E_HOME_Q = [-1.5708, -1.5708, 1.5708, -1.5708, -1.5708, 0.0];
export const TCP_TOOL_LEN = 0.105; // parallel gripper pinch center beyond attachment_site

export function fkUR5e(q, basePos) {
  let T = matTrans(basePos[0], basePos[1], basePos[2]);
  // base quat="0 0 0 -1" (180° around Y in Three.js)
  T = matMul(T, matRotY(Math.PI));
  // shoulder_link: pos (0, 0.163, 0), joint axis +Y
  T = matMul(T, matTrans(0, 0.163, 0));
  T = matMul(T, matRotY(q[0]));
  // upper_arm_link: pos (0, 0, -0.138), static rot -90° Z (from MuJoCo quat="1 0 1 0"), joint axis -Z
  T = matMul(T, matTrans(0, 0, -0.138));
  T = matMul(T, matRotZ(-Math.PI / 2));
  T = matMul(T, matRotZ(-q[1]));
  // forearm_link: pos (0, 0.425, 0.131), joint axis -Z
  T = matMul(T, matTrans(0, 0.425, 0.131));
  T = matMul(T, matRotZ(-q[2]));
  // wrist_1_link: pos (0, 0.392, 0), static rot -90° Z, joint axis -Z
  T = matMul(T, matTrans(0, 0.392, 0));
  T = matMul(T, matRotZ(-Math.PI / 2));
  T = matMul(T, matRotZ(-q[3]));
  // wrist_2_link: pos (0, 0, -0.127), joint axis +Y
  T = matMul(T, matTrans(0, 0, -0.127));
  T = matMul(T, matRotY(q[4]));
  // wrist_3_link: pos (0, 0.100, 0), joint axis -Z
  T = matMul(T, matTrans(0, 0.100, 0));
  T = matMul(T, matRotZ(-q[5]));
  // attachment_site: pos (0, 0, -0.100), tool +Z points along -Z of wrist_3 (rotY(pi) -> +Z points outward)
  T = matMul(T, matTrans(0, 0, -0.100));
  T = matMul(T, matRotY(Math.PI));
  // TCP pinch center at +Z = TCP_TOOL_LEN
  const T_tcp = matMul(T, matTrans(0, 0, TCP_TOOL_LEN));
  const pos = [T_tcp[3], T_tcp[7], T_tcp[11]];
  // Tool approach axis (+Z column of T_tcp) and finger opening axis (+X column)
  const zAxis = [T_tcp[2], T_tcp[6], T_tcp[10]];
  const xAxis = [T_tcp[0], T_tcp[4], T_tcp[8]];
  return { pos, zAxis, xAxis, T: T_tcp };
}

// ── Damped Least-Squares 6-DOF IK (position + downward tool axis + yaw) ─────────────────
function solve6x6(A, b) {
  // Gaussian elimination with partial pivoting for a 6x6 system
  const n = 6;
  const M = A.map((row, i) => [...row, b[i]]);
  for (let col = 0; col < n; col++) {
    let piv = col;
    for (let r = col + 1; r < n; r++) {
      if (Math.abs(M[r][col]) > Math.abs(M[piv][col])) piv = r;
    }
    [M[col], M[piv]] = [M[piv], M[col]];
    const d = M[col][col] || 1e-9;
    for (let j = col; j <= n; j++) M[col][j] /= d;
    for (let r = 0; r < n; r++) {
      if (r === col) continue;
      const f = M[r][col];
      for (let j = col; j <= n; j++) M[r][j] -= f * M[col][j];
    }
  }
  return M.map((row) => row[n]);
}

function solveIKOnce(targetPos, basePos, seedQ, targetYaw) {
  const q = [...seedQ];
  const desiredZ = [0, -1, 0]; // Gripper points straight down
  const desiredX = [Math.cos(targetYaw), 0, Math.sin(targetYaw)];
  const eps = 1e-4;
  const lambda = 0.03;

  function residual(fk) {
    // Residual r = target - current; Jacobian is +d(current)/dq = -d(r)/dq
    const ep = [
      targetPos[0] - fk.pos[0],
      targetPos[1] - fk.pos[1],
      targetPos[2] - fk.pos[2],
    ];
    // Tilt residual: drive zAxis -> (0, -1, 0) via x & z components + hemisphere guard
    const ezx = desiredZ[0] - fk.zAxis[0];
    const ezz = desiredZ[2] - fk.zAxis[2];
    const exz = desiredX[2] - fk.xAxis[2];
    return [ep[0], ep[1], ep[2], 0.35 * ezx, 0.35 * ezz, 0.18 * exz];
  }

  for (let iter = 0; iter < 85; iter++) {
    const cur = fkUR5e(q, basePos);
    const err = residual(cur);
    const posNorm = Math.hypot(err[0], err[1], err[2]);
    if (posNorm < 0.0005 && cur.zAxis[1] < -0.998 && Math.abs(err[5]) < 0.005) break;

    const J = Array.from({ length: 6 }, () => new Array(6).fill(0));
    for (let j = 0; j < 6; j++) {
      const q2 = [...q];
      q2[j] += eps;
      const err2 = residual(fkUR5e(q2, basePos));
      // d(current)/dq = -(err2 - err) / eps
      for (let k = 0; k < 6; k++) {
        J[k][j] = -(err2[k] - err[k]) / eps;
      }
    }

    const JTJ = Array.from({ length: 6 }, () => new Array(6).fill(0));
    const JTe = new Array(6).fill(0);
    for (let i = 0; i < 6; i++) {
      for (let j = 0; j < 6; j++) {
        let s = 0;
        for (let k = 0; k < 6; k++) s += J[k][i] * J[k][j];
        JTJ[i][j] = s + (i === j ? lambda * lambda : 0);
      }
      let se = 0;
      for (let k = 0; k < 6; k++) se += J[k][i] * err[k];
      JTe[i] = se;
    }

    const dq = solve6x6(JTJ, JTe);
    for (let j = 0; j < 6; j++) {
      q[j] += Math.max(-0.28, Math.min(0.28, dq[j]));
      const lim = j === 2 ? Math.PI * 0.95 : Math.PI * 1.95;
      q[j] = Math.max(-lim, Math.min(lim, q[j]));
    }
  }
  const fk = fkUR5e(q, basePos);
  const posErr = Math.hypot(fk.pos[0] - targetPos[0], fk.pos[1] - targetPos[1], fk.pos[2] - targetPos[2]);
  const oriPen = Math.max(0, fk.zAxis[1] + 0.99) * 2.0;
  return { q, score: posErr + oriPen };
}

export function solveIK(targetPos, basePos, seedQ = UR5E_HOME_Q, targetYaw = 0.0) {
  const dx = targetPos[0] - basePos[0];
  const dz = targetPos[2] - basePos[2];
  const pan = Math.atan2(dz, -dx);
  const seeds = [
    seedQ,
    [pan, -1.35, 1.55, -1.75, -1.5708, 0.0],
    [pan + Math.PI, -1.35, 1.55, -1.75, -1.5708, 0.0],
  ];
  let best = null;
  for (const s of seeds) {
    const res = solveIKOnce(targetPos, basePos, s, targetYaw);
    if (!best || res.score < best.score) best = res;
    if (best.score < 0.001) break;
  }
  return best.q;
}

function minJerk(u) {
  const t = Math.max(0, Math.min(1, u));
  return t * t * t * (10 + t * (-15 + 6 * t));
}

function lerpQ(qa, qb, u) {
  const s = minJerk(u);
  return qa.map((v, i) => v + (qb[i] - v) * s);
}

function arcPoint(arc, frac) {
  const th = arc.theta_start + (arc.theta_end - arc.theta_start) * Math.max(0, Math.min(1, frac));
  return [
    arc.center[0] + arc.radius * Math.cos(th),
    arc.y,
    arc.center[2] + arc.radius * Math.sin(th),
    th,
  ];
}

// ── Build Deterministic Pre-Simulated Timeline for a Selected Run ────────────────────────
export function simulateRun(runId, layout) {
  const basePos = layout.robot_base;
  const arc = layout.conveyor_arc;
  const pickBase = layout.pick_pos;
  const partH = 0.044;
  const pickTcp = [pickBase[0], pickBase[1] + partH * 0.55, pickBase[2]];
  const prePickTcp = [pickBase[0], pickBase[1] + 0.19, pickBase[2]];

  // Pre-solve smooth IK waypoints
  const qHome = [...UR5E_HOME_Q];
  const qPrePick = solveIK(prePickTcp, basePos, qHome, 0.0);
  const qPick = solveIK(pickTcp, basePos, qPrePick, 0.0);

  const qKltPre = [];
  const qKltPlace = [];
  for (const s of layout.klt_slots) {
    const pre = solveIK([s[0], s[1] + 0.24, s[2]], basePos, qHome, 0.0);
    const plc = solveIK([s[0], s[1] + partH * 0.55, s[2]], basePos, pre, 0.0);
    qKltPre.push(pre);
    qKltPlace.push(plc);
  }

  const qCratePre = [];
  const qCratePlace = [];
  for (const s of layout.crate_slots) {
    const pre = solveIK([s[0], s[1] + 0.26, s[2]], basePos, qHome, 0.0);
    const plc = solveIK([s[0], s[1] + partH * 0.65, s[2]], basePos, pre, 0.0);
    qCratePre.push(pre);
    qCratePlace.push(plc);
  }

  // Workpiece schedule per run
  const types =
    runId === "bin_full"
      ? ["A", "A", "A", "A"]
      : ["A", "B", "A", "A", "B", "A"];

  const parts = types.map((type, idx) => ({
    id: idx,
    type,
    state: "waiting", // waiting | belt | held | placed
    beltFrac: 0,
    pos: [arcPoint(arc, 0)[0], arc.y + partH / 2, arcPoint(arc, 0)[2]],
    yaw: 0,
    visible: false,
    bin: null,
    slot: -1,
  }));

  const frames = [];
  const events = [];
  let t = 0;
  let kltCount = 0;
  let crateCount = 0;
  let beltPhase = 0;
  let curQ = [...qHome];
  let gripOpen = 1.0; // 1 = open, 0 = closed

  function pushEvent(msg, fault = false) {
    events.push({ t: Number(t.toFixed(2)), msg, fault });
  }

  function recordFrame(stepId, stepLabel, io, faultText = "", curtainBreach = false) {
    // Update held part pose from live FK
    const fk = fkUR5e(curQ, basePos);
    const snapParts = parts.map((p) => {
      if (p.state === "held") {
        p.pos = [fk.pos[0], fk.pos[1], fk.pos[2]];
      }
      return {
        id: p.id,
        type: p.type,
        pos: [...p.pos],
        yaw: p.yaw,
        visible: p.visible,
        state: p.state,
        bin: p.bin,
      };
    });
    if (io.Q0_0) beltPhase += FRAME_DT * 0.45;
    frames.push({
      t: Number(t.toFixed(3)),
      stepId,
      stepLabel,
      q: [...curQ],
      tcp: [...fk.pos],
      gripOpen,
      beltPhase,
      kltCount,
      crateCount,
      io: { ...io },
      faultText,
      curtainBreach,
      parts: snapParts,
    });
    t += FRAME_DT;
  }

  function stepSegment(duration, stepId, stepLabel, fn) {
    const n = Math.max(1, Math.round(duration / FRAME_DT));
    for (let i = 0; i < n; i++) {
      const u = (i + 1) / n;
      fn(u);
    }
  }

  const baseIO = () => ({
    I0_0: false, // PHOTO_EYE
    I0_1: false, // TYPE_B_IND
    I0_2: false, // GRIP_OK
    I0_3: true,  // SAFETY_OK
    I0_4: true,  // ESTOP_NC
    I0_5: true,  // KLT_PRESENT
    Q0_0: false, // CONV_RUN
    Q0_1: true,  // ROBOT_EN
    Q0_2: false, // GRIP_CLOSE
    Q0_3: true,  // LAMP_GREEN
    Q0_4: false, // LAMP_AMBER
    Q0_5: false, // LAMP_RED
  });

  pushEvent("Cell initialized in S0_HOME — safety interlocks healthy");
  stepSegment(0.6, "S0", "S0 HOME — Ready", () => {
    recordFrame("S0", "S0 HOME — Ready", baseIO());
  });

  let faulted = false;

  for (let pIdx = 0; pIdx < parts.length; pIdx++) {
    if (faulted) break;
    const part = parts[pIdx];
    const isB = part.type === "B";
    const targetKltIdx = kltCount;
    const targetCrateIdx = crateCount;

    // S1: FEED along 90° curved roller conveyor
    part.state = "belt";
    part.visible = true;
    pushEvent(`Part #${pIdx + 1} (Type-${part.type}) entering conveyor_belt_a02`);
    stepSegment(1.6, "S1", `S1 FEED — Part #${pIdx + 1} (Type-${part.type})`, (u) => {
      part.beltFrac = u;
      const [ax, ay, az, th] = arcPoint(arc, u);
      part.pos = [ax, ay + partH / 2, az];
      part.yaw = -th;
      const io = baseIO();
      io.Q0_0 = u < 0.98;
      io.I0_0 = u >= 0.96;
      io.I0_1 = isB && io.I0_0;
      recordFrame("S1", `S1 FEED — Part #${pIdx + 1} (Type-${part.type})`, io);
    });
    // Snap cleanly to pick center
    part.pos = [pickBase[0], pickBase[1] + partH / 2, pickBase[2]];
    pushEvent(`I0.0 PHOTO_EYE triggered — classified as Type-${part.type}`);

    // S2: PRE_PICK
    const qStart = [...curQ];
    stepSegment(0.85, "S2", `S2 PRE_PICK — Approach Part #${pIdx + 1}`, (u) => {
      curQ = lerpQ(qStart, qPrePick, u);
      const io = baseIO();
      io.I0_0 = true;
      io.I0_1 = isB;
      recordFrame("S2", `S2 PRE_PICK — Approach Part #${pIdx + 1}`, io);
    });

    // S3: PICK
    stepSegment(0.55, "S3", `S3 PICK — Descend onto Part #${pIdx + 1}`, (u) => {
      curQ = lerpQ(qPrePick, qPick, u);
      const io = baseIO();
      io.I0_0 = true;
      io.I0_1 = isB;
      recordFrame("S3", `S3 PICK — Descend onto Part #${pIdx + 1}`, io);
    });

    // S4: GRASP (inject grip_fault on Part #2)
    if (runId === "grip_fault" && pIdx === 1) {
      stepSegment(0.6, "S4", "S4 GRASP — Waiting for I0.2 GRIP_OK", (u) => {
        gripOpen = Math.max(0.05, 1.0 - u * 0.95);
        const io = baseIO();
        io.I0_0 = true;
        io.I0_1 = isB;
        io.Q0_2 = true;
        io.I0_2 = false;
        recordFrame("S4", "S4 GRASP — Waiting for I0.2 GRIP_OK", io);
      });
      pushEvent("FAULT: Timeout in S4 waiting for I0.2 GRIP_OK (part slip)", true);
      const qErrStart = [...curQ];
      stepSegment(0.9, "S9", "S9 FAULT — Retracting to safe home", (u) => {
        curQ = lerpQ(qErrStart, qHome, u);
        gripOpen = Math.min(1.0, gripOpen + 0.08);
        const io = baseIO();
        io.I0_0 = true;
        io.Q0_3 = false;
        io.Q0_5 = true;
        recordFrame("S9", "S9 FAULT — GRIP_OK timeout latched", io, "Timeout in S4 waiting for GRIP_OK (I0.2)");
      });
      stepSegment(1.2, "S9", "S9 FAULT — GRIP_OK timeout latched", () => {
        const io = baseIO();
        io.I0_0 = true;
        io.Q0_1 = false;
        io.Q0_3 = false;
        io.Q0_5 = true;
        recordFrame("S9", "S9 FAULT — GRIP_OK timeout latched", io, "Timeout in S4 waiting for GRIP_OK (I0.2)");
      });
      faulted = true;
      break;
    }

    stepSegment(0.38, "S4", `S4 GRASP — Closing gripper on Part #${pIdx + 1}`, (u) => {
      gripOpen = Math.max(0.28, 1.0 - u * 0.72);
      const io = baseIO();
      io.I0_0 = true;
      io.I0_1 = isB;
      io.Q0_2 = true;
      io.I0_2 = u >= 0.75;
      recordFrame("S4", `S4 GRASP — Closing gripper on Part #${pIdx + 1}`, io);
    });
    part.state = "held";
    pushEvent(`I0.2 GRIP_OK confirmed — lifting Part #${pIdx + 1}`);

    // S5: LIFT
    stepSegment(0.55, "S5", `S5 LIFT — Clearing conveyor rails`, (u) => {
      curQ = lerpQ(qPick, qPrePick, u);
      const io = baseIO();
      io.I0_1 = isB;
      io.I0_2 = true;
      io.Q0_2 = true;
      recordFrame("S5", `S5 LIFT — Clearing conveyor rails`, io);
    });

    // S6: TRANSIT (inject light_curtain or estop mid-transit on Part #2)
    const destPre = isB ? qCratePre[targetCrateIdx % qCratePre.length] : qKltPre[targetKltIdx % qKltPre.length];
    const destPlace = isB ? qCratePlace[targetCrateIdx % qCratePlace.length] : qKltPlace[targetKltIdx % qKltPlace.length];
    const destSlot = isB ? layout.crate_slots[targetCrateIdx % layout.crate_slots.length] : layout.klt_slots[targetKltIdx % layout.klt_slots.length];
    const destLabel = isB ? `Blue Crate slot ${targetCrateIdx + 1}` : `VDA-KLT slot ${targetKltIdx + 1}`;

    if ((runId === "light_curtain" || runId === "estop") && pIdx === 1) {
      stepSegment(0.55, "S6", `S6 TRANSIT — Moving toward ${destLabel}`, (u) => {
        curQ = lerpQ(qPrePick, destPre, u * 0.52);
        const io = baseIO();
        io.I0_1 = isB;
        io.I0_2 = true;
        io.Q0_2 = true;
        recordFrame("S6", `S6 TRANSIT — Moving toward ${destLabel}`, io);
      });
      if (runId === "light_curtain") {
        pushEvent("SAFETY HOLD: Front light curtain breached (I0.3 SAFETY_OK = FALSE)", true);
        stepSegment(1.8, "S9", "S9 SAFETY HOLD — Cat-1 stop active", () => {
          const io = baseIO();
          io.I0_2 = true;
          io.I0_3 = false;
          io.Q0_1 = false;
          io.Q0_2 = true;
          io.Q0_3 = false;
          io.Q0_4 = true;
          recordFrame("S9", "S9 SAFETY HOLD — Light curtain breached", io, "Safety curtain breach (I0.3 SAFETY_OK = FALSE)", true);
        });
      } else {
        pushEvent("E-STOP: -SF1 pressed mid-transit — drives de-energized", true);
        stepSegment(1.8, "S9", "S9 E-STOP — Drives de-energized", () => {
          const io = baseIO();
          io.I0_2 = true;
          io.I0_4 = false;
          io.Q0_1 = false;
          io.Q0_2 = true;
          io.Q0_3 = false;
          io.Q0_5 = true;
          recordFrame("S9", "S9 E-STOP — -SF1 latched", io, "Emergency Stop -SF1 triggered (I0.4 = FALSE)");
        });
      }
      faulted = true;
      break;
    }

    stepSegment(1.05, "S6", `S6 TRANSIT — Slewing to ${destLabel}`, (u) => {
      curQ = lerpQ(qPrePick, destPre, u);
      const io = baseIO();
      io.I0_1 = isB;
      io.I0_2 = true;
      io.Q0_2 = true;
      recordFrame("S6", `S6 TRANSIT — Slewing to ${destLabel}`, io);
    });

    // S7: PLACE
    stepSegment(0.55, "S7", `S7 PLACE — Lowering into ${destLabel}`, (u) => {
      curQ = lerpQ(destPre, destPlace, u);
      const io = baseIO();
      io.I0_1 = isB;
      io.I0_2 = true;
      io.Q0_2 = true;
      recordFrame("S7", `S7 PLACE — Lowering into ${destLabel}`, io);
    });

    // S8: RELEASE & RETRACT
    part.state = "placed";
    part.bin = isB ? "crate" : "klt";
    part.slot = isB ? targetCrateIdx : targetKltIdx;
    part.pos = [destSlot[0], destSlot[1] + partH / 2, destSlot[2]];
    part.yaw = 0;
    if (isB) crateCount += 1;
    else kltCount += 1;
    pushEvent(`Part #${pIdx + 1} placed in ${destLabel} (KLT: ${kltCount}/4, Crate: ${crateCount})`);

    stepSegment(0.32, "S8", `S8 RELEASE — Opening gripper`, (u) => {
      gripOpen = 0.28 + u * 0.72;
      const io = baseIO();
      recordFrame("S8", `S8 RELEASE — Opening gripper`, io);
    });
    stepSegment(0.55, "S8", `S8 RETRACT — Clearing ${destLabel}`, (u) => {
      curQ = lerpQ(destPlace, destPre, u);
      const io = baseIO();
      recordFrame("S8", `S8 RETRACT — Clearing ${destLabel}`, io);
    });
  }

  if (!faulted) {
    const qEnd = [...curQ];
    stepSegment(0.85, "S0", "S0 HOME — Returning to ready posture", (u) => {
      curQ = lerpQ(qEnd, qHome, u);
      const io = baseIO();
      recordFrame("S0", "S0 HOME — Returning to ready posture", io);
    });
    if (runId === "bin_full") {
      pushEvent("KLT BIN FULL (4/4) — Holding in S9_HOLD for operator tote swap");
      stepSegment(1.5, "S9", "S9 HOLD — VDA-KLT Full (4/4), awaiting swap", () => {
        const io = baseIO();
        io.Q0_3 = false;
        io.Q0_4 = true;
        recordFrame("S9", "S9 HOLD — VDA-KLT Full (4/4), awaiting swap", io, "VDA-KLT tote full (4/4) — swap bin to resume");
      });
    } else {
      pushEvent(`Batch complete: ${kltCount} Type-A in KLT tote, ${crateCount} Type-B in Blue Crate, 0 faults`);
      stepSegment(0.8, "S0", "S0 HOME — Batch complete (0 faults)", () => {
        const io = baseIO();
        recordFrame("S0", "S0 HOME — Batch complete (0 faults)", io);
      });
    }
  }

  return {
    runId,
    duration: Number((frames.length * FRAME_DT).toFixed(2)),
    frames,
    events,
    summary: { kltCount, crateCount, faulted },
  };
}
