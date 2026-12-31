import type {
  ApproachConstraint,
  ForwardKinematicsResult,
  IKSolution,
  JointPose,
  LinkPose,
  MountConfig,
  ObstacleBox,
  RobotModel,
  Vec3,
} from "./types";
import {
  clamp,
  computeGeometricJacobian,
  computeManipulabilityEllipsoid,
  computeStaticTorques,
  computeVelocityCapabilities,
  DEG2RAD,
  mat4AxisAngle,
  mat4FromOrigin,
  mat4GetTranslation,
  mat4Mul,
  mat4TransformDir,
  mat4Translation,
  RAD2DEG,
  solveLinearSystem,
  vec3Cross,
  vec3Dist,
  vec3Dot,
  vec3Norm,
  vec3Scale,
  vec3Sub,
} from "./math";

/**
 * Forward Kinematics from world frame -> mount base -> chain joints -> TCP offset.
 */
export function computeForwardKinematics(
  robot: RobotModel,
  jointAngles: number[],
  mount: MountConfig
): ForwardKinematicsResult {
  const baseMatrix = mat4FromOrigin(mount.basePosition, mount.baseRpy);
  const linkPoses: Record<string, LinkPose> = {
    [robot.baseLink]: {
      name: robot.baseLink,
      matrix: baseMatrix,
      position: mat4GetTranslation(baseMatrix),
    },
  };

  const chainPositions: Vec3[] = [mat4GetTranslation(baseMatrix)];
  const jointPoses: JointPose[] = [];

  let currentMatrix = baseMatrix;
  let activeIdx = 0;

  for (const joint of robot.chainJoints) {
    const originMat = mat4FromOrigin(joint.origin.xyz, joint.origin.rpy);
    const jointFrame = mat4Mul(currentMatrix, originMat);

    let motionMat = jointFrame;
    if (joint.type !== "fixed") {
      const qRaw = jointAngles[activeIdx] ?? 0;
      const q =
        joint.type === "continuous"
          ? qRaw
          : clamp(qRaw, joint.limit.lower, joint.limit.upper);
      const axisWorld = vec3Norm(mat4TransformDir(jointFrame, joint.axis));
      const jPos = mat4GetTranslation(jointFrame);

      jointPoses.push({
        name: joint.name,
        position: jPos,
        axisWorld,
        type: joint.type,
        angle: q,
      });

      if (joint.type === "prismatic") {
        const trans = mat4Translation(vec3Scale(joint.axis, q));
        motionMat = mat4Mul(jointFrame, trans);
      } else {
        const rot = mat4AxisAngle(joint.axis, q);
        motionMat = mat4Mul(jointFrame, rot);
      }
      activeIdx++;
    }

    currentMatrix = motionMat;
    const childPos = mat4GetTranslation(currentMatrix);
    linkPoses[joint.child] = {
      name: joint.child,
      matrix: currentMatrix,
      position: childPos,
    };
    chainPositions.push(childPos);
  }

  const tcpLocal = mat4FromOrigin(mount.tcpOffset, mount.tcpRpy);
  const tcpMatrix = mat4Mul(currentMatrix, tcpLocal);
  const tcpPosition = mat4GetTranslation(tcpMatrix);
  const toolAxis = vec3Norm(mat4TransformDir(tcpMatrix, [0, 0, 1]));
  chainPositions.push(tcpPosition);

  return {
    linkPoses,
    chainPositions,
    jointPoses,
    tcpMatrix,
    tcpPosition,
    toolAxis,
  };
}

/**
 * Checks whether a line segment (p0 -> p1) intersects an axis-aligned obstacle box
 * inflated by linkRadius. Ignores the base pedestal contact against a table obstacle.
 */
function pointInExpandedBox(p: Vec3, box: ObstacleBox, radius: number): boolean {
  const hx = box.size[0] * 0.5 + radius;
  const hy = box.size[1] * 0.5 + radius;
  const hz = box.size[2] * 0.5 + radius;
  return (
    Math.abs(p[0] - box.center[0]) <= hx &&
    Math.abs(p[1] - box.center[1]) <= hy &&
    Math.abs(p[2] - box.center[2]) <= hz
  );
}

/**
 * Exact minimum Euclidean distance between two 3D line segments P(s) = p1 + s*(q1-p1)
 * and Q(t) = p2 + t*(q2-p2), s,t in [0, 1] (Ericson, Real-Time Collision Detection).
 */
export function distSegmentToSegment(p1: Vec3, q1: Vec3, p2: Vec3, q2: Vec3): number {
  const d1x = q1[0] - p1[0], d1y = q1[1] - p1[1], d1z = q1[2] - p1[2];
  const d2x = q2[0] - p2[0], d2y = q2[1] - p2[1], d2z = q2[2] - p2[2];
  const rx = p1[0] - p2[0], ry = p1[1] - p2[1], rz = p1[2] - p2[2];
  const a = d1x * d1x + d1y * d1y + d1z * d1z;
  const e = d2x * d2x + d2y * d2y + d2z * d2z;
  const f = d2x * rx + d2y * ry + d2z * rz;

  let s = 0;
  let t = 0;
  const EPS = 1e-10;

  if (a <= EPS && e <= EPS) {
    return Math.hypot(rx, ry, rz);
  }
  if (a <= EPS) {
    t = clamp(f / e, 0, 1);
  } else {
    const c = d1x * rx + d1y * ry + d1z * rz;
    if (e <= EPS) {
      s = clamp(-c / a, 0, 1);
    } else {
      const b = d1x * d2x + d1y * d2y + d1z * d2z;
      const denom = a * e - b * b;
      s = denom !== 0 ? clamp((b * f - c * e) / denom, 0, 1) : 0;
      t = (b * s + f) / e;
      if (t < 0) {
        t = 0;
        s = clamp(-c / a, 0, 1);
      } else if (t > 1) {
        t = 1;
        s = clamp((b - c) / a, 0, 1);
      }
    }
  }

  const c1x = p1[0] + d1x * s, c1y = p1[1] + d1y * s, c1z = p1[2] + d1z * s;
  const c2x = p2[0] + d2x * t, c2y = p2[1] + d2y * t, c2z = p2[2] + d2z * t;
  return Math.hypot(c1x - c2x, c1y - c2y, c1z - c2z);
}

/**
 * Checks link-vs-link and distal-link-vs-base-housing self-collision along the robot's
 * kinematic chain using scale-adaptive 3D capsules.
 *
 * Zero-length / co-located joint hops (e.g. spherical wrists) are merged first so
 * consecutive physical links never trigger false positives at shared joints.
 */
export function checkSelfCollisions(
  fk: ForwardKinematicsResult
): { collisionFree: boolean; collidingObstacle?: string } {
  const pts = fk.chainPositions;
  if (pts.length < 3) return { collisionFree: true };

  // Collapse near-zero joint hops (< 18 mm) into distinct physical link segments
  const nodes: Vec3[] = [pts[0]];
  let totalChainLen = 0;
  for (let i = 1; i < pts.length; i++) {
    const d = vec3Dist(pts[i], nodes[nodes.length - 1]);
    if (d >= 0.018 || i === pts.length - 1) {
      if (d >= 0.005) {
        totalChainLen += d;
        nodes.push(pts[i]);
      }
    }
  }
  const segCount = nodes.length - 1;
  if (segCount < 3) return { collisionFree: true };

  const segLengths = new Array<number>(segCount);
  const cumArc = new Array<number>(segCount + 1).fill(0);
  for (let i = 0; i < segCount; i++) {
    segLengths[i] = vec3Dist(nodes[i], nodes[i + 1]);
    cumArc[i + 1] = cumArc[i] + segLengths[i];
  }

  // Scale capsule radii proportionally to robot chain length (works for 35cm hobbyist to 2m industrial arms)
  const rBase = clamp(totalChainLen * 0.075, 0.040, 0.088);
  const rLink = clamp(totalChainLen * 0.034, 0.018, 0.042);
  const rTool = clamp(totalChainLen * 0.022, 0.014, 0.028);

  const segRadius = (idx: number) => {
    if (idx === 0) return rBase;
    if (idx === segCount - 1) return rTool;
    return rLink;
  };

  // 1. Check all non-adjacent link capsule pairs (j >= i + 2) separated by real chain arc length
  // (skipping pairs separated only by a short shoulder/wrist offset knuckle < 1.6*(ra+rb))
  for (let i = 0; i < segCount - 2; i++) {
    const a0 = nodes[i];
    const a1 = nodes[i + 1];
    const ra = segRadius(i);

    for (let j = i + 2; j < segCount; j++) {
      const rb = segRadius(j);
      const arcBetween = cumArc[j] - cumArc[i + 1];
      if (arcBetween < (ra + rb) * 1.6) {
        continue;
      }

      const dist = distSegmentToSegment(a0, a1, nodes[j], nodes[j + 1]);
      if (dist < ra + rb) {
        const label =
          i === 0 ? "Self-collision (base/shoulder)" : "Self-collision (link-link)";
        return { collisionFree: false, collidingObstacle: label };
      }
    }
  }

  // 2. Guard spherical base footprint at nodes[0] against all distal segments well beyond the shoulder
  const baseOrigin = nodes[0];
  for (let j = 2; j < segCount; j++) {
    const rb = segRadius(j);
    if (cumArc[j] < (rBase + rb) * 2.2) continue;
    const dist = distSegmentToSegment(baseOrigin, baseOrigin, nodes[j], nodes[j + 1]);
    if (dist < rBase + rb) {
      return { collisionFree: false, collidingObstacle: "Self-collision (base housing)" };
    }
  }

  return { collisionFree: true };
}

/**
 * Checks robot link chain against both scene obstacle keep-out boxes
 * and self-collision (link-vs-link & link-vs-base).
 * Skips the very first base link segment touching a table surface so tabletop mounting works cleanly.
 */
export function checkChainCollisions(
  fk: ForwardKinematicsResult,
  obstacles: ObstacleBox[],
  linkRadius = 0.025,
  checkSelf = true
): { collisionFree: boolean; collidingObstacle?: string } {
  const pts = fk.chainPositions;
  if (obstacles && obstacles.length > 0 && pts.length >= 2) {
    for (const obs of obstacles) {
      const startSeg = obs.kind === "table" ? 1 : 0;
      for (let s = startSeg; s < pts.length - 1; s++) {
        const p0 = pts[s];
        const p1 = pts[s + 1];
        const segLen = vec3Dist(p0, p1);
        const steps = Math.max(2, Math.min(8, Math.ceil(segLen / 0.05)));
        // Skip t=0 on first non-table-exempted segment if mounted on the table
        const startK = obs.kind === "table" && s === 1 ? 1 : 0;
        for (let k = startK; k <= steps; k++) {
          const t = k / steps;
          const p: Vec3 = [
            p0[0] + (p1[0] - p0[0]) * t,
            p0[1] + (p1[1] - p0[1]) * t,
            p0[2] + (p1[2] - p0[2]) * t,
          ];
          if (pointInExpandedBox(p, obs, linkRadius)) {
            return { collisionFree: false, collidingObstacle: obs.label };
          }
        }
      }
    }
  }

  if (checkSelf) {
    const selfRes = checkSelfCollisions(fk);
    if (!selfRes.collisionFree) return selfRes;
  }

  return { collisionFree: true };
}

export function getApproachAxis(approach: ApproachConstraint): Vec3 | null {
  switch (approach.mode) {
    case "any":
      return null;
    case "top-down":
      return [0, 0, -1];
    case "bottom-up":
      return [0, 0, 1];
    case "horizontal-x":
      return [1, 0, 0];
    case "horizontal-neg-x":
      return [-1, 0, 0];
    case "horizontal-y":
      return [0, 1, 0];
    case "horizontal-neg-y":
      return [0, -1, 0];
    case "custom":
      return vec3Norm(approach.axis);
  }
}

export function computeApproachErrorDeg(
  toolAxis: Vec3,
  approach?: ApproachConstraint
): number {
  if (!approach || approach.mode === "any") return 0;
  const targetAxis = getApproachAxis(approach);
  if (!targetAxis) return 0;
  const dot = clamp(vec3Dot(vec3Norm(toolAxis), targetAxis), -1, 1);
  return Math.acos(dot) * RAD2DEG;
}

export interface SolveIKOptions {
  mount: MountConfig;
  approach?: ApproachConstraint;
  initialAngles?: number[];
  obstacles?: ObstacleBox[];
  payloadKg?: number;
  maxIterations?: number;
  positionToleranceM?: number;
  multiStart?: boolean;
}

/**
 * Single Damped-Least-Squares (Levenberg-Marquardt) IK run with optional
 * approach-axis alignment and null-space joint-centering regularization.
 */
function runDlsIK(
  robot: RobotModel,
  targetPos: Vec3,
  seedAngles: number[],
  mount: MountConfig,
  approachAxis: Vec3 | null,
  maxTiltDeg: number,
  maxIterations: number,
  posTol: number
): { q: number[]; posErr: number; orientErrDeg: number; iterations: number; fk: ForwardKinematicsResult } {
  const n = robot.activeJoints.length;
  const q = seedAngles.map((v, i) => {
    const j = robot.activeJoints[i];
    return j.type === "continuous" ? v : clamp(v, j.limit.lower, j.limit.upper);
  });

  const midAngles = robot.activeJoints.map((j) =>
    j.type === "continuous" ? 0 : 0.5 * (j.limit.lower + j.limit.upper)
  );

  let fk = computeForwardKinematics(robot, q, mount);
  let posErr = vec3Dist(fk.tcpPosition, targetPos);
  let orientErrDeg = approachAxis
    ? Math.acos(clamp(vec3Dot(fk.toolAxis, approachAxis), -1, 1)) * RAD2DEG
    : 0;

  let iter = 0;
  const orientWeight = approachAxis ? 0.22 : 0;
  const useOrient = Boolean(approachAxis) && n >= 4;

  for (; iter < maxIterations; iter++) {
    if (posErr <= posTol && (!useOrient || orientErrDeg <= Math.max(2, maxTiltDeg * 0.5))) {
      break;
    }

    const { jv, jw } = computeGeometricJacobian(fk);
    const ePos = vec3Sub(targetPos, fk.tcpPosition);
    const ePosLen = Math.hypot(ePos[0], ePos[1], ePos[2]);
    // Clamp step size for stability
    const maxPosStep = 0.14;
    const scalePos = ePosLen > maxPosStep ? maxPosStep / ePosLen : 1;
    const dxPos: Vec3 = [ePos[0] * scalePos, ePos[1] * scalePos, ePos[2] * scalePos];

    const rows = useOrient ? 6 : 3;
    const J: number[][] = [jv[0], jv[1], jv[2]];
    const e: number[] = [dxPos[0], dxPos[1], dxPos[2]];

    if (useOrient && approachAxis) {
      // Axis alignment error: omega_err = toolAxis x targetAxis
      const cross = vec3Cross(fk.toolAxis, approachAxis);
      const dot = clamp(vec3Dot(fk.toolAxis, approachAxis), -1, 1);
      const angle = Math.acos(dot);
      let wx = cross[0], wy = cross[1], wz = cross[2];
      const crossLen = Math.hypot(wx, wy, wz);
      if (crossLen < 1e-6 && dot < -0.99) {
        // 180 deg antiparallel: pick arbitrary orthogonal axis
        const ref: Vec3 = Math.abs(fk.toolAxis[0]) < 0.8 ? [1, 0, 0] : [0, 1, 0];
        const ortho = vec3Norm(vec3Cross(fk.toolAxis, ref));
        wx = ortho[0] * Math.PI * 0.5;
        wy = ortho[1] * Math.PI * 0.5;
        wz = ortho[2] * Math.PI * 0.5;
      } else if (crossLen > 1e-8) {
        const clampedAngle = Math.min(angle, 0.5);
        const s = clampedAngle / crossLen;
        wx *= s;
        wy *= s;
        wz *= s;
      }
      J.push(
        jw[0].map((v) => v * orientWeight),
        jw[1].map((v) => v * orientWeight),
        jw[2].map((v) => v * orientWeight)
      );
      e.push(wx * orientWeight, wy * orientWeight, wz * orientWeight);
    }

    // Solve (J * J^T + lambda^2 I) * y = e, then dq = J^T * y
    const lambda = 0.03 + Math.min(0.08, posErr * 0.15);
    const lam2 = lambda * lambda;
    const JJt: number[][] = Array.from({ length: rows }, () => new Array(rows).fill(0));
    for (let r = 0; r < rows; r++) {
      for (let c = r; c < rows; c++) {
        let sum = 0;
        for (let k = 0; k < n; k++) sum += J[r][k] * J[c][k];
        if (r === c) sum += lam2;
        JJt[r][c] = sum;
        JJt[c][r] = sum;
      }
    }

    const y = solveLinearSystem(JJt, e);
    const dq = new Array<number>(n).fill(0);
    // Fade joint centering pull near convergence so wide-limit joints (e.g. UR5e ±2pi) converge to <2mm
    const pullGain = posErr < 0.04 ? 0.002 : 0.008;
    for (let k = 0; k < n; k++) {
      let sum = 0;
      for (let r = 0; r < rows; r++) sum += J[r][k] * y[r];
      const pull = (midAngles[k] - q[k]) * pullGain;
      dq[k] = clamp(sum + pull, -0.35, 0.35);
    }

    for (let k = 0; k < n; k++) {
      const j = robot.activeJoints[k];
      q[k] =
        j.type === "continuous"
          ? q[k] + dq[k]
          : clamp(q[k] + dq[k], j.limit.lower, j.limit.upper);
    }

    fk = computeForwardKinematics(robot, q, mount);
    posErr = vec3Dist(fk.tcpPosition, targetPos);
    orientErrDeg = approachAxis
      ? Math.acos(clamp(vec3Dot(fk.toolAxis, approachAxis), -1, 1)) * RAD2DEG
      : 0;
  }

  return { q, posErr, orientErrDeg, iterations: iter, fk };
}

/**
 * Solves Inverse Kinematics for a target world point (with optional approach-axis constraint).
 */
export function solveInverseKinematics(
  robot: RobotModel,
  targetPos: Vec3,
  options: SolveIKOptions
): IKSolution {
  const {
    mount,
    approach,
    initialAngles,
    obstacles = [],
    payloadKg = 0,
    maxIterations = 45,
    positionToleranceM = 0.012,
    multiStart = true,
  } = options;

  const approachAxis = approach ? getApproachAxis(approach) : null;
  const maxTiltDeg = approach?.maxTiltDeg ?? 180;

  // Compute target azimuth relative to base to seed Joint 0 intelligently
  const rel = vec3Sub(targetPos, mount.basePosition);
  const yawToTarget = Math.atan2(rel[1], rel[0]) - mount.baseRpy[2];

  const seeds: number[][] = [];
  if (initialAngles && initialAngles.length === robot.activeJoints.length) {
    seeds.push([...initialAngles]);
  }
  const yawSeed = [...robot.homeAngles];
  if (yawSeed.length > 0) yawSeed[0] = yawToTarget;
  seeds.push(yawSeed);

  if (multiStart) {
    // Also try opposite azimuth (+PI) for URDFs whose zero-pan faces -X (e.g. official UR5e/UR10e/reBot)
    const yawFlip = [...robot.homeAngles];
    if (yawFlip.length > 0) {
      const j0 = robot.activeJoints[0];
      const flipped = yawToTarget > 0 ? yawToTarget - Math.PI : yawToTarget + Math.PI;
      yawFlip[0] =
        j0.type === "continuous" ? flipped : clamp(flipped, j0.limit.lower, j0.limit.upper);
    }
    seeds.push(yawFlip);

    const elbowUp = [...yawSeed];
    const elbowDown = [...yawSeed];
    if (robot.activeJoints.length === 7) {
      // 7-DOF anthropomorphic arms (KUKA LBR Med, Franka Panda):
      // A2 = shoulder pitch (idx 1), A4 = elbow pitch (idx 3), A6 = wrist pitch (idx 5)
      elbowUp[1] = 0.45;
      elbowUp[3] = -1.35;
      elbowUp[5] = 1.25;
      elbowDown[1] = -0.45;
      elbowDown[3] = 1.25;
      elbowDown[5] = -1.15;
      const forwardFold = [...yawSeed];
      forwardFold[1] = 0.35;
      forwardFold[3] = 1.55;
      forwardFold[5] = 0.65;
      const straightWrist = [...yawSeed];
      straightWrist[1] = 0.55;
      straightWrist[3] = 1.35;
      straightWrist[5] = 0.0;
      seeds.push(forwardFold, straightWrist);
    } else if (elbowUp.length > 2) {
      elbowUp[1] = -0.5;
      elbowUp[2] = 1.1;
      elbowDown[1] = 0.45;
      elbowDown[2] = -1.0;
      const flipElbow = [...yawFlip];
      flipElbow[1] = -1.1;
      flipElbow[2] = 1.4;
      const flipWristDown = [...yawFlip];
      flipWristDown[1] = -1.3;
      flipWristDown[2] = 1.6;
      if (flipWristDown.length >= 6) {
        flipWristDown[3] = -1.9;
        flipWristDown[4] = -1.57;
      }
      const flipWristUp = [...yawFlip];
      flipWristUp[1] = -1.1;
      flipWristUp[2] = 1.3;
      if (flipWristUp.length >= 6) {
        flipWristUp[3] = 0.0;
        flipWristUp[4] = 1.57;
      }
      seeds.push(flipElbow, flipWristDown, flipWristUp);
    }
    seeds.push(elbowUp, elbowDown);
  }

  let best: ReturnType<typeof runDlsIK> | null = null;
  let bestCost = Number.POSITIVE_INFINITY;

  for (const seed of seeds) {
    const res = runDlsIK(
      robot,
      targetPos,
      seed,
      mount,
      approachAxis,
      maxTiltDeg,
      maxIterations,
      positionToleranceM
    );
    const orientPenalty =
      approachAxis && res.orientErrDeg > maxTiltDeg
        ? (res.orientErrDeg - maxTiltDeg) * DEG2RAD * 0.25
        : res.orientErrDeg * DEG2RAD * 0.01;
    const converged =
      res.posErr <= positionToleranceM * 1.5 &&
      (!approachAxis || res.orientErrDeg <= maxTiltDeg + 1.5);
    const colOk = converged ? checkChainCollisions(res.fk, obstacles).collisionFree : true;
    const colPenalty = colOk ? 0 : 0.45;
    const cost = res.posErr + orientPenalty + colPenalty;
    if (cost < bestCost) {
      bestCost = cost;
      best = res;
    }
    // Early exit only when cleanly converged AND collision/self-collision free
    if (
      res.posErr <= positionToleranceM &&
      (!approachAxis || res.orientErrDeg <= maxTiltDeg) &&
      colOk
    ) {
      break;
    }
  }

  const chosen = best!;
  const ellipsoid = computeManipulabilityEllipsoid(chosen.fk);
  const { torquesNm, maxTorqueRatio } = computeStaticTorques(robot, chosen.fk, payloadKg);
  const velCap = computeVelocityCapabilities(robot, chosen.fk);
  const col = checkChainCollisions(chosen.fk, obstacles);

  const success =
    chosen.posErr <= positionToleranceM * 1.5 &&
    (!approachAxis || chosen.orientErrDeg <= maxTiltDeg + 1.5);

  return {
    success,
    jointAngles: chosen.q,
    positionErrorM: chosen.posErr,
    orientationErrorDeg: chosen.orientErrDeg,
    iterations: chosen.iterations,
    fk: chosen.fk,
    ellipsoid,
    torquesNm,
    maxTorqueRatio,
    collisionFree: col.collisionFree,
    collidingObstacle: col.collidingObstacle,
    maxLinearSpeedMs: velCap.maxLinearSpeedMs,
    maxAngularSpeedDegS: velCap.maxAngularSpeedDegS,
  };
}

export interface ContinuousRollOptions {
  mount: MountConfig;
  obstacles?: ObstacleBox[];
  /** Maximum total continuous roll span to explore (deg). Default: 720 (±360°). */
  maxTotalSpanDeg?: number;
  /** Angular continuation step size (deg). Default: 20. */
  stepDeg?: number;
  /** DLS iterations per roll step. Default: 8. */
  iterationsPerStep?: number;
  /** Allowed TCP position drift during roll sweep (m). Default: 0.015. */
  positionToleranceM?: number;
  /** Allowed full 3D TCP orientation drift during roll sweep (deg). Default: 8. */
  orientationToleranceDeg?: number;
  /** Optional required angular spin speed (deg/s) enforced against URDF joint velocity limits along every step. */
  requiredAngularSpeedDegS?: number;
}

export interface ContinuousRollResult {
  /** Max continuous positive roll from initial pose (deg). */
  posRollDeg: number;
  /** Max continuous negative roll from initial pose (deg). */
  negRollDeg: number;
  /** Total uninterrupted continuous roll sweep (posRollDeg + negRollDeg). */
  totalSpanDeg: number;
  /** Equivalent symmetric ±deg roll range (totalSpanDeg / 2). */
  achievableRollDeg: number;
}

/**
 * Computes the maximum uninterrupted continuous end-effector roll sweep around
 * the TCP local +Z tool axis while holding TCP position and tool pointing axis fixed,
 * respecting all joint limits and obstacle collisions.
 *
 * Uses full 6-DOF Damped-Least-Squares continuation with true null-space joint-limit
 * avoidance (I - J# J) * gradH(q) so 7-DOF redundant arms (e.g. KUKA LBR Med 7/14,
 * Franka Panda) exploit elbow swivel and collinear wrist joints to extend roll beyond
 * the final flange joint's single-axis stop.
 */
export function computeContinuousEeRollSpan(
  robot: RobotModel,
  initialAngles: number[],
  options: ContinuousRollOptions
): ContinuousRollResult {
  const {
    mount,
    obstacles = [],
    maxTotalSpanDeg = 720,
    stepDeg = 20,
    iterationsPerStep = 8,
    positionToleranceM = 0.015,
    orientationToleranceDeg = 8.5,
    requiredAngularSpeedDegS = 0,
  } = options;

  const n = robot.activeJoints.length;
  if (n < 5) {
    // 4-DOF and lower planar arms cannot independently spin around the tool axis
    return { posRollDeg: 0, negRollDeg: 0, totalSpanDeg: 0, achievableRollDeg: 0 };
  }

  const fk0 = computeForwardKinematics(robot, initialAngles, mount);
  const p0 = fk0.tcpPosition;
  const m0 = fk0.tcpMatrix;
  // TCP local basis vectors in world frame (columns of R0)
  const x0: Vec3 = [m0[0], m0[4], m0[8]];
  const y0: Vec3 = [m0[1], m0[5], m0[9]];
  const z0: Vec3 = [m0[2], m0[6], m0[10]];

  // Quick check: if initial pose already self-collides or collides with scene obstacles, 0 roll
  if (!checkChainCollisions(fk0, obstacles).collisionFree) {
    return { posRollDeg: 0, negRollDeg: 0, totalSpanDeg: 0, achievableRollDeg: 0 };
  }

  const stepRad = stepDeg * DEG2RAD;
  const orientTolRad = orientationToleranceDeg * DEG2RAD;
  const orientWeight = 0.35;
  const lam2 = 0.03 * 0.03;

  const midAngles = robot.activeJoints.map((j) =>
    j.type === "continuous" ? 0 : 0.5 * (j.limit.lower + j.limit.upper)
  );
  const spans = robot.activeJoints.map((j) =>
    j.type === "continuous" ? 2 * Math.PI : Math.max(1e-4, j.limit.upper - j.limit.lower)
  );

  // Sweep in one direction (+1 or -1) up to maxDirDeg
  const sweepDirection = (dir: 1 | -1, maxDirDeg: number): number => {
    const q = initialAngles.map((v, i) => {
      const j = robot.activeJoints[i];
      return j.type === "continuous" ? v : clamp(v, j.limit.lower, j.limit.upper);
    });

    const maxSteps = Math.ceil(maxDirDeg / stepDeg);
    let achievedDeg = 0;

    for (let s = 1; s <= maxSteps; s++) {
      const phiDeg = Math.min(maxDirDeg, s * stepDeg);
      const phi = dir * phiDeg * DEG2RAD;
      const c = Math.cos(phi);
      const sn = Math.sin(phi);

      // Desired rotated frame R_des = R0 * Rot_z(phi)
      const xd: Vec3 = [c * x0[0] + sn * y0[0], c * x0[1] + sn * y0[1], c * x0[2] + sn * y0[2]];
      const yd: Vec3 = [-sn * x0[0] + c * y0[0], -sn * x0[1] + c * y0[1], -sn * x0[2] + c * y0[2]];
      const zd: Vec3 = z0;

      // Save state prior to step so failure doesn't corrupt previous step
      const qTry = [...q];
      let fk = computeForwardKinematics(robot, qTry, mount);
      let posErr = 0;
      let orientErrRad = 0;

      for (let it = 0; it < iterationsPerStep; it++) {
        const m = fk.tcpMatrix;
        const xc: Vec3 = [m[0], m[4], m[8]];
        const yc: Vec3 = [m[1], m[5], m[9]];
        const zc: Vec3 = [m[2], m[6], m[10]];

        const ePos = vec3Sub(p0, fk.tcpPosition);
        posErr = Math.hypot(ePos[0], ePos[1], ePos[2]);

        // Exact SO(3) trace rotation angle error: trace(R^T R_d) = xc.xd + yc.yd + zc.zd = 1 + 2 cos(theta)
        const tr = clamp(vec3Dot(xc, xd) + vec3Dot(yc, yd) + vec3Dot(zc, zd), -1, 3);
        orientErrRad = Math.acos(clamp((tr - 1) * 0.5, -1, 1));

        if (posErr <= positionToleranceM * 0.45 && orientErrRad <= orientTolRad * 0.35) {
          break;
        }

        // SO(3) orientation error vector: 0.5 * (xc x xd + yc x yd + zc x zd)
        const cx = vec3Cross(xc, xd);
        const cy = vec3Cross(yc, yd);
        const cz = vec3Cross(zc, zd);
        const eRot: Vec3 = [
          0.5 * (cx[0] + cy[0] + cz[0]),
          0.5 * (cx[1] + cy[1] + cz[1]),
          0.5 * (cx[2] + cy[2] + cz[2]),
        ];

        const { jv, jw } = computeGeometricJacobian(fk);
        const J: number[][] = [
          jv[0],
          jv[1],
          jv[2],
          jw[0].map((v) => v * orientWeight),
          jw[1].map((v) => v * orientWeight),
          jw[2].map((v) => v * orientWeight),
        ];
        const e: number[] = [
          ePos[0],
          ePos[1],
          ePos[2],
          eRot[0] * orientWeight,
          eRot[1] * orientWeight,
          eRot[2] * orientWeight,
        ];

        // Form A = J * J^T + lam^2 * I (6x6)
        const A: number[][] = [
          [0, 0, 0, 0, 0, 0],
          [0, 0, 0, 0, 0, 0],
          [0, 0, 0, 0, 0, 0],
          [0, 0, 0, 0, 0, 0],
          [0, 0, 0, 0, 0, 0],
          [0, 0, 0, 0, 0, 0],
        ];
        for (let r = 0; r < 6; r++) {
          for (let col = r; col < 6; col++) {
            let sum = 0;
            for (let k = 0; k < n; k++) sum += J[r][k] * J[col][k];
            if (r === col) sum += lam2;
            A[r][col] = sum;
            A[col][r] = sum;
          }
        }

        const y = solveLinearSystem(A, e);
        const dqTask = new Array<number>(n).fill(0);
        for (let k = 0; k < n; k++) {
          let sum = 0;
          for (let r = 0; r < 6; r++) sum += J[r][k] * y[r];
          dqTask[k] = sum;
        }

        // Null-space joint-limit-avoidance gradient g(q) projected via (I - J# J) g
        const g = new Array<number>(n).fill(0);
        for (let k = 0; k < n; k++) {
          const j = robot.activeJoints[k];
          if (j.type === "continuous") continue;
          const distLo = Math.max(0.01, qTry[k] - j.limit.lower);
          const distHi = Math.max(0.01, j.limit.upper - qTry[k]);
          const margin = Math.min(distLo, distHi) / spans[k];
          const centerPull = (midAngles[k] - qTry[k]) / spans[k];
          // Stronger repulsion as any joint nears its hard stop (e.g. A7 nearing ±175°)
          const gain = margin < 0.22 ? 0.28 / (margin + 0.08) : 0.18;
          g[k] = clamp(centerPull * gain, -0.26, 0.26);
        }

        const Jg = [0, 0, 0, 0, 0, 0];
        for (let r = 0; r < 6; r++) {
          let sum = 0;
          for (let k = 0; k < n; k++) sum += J[r][k] * g[k];
          Jg[r] = sum;
        }
        // Solve A * w = Jg (pass fresh copy since solveLinearSystem mutates)
        const A2 = A.map((row) => [...row]);
        const w = solveLinearSystem(A2, Jg);

        for (let k = 0; k < n; k++) {
          let jtw = 0;
          for (let r = 0; r < 6; r++) jtw += J[r][k] * w[r];
          const dqNull = g[k] - jtw;
          const dq = clamp(dqTask[k] + dqNull, -stepRad * 2.2, stepRad * 2.2);
          const j = robot.activeJoints[k];
          qTry[k] =
            j.type === "continuous"
              ? qTry[k] + dq
              : clamp(qTry[k] + dq, j.limit.lower, j.limit.upper);
        }

        fk = computeForwardKinematics(robot, qTry, mount);
      }

      // Final step verification (position, full 3D orientation, continuity, and obstacle collision)
      const mf = fk.tcpMatrix;
      const xf: Vec3 = [mf[0], mf[4], mf[8]];
      const yf: Vec3 = [mf[1], mf[5], mf[9]];
      const zf: Vec3 = [mf[2], mf[6], mf[10]];
      posErr = vec3Dist(p0, fk.tcpPosition);
      const trF = clamp(vec3Dot(xf, xd) + vec3Dot(yf, yd) + vec3Dot(zf, zd), -1, 3);
      orientErrRad = Math.acos(clamp((trF - 1) * 0.5, -1, 1));

      if (posErr > positionToleranceM || orientErrRad > orientTolRad) {
        break;
      }
      if (!checkChainCollisions(fk, obstacles).collisionFree) {
        break;
      }
      // Enforce URDF joint velocity limits along every continuous axial spin step when angular speed is required
      if (requiredAngularSpeedDegS > 0) {
        const dtStep = stepDeg / requiredAngularSpeedDegS; // seconds to sweep stepDeg at required angular speed
        let velOk = true;
        for (let k = 0; k < n; k++) {
          const vLim = Math.max(0.05, robot.activeJoints[k].limit.velocity || 2.0);
          const qdotReq = Math.abs(qTry[k] - q[k]) / dtStep;
          if (qdotReq > vLim * 1.05) {
            velOk = false;
            break;
          }
        }
        if (!velOk) break;
      }

      // Commit converged continuous step
      for (let k = 0; k < n; k++) q[k] = qTry[k];
      achievedDeg = phiDeg;
    }

    return achievedDeg;
  };

  // Explore positive direction up to maxTotalSpanDeg, then negative direction up to remaining budget (at least half)
  const capPerSide = Math.min(maxTotalSpanDeg, Math.max(400, maxTotalSpanDeg * 0.78));
  const posRollDeg = sweepDirection(1, capPerSide);
  const negBudget = Math.min(capPerSide, Math.max(maxTotalSpanDeg - posRollDeg + stepDeg, maxTotalSpanDeg * 0.5));
  const negRollDeg = sweepDirection(-1, negBudget);
  const totalSpanDeg = Math.min(maxTotalSpanDeg, posRollDeg + negRollDeg);

  return {
    posRollDeg: Number(posRollDeg.toFixed(1)),
    negRollDeg: Number(negRollDeg.toFixed(1)),
    totalSpanDeg: Number(totalSpanDeg.toFixed(1)),
    achievableRollDeg: Number((totalSpanDeg * 0.5).toFixed(1)),
  };
}
