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
 * Checks robot link chain against obstacle keep-out boxes.
 * Skips the very first base link segment touching a table surface so tabletop mounting works cleanly.
 */
export function checkChainCollisions(
  fk: ForwardKinematicsResult,
  obstacles: ObstacleBox[],
  linkRadius = 0.025
): { collisionFree: boolean; collidingObstacle?: string } {
  if (!obstacles || obstacles.length === 0) {
    return { collisionFree: true };
  }
  const pts = fk.chainPositions;
  if (pts.length < 2) return { collisionFree: true };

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
    case "horizontal-y":
      return [0, 1, 0];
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
    const lambda = 0.045 + Math.min(0.08, posErr * 0.15);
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
    for (let k = 0; k < n; k++) {
      let sum = 0;
      for (let r = 0; r < rows; r++) sum += J[r][k] * y[r];
      // Mild centering pull toward mid-joint range to keep away from hard stops
      const pull = (midAngles[k] - q[k]) * 0.012;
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
    } else if (elbowUp.length > 2) {
      elbowUp[1] = -0.5;
      elbowUp[2] = 1.1;
      elbowDown[1] = 0.45;
      elbowDown[2] = -1.0;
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
    const cost = res.posErr + orientPenalty;
    if (cost < bestCost) {
      bestCost = cost;
      best = res;
    }
    // Early exit if clean convergence
    if (res.posErr <= positionToleranceM && (!approachAxis || res.orientErrDeg <= maxTiltDeg)) {
      break;
    }
  }

  const chosen = best!;
  const ellipsoid = computeManipulabilityEllipsoid(chosen.fk);
  const { torquesNm, maxTorqueRatio } = computeStaticTorques(robot, chosen.fk, payloadKg);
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
  };
}
