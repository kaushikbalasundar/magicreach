import type {
  JointUtilizationStat,
  MountConfig,
  RobotModel,
  TargetGridPoint,
  TargetZone,
  TaskConstraintSpec,
  Vec3,
  WorkspaceAnalysisResult,
  WorkspaceMetrics,
  WorkspaceSample,
} from "./types";
import {
  checkChainCollisions,
  computeApproachErrorDeg,
  computeContinuousEeRollSpan,
  computeForwardKinematics,
  solveInverseKinematics,
} from "./fk-ik";
import {
  computeManipulabilityEllipsoid,
  computeStaticTorques,
  computeVelocityCapabilities,
  DEG2RAD,
  RAD2DEG,
  vec3Dist,
} from "./math";
import { solveUsefulWorkspaceVolume } from "./volume-solver";

/** Deterministic Mulberry32 PRNG for reproducible workspace sampling. */
function createRng(seed: number): () => number {
  let a = seed >>> 0;
  return () => {
    a |= 0;
    a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

export function isPointInTargetZone(p: Vec3, zone: TargetZone): boolean {
  const eps = 1e-6;
  const dx = Math.abs(p[0] - zone.center[0]);
  const dy = Math.abs(p[1] - zone.center[1]);
  const dz = Math.abs(p[2] - zone.center[2]);
  if (zone.shape === "cylinder") {
    const r = zone.size[0] * 0.5 + eps;
    return dx * dx + dy * dy <= r * r && dz <= zone.size[2] * 0.5 + eps;
  }
  return (
    dx <= zone.size[0] * 0.5 + eps &&
    dy <= zone.size[1] * 0.5 + eps &&
    dz <= zone.size[2] * 0.5 + eps
  );
}

export function generateTargetGridPoints(
  zone: TargetZone,
  gridDims: [number, number, number] = [4, 4, 3]
): Vec3[] {
  const [nx, ny, nz] = gridDims;
  const pts: Vec3[] = [];
  const zLayers = zone.shape === "surface" ? 1 : nz;

  for (let ix = 0; ix < nx; ix++) {
    const tx = nx === 1 ? 0 : ix / (nx - 1) - 0.5;
    for (let iy = 0; iy < ny; iy++) {
      const ty = ny === 1 ? 0 : iy / (ny - 1) - 0.5;
      for (let iz = 0; iz < zLayers; iz++) {
        const tz = zLayers === 1 ? 0 : iz / (zLayers - 1) - 0.5;
        const p: Vec3 = [
          zone.center[0] + tx * zone.size[0],
          zone.center[1] + ty * zone.size[1],
          zone.center[2] + tz * zone.size[2],
        ];
        if (zone.shape === "cylinder") {
          const rx = p[0] - zone.center[0];
          const ry = p[1] - zone.center[1];
          if (Math.hypot(rx, ry) > zone.size[0] * 0.5 + 1e-6) continue;
        }
        pts.push(p);
      }
    }
  }
  return pts;
}

export function computeMinJointMargin(robot: RobotModel, jointAngles: number[]): number {
  let minMargin = 1;
  for (let i = 0; i < robot.activeJoints.length; i++) {
    const j = robot.activeJoints[i];
    if (j.type === "continuous") continue;
    const span = j.limit.upper - j.limit.lower;
    if (span <= 1e-6) continue;
    const q = jointAngles[i] ?? 0;
    const dist = Math.min(q - j.limit.lower, j.limit.upper - q);
    const margin = Math.max(0, dist / span);
    if (margin < minMargin) minMargin = margin;
  }
  return minMargin;
}

export interface AnalyzeWorkspaceOptions {
  /** Number of Monte Carlo FK workspace envelope samples. */
  sampleCount?: number;
  /** Target zone IK grid dimensions [nx, ny, nz]. */
  targetGridDims?: [number, number, number];
  /** Deterministic PRNG seed. */
  seed?: number;
  /** Max IK iterations per target grid point. */
  ikIterations?: number;
  /** Skip Monte Carlo sampling (fast mode for optimization loops). */
  fastTargetOnly?: boolean;
}

/**
 * Full workspace reachability, dexterity, collision, and static torque analysis.
 */
export function analyzeWorkspace(
  robot: RobotModel,
  mount: MountConfig,
  task: TaskConstraintSpec,
  options: AnalyzeWorkspaceOptions = {}
): WorkspaceAnalysisResult {
  const t0 = performance.now();
  const sampleCount = options.fastTargetOnly ? 0 : (options.sampleCount ?? 2200);
  const targetGridDims = options.targetGridDims ?? [4, 4, 3];
  const seed = options.seed ?? 42;
  const ikIterations = options.ikIterations ?? 36;
  const rng = createRng(seed);

  const n = robot.activeJoints.length;
  const torqueLimitRatio = 1 / Math.max(0.5, task.torqueSafetyFactor || 1.0);
  const requiredRollDeg = Math.max(0, task.requiredEeRollDeg ?? 0);
  const rollCapSpanDeg = Math.max(580, requiredRollDeg * 2 + 40);
  const reqLinearSpeed = Math.max(0, task.maxCartesianSpeedMs ?? 0);
  const reqAngularSpeed = Math.max(0, task.maxAngularSpeedDegS ?? 0);
  const enforceSingleBranch = Boolean(task.enforceSingleBranch);
  const qdotMax = robot.activeJoints.map((j) => Math.max(0.05, j.limit.velocity || 2.0));

  // Fast upper-bound / baseline roll estimate when roll checking is disabled (0)
  const lastJointSpanHalfDeg = (() => {
    if (n < 5) return 0;
    const jLast = robot.activeJoints[n - 1];
    if (jLast.type === "continuous") return 360;
    return Number((((jLast.limit.upper - jLast.limit.lower) * RAD2DEG) * 0.5).toFixed(1));
  })();

  // 1. Workspace sampling: either 6-connected Single-Branch BFS Flood-Fill or Monte Carlo FK
  const rawSamples: Array<{
    pos: Vec3;
    toolAxis: Vec3;
    q: number[];
    manip: number;
    isotropy: number;
    torqueRatio: number;
    jointMargin: number;
    achievableRollDeg: number;
    maxLinearSpeedMs: number;
    maxAngularSpeedDegS: number;
    inTargetZone: boolean;
    meetsApproach: boolean;
    meetsRoll: boolean;
    velocityFeasible: boolean;
    collisionFree: boolean;
    torqueFeasible: boolean;
    branchConnected: boolean;
  }> = [];

  let maxRawManip = 1e-6;
  const jointMinUsed = new Array<number>(n).fill(Number.POSITIVE_INFINITY);
  const jointMaxUsed = new Array<number>(n).fill(Number.NEGATIVE_INFINITY);
  const jointPeakTorque = new Array<number>(n).fill(0);

  const bboxMin: Vec3 = [Infinity, Infinity, Infinity];
  const bboxMax: Vec3 = [-Infinity, -Infinity, -Infinity];
  let maxReachR = 0;
  let minReachR = Infinity;

  let blockedByVelocityCount = 0;
  let blockedByBranchFlipCount = 0;

  const voxelSize = Math.max(0.035, Math.min(0.09, robot.maxReachM * 0.08));
  const voxelVolLiters = voxelSize * voxelSize * voxelSize * 1000;
  const totalVoxels = new Set<string>();
  const usefulVoxels = new Set<string>();

  const recordEnvelopePoint = (p: Vec3, torquesNm: number[], manip: number) => {
    if (manip > maxRawManip) maxRawManip = manip;
    for (let d = 0; d < 3; d++) {
      if (p[d] < bboxMin[d]) bboxMin[d] = p[d];
      if (p[d] > bboxMax[d]) bboxMax[d] = p[d];
    }
    const rBase = vec3Dist(p, mount.basePosition);
    if (rBase > maxReachR) maxReachR = rBase;
    if (rBase < minReachR) minReachR = rBase;

    const vx = Math.floor(p[0] / voxelSize);
    const vy = Math.floor(p[1] / voxelSize);
    const vz = Math.floor(p[2] / voxelSize);
    totalVoxels.add(`${vx},${vy},${vz}`);

    for (let i = 0; i < n; i++) {
      const absTau = Math.abs(torquesNm[i]);
      if (absTau > jointPeakTorque[i]) jointPeakTorque[i] = absTau;
    }
  };

  if (!options.fastTargetOnly && enforceSingleBranch) {
    // 6-Connected Single-Branch Continuous BFS Flood-Fill on a 3D Cartesian lattice.
    // Every neighbor is solved via warm-started single-seed IK from its parent's q,
    // enforcing max joint jump <= 45 deg (no elbow-up/down flip) and finite-difference
    // + instantaneous Jacobian joint velocity limits (linear m/s & rotational deg/s).
    const step = Math.max(0.075, Math.min(0.115, robot.maxReachM * 0.115));
    const maxNodes = Math.min(1150, Math.max(450, Math.round(sampleCount * 0.55)));
    const maxJumpRad = 45 * DEG2RAD;
    const posTolBfs = Math.max(0.016, robot.maxReachM * 0.02);

    // Find a clean single-branch seed pose covering all 4 quadrants & along the requested approach direction
    const R = robot.maxReachM;
    const bp = mount.basePosition;
    const appDir = task.approach.axis;
    const seedTargets: Vec3[] = [
      // Prioritize a seed point aligned with the requested approach direction (essential for -X, -Y, +Y, Custom)
      [
        bp[0] + appDir[0] * R * 0.54,
        bp[1] + appDir[1] * R * 0.54,
        bp[2] + Math.max(R * 0.25, R * 0.42 + appDir[2] * R * 0.2),
      ],
      task.targetZone.center,
      [bp[0] + R * 0.52, bp[1], bp[2] + R * 0.42],
      [bp[0] - R * 0.52, bp[1], bp[2] + R * 0.42],
      [bp[0] - R * 0.44, bp[1] + R * 0.26, bp[2] + R * 0.42],
      [bp[0] - R * 0.44, bp[1] - R * 0.26, bp[2] + R * 0.42],
      [bp[0], bp[1] + R * 0.52, bp[2] + R * 0.42],
      [bp[0], bp[1] - R * 0.52, bp[2] + R * 0.42],
    ];

    let seedQ: number[] = [...robot.homeAngles];
    let seedPos: Vec3 = computeForwardKinematics(robot, seedQ, mount).tcpPosition;
    let bestSeedScore = -1;

    const evalSeed = (qTry: number[]) => {
      const fk = computeForwardKinematics(robot, qTry, mount);
      const col = checkChainCollisions(fk, task.obstacles);
      const orientErr = computeApproachErrorDeg(fk.toolAxis, task.approach);
      const meetsApp = task.approach.mode === "any" || orientErr <= task.approach.maxTiltDeg + 2;
      const { maxTorqueRatio } = computeStaticTorques(robot, fk, task.payloadKg);
      const vel = computeVelocityCapabilities(robot, fk, reqLinearSpeed, reqAngularSpeed);
      let score = 0;
      if (col.collisionFree) score += 4;
      if (meetsApp) score += 3;
      if (maxTorqueRatio <= torqueLimitRatio) score += 2;
      if (vel.feasible) score += 3;
      if (score > bestSeedScore) {
        bestSeedScore = score;
        seedQ = qTry;
        seedPos = fk.tcpPosition;
      }
    };

    evalSeed([...robot.homeAngles]);
    for (const pt of seedTargets) {
      const sol = solveInverseKinematics(robot, pt, {
        mount,
        approach: task.approach,
        obstacles: task.obstacles,
        payloadKg: task.payloadKg,
        maxIterations: 40,
        positionToleranceM: posTolBfs,
        multiStart: true,
      });
      if (sol.success) evalSeed(sol.jointAngles);
    }

    const visited = new Set<string>();
    const queue: Array<{ ix: number; iy: number; iz: number; q: number[]; pos: Vec3 }> = [];
    const dirs: Array<[number, number, number]> = [
      [1, 0, 0],
      [-1, 0, 0],
      [0, 1, 0],
      [0, -1, 0],
      [0, 0, 1],
      [0, 0, -1],
    ];

    const pushBfsNode = (
      ix: number,
      iy: number,
      iz: number,
      q: number[],
      parentQ: number[] | null,
      parentPos: Vec3 | null
    ) => {
      const fk = computeForwardKinematics(robot, q, mount);
      const ell = computeManipulabilityEllipsoid(fk);
      const { torquesNm, maxTorqueRatio } = computeStaticTorques(robot, fk, task.payloadKg);
      const velCap = computeVelocityCapabilities(robot, fk, reqLinearSpeed, reqAngularSpeed);
      const colEnd = checkChainCollisions(fk, task.obstacles);
      let collisionFree = colEnd.collisionFree;
      if (collisionFree && parentQ) {
        const qMid = q.map((val, k) => 0.5 * (val + parentQ[k]));
        const fkMid = computeForwardKinematics(robot, qMid, mount);
        if (!checkChainCollisions(fkMid, task.obstacles).collisionFree) {
          collisionFree = false;
        }
      }

      const orientErr = computeApproachErrorDeg(fk.toolAxis, task.approach);
      const meetsApproach =
        task.approach.mode === "any" || orientErr <= task.approach.maxTiltDeg + 2;
      const torqueFeasible = maxTorqueRatio <= torqueLimitRatio;
      const inTargetZone = isPointInTargetZone(fk.tcpPosition, task.targetZone);
      const jointMargin = computeMinJointMargin(robot, q);

      let branchJumpOk = true;
      let edgeVelOk = true;
      if (parentQ && parentPos) {
        let maxDq = 0;
        for (let k = 0; k < n; k++) {
          const dq = Math.abs(q[k] - parentQ[k]);
          if (dq > maxDq) maxDq = dq;
        }
        if (maxDq > maxJumpRad) {
          branchJumpOk = false;
          blockedByBranchFlipCount++;
        }
        if (branchJumpOk && reqLinearSpeed > 0) {
          const edgeDist = Math.max(1e-4, vec3Dist(parentPos, fk.tcpPosition));
          const dtEdge = edgeDist / reqLinearSpeed;
          for (let k = 0; k < n; k++) {
            const qdotReq = Math.abs(q[k] - parentQ[k]) / dtEdge;
            if (qdotReq > qdotMax[k] * 1.08) {
              edgeVelOk = false;
              blockedByVelocityCount++;
              break;
            }
          }
        }
      }

      if (branchJumpOk && edgeVelOk && !velCap.feasible) {
        blockedByVelocityCount++;
      }
      const velocityFeasible = branchJumpOk && edgeVelOk && velCap.feasible;

      let achievableRollDeg = lastJointSpanHalfDeg;
      if (requiredRollDeg > 0 && meetsApproach && collisionFree && torqueFeasible && velocityFeasible) {
        const rollRes = computeContinuousEeRollSpan(robot, q, {
          mount,
          obstacles: task.obstacles,
          maxTotalSpanDeg: rollCapSpanDeg,
          stepDeg: 30,
          iterationsPerStep: 6,
          positionToleranceM: Math.max(0.018, robot.maxReachM * 0.022),
          orientationToleranceDeg: 9.5,
          requiredAngularSpeedDegS: reqAngularSpeed,
        });
        achievableRollDeg = rollRes.achievableRollDeg;
      } else if (requiredRollDeg > 0) {
        achievableRollDeg = 0;
      }
      const meetsRoll = requiredRollDeg <= 0 || achievableRollDeg >= requiredRollDeg - 1;

      const canExpand =
        branchJumpOk &&
        velocityFeasible &&
        meetsApproach &&
        collisionFree &&
        torqueFeasible &&
        meetsRoll;

      recordEnvelopePoint(fk.tcpPosition, torquesNm, ell.yoshikawa);
      rawSamples.push({
        pos: fk.tcpPosition,
        toolAxis: fk.toolAxis,
        q,
        manip: ell.yoshikawa,
        isotropy: ell.isotropy,
        torqueRatio: maxTorqueRatio,
        jointMargin,
        achievableRollDeg,
        maxLinearSpeedMs: velCap.maxLinearSpeedMs,
        maxAngularSpeedDegS: velCap.maxAngularSpeedDegS,
        inTargetZone,
        meetsApproach,
        meetsRoll,
        velocityFeasible,
        collisionFree,
        torqueFeasible,
        branchConnected: canExpand,
      });

      if (canExpand || parentQ === null) {
        queue.push({ ix, iy, iz, q, pos: fk.tcpPosition });
      }
    };

    visited.add("0,0,0");
    pushBfsNode(0, 0, 0, seedQ, null, null);

    let head = 0;
    while (head < queue.length && rawSamples.length < maxNodes) {
      const cur = queue[head++];
      for (const [dx, dy, dz] of dirs) {
        if (rawSamples.length >= maxNodes) break;
        const nx = cur.ix + dx;
        const ny = cur.iy + dy;
        const nz = cur.iz + dz;
        const key = `${nx},${ny},${nz}`;
        if (visited.has(key)) continue;

        const targetPt: Vec3 = [
          seedPos[0] + nx * step,
          seedPos[1] + ny * step,
          seedPos[2] + nz * step,
        ];
        if (vec3Dist(targetPt, mount.basePosition) > robot.maxReachM * 1.06) {
          continue;
        }
        visited.add(key);

        // Warm-started single-seed IK strictly from parent's configuration (no branch switching!)
        const ik = solveInverseKinematics(robot, targetPt, {
          mount,
          approach: task.approach,
          initialAngles: cur.q,
          obstacles: task.obstacles,
          payloadKg: task.payloadKg,
          maxIterations: 20,
          positionToleranceM: posTolBfs,
          multiStart: false,
        });
        if (ik.positionErrorM > posTolBfs * 1.6) {
          continue;
        }

        pushBfsNode(nx, ny, nz, ik.jointAngles, cur.q, cur.pos);
      }
    }
  } else {
    for (let s = 0; s < sampleCount; s++) {
      const q = new Array<number>(n);
      for (let i = 0; i < n; i++) {
        const j = robot.activeJoints[i];
        const lo = j.type === "continuous" ? -Math.PI : j.limit.lower;
        const hi = j.type === "continuous" ? Math.PI : j.limit.upper;
        q[i] = lo + rng() * (hi - lo);
      }

      const fk = computeForwardKinematics(robot, q, mount);
      const ell = computeManipulabilityEllipsoid(fk);
      const { torquesNm, maxTorqueRatio } = computeStaticTorques(robot, fk, task.payloadKg);
      const velCap = computeVelocityCapabilities(robot, fk, reqLinearSpeed, reqAngularSpeed);
      const col = checkChainCollisions(fk, task.obstacles);
      const orientErr = computeApproachErrorDeg(fk.toolAxis, task.approach);
      const meetsApproach =
        task.approach.mode === "any" || orientErr <= task.approach.maxTiltDeg;
      const torqueFeasible = maxTorqueRatio <= torqueLimitRatio;
      const velocityFeasible = velCap.feasible;
      if (!velocityFeasible) blockedByVelocityCount++;
      const inTargetZone = isPointInTargetZone(fk.tcpPosition, task.targetZone);
      const jointMargin = computeMinJointMargin(robot, q);

      let achievableRollDeg = lastJointSpanHalfDeg;
      if (requiredRollDeg > 0 && meetsApproach && col.collisionFree && torqueFeasible && velocityFeasible) {
        const rollRes = computeContinuousEeRollSpan(robot, q, {
          mount,
          obstacles: task.obstacles,
          maxTotalSpanDeg: rollCapSpanDeg,
          stepDeg: 30,
          iterationsPerStep: 6,
          positionToleranceM: Math.max(0.018, robot.maxReachM * 0.022),
          orientationToleranceDeg: 9.5,
          requiredAngularSpeedDegS: reqAngularSpeed,
        });
        achievableRollDeg = rollRes.achievableRollDeg;
      } else if (requiredRollDeg > 0) {
        achievableRollDeg = 0;
      }
      const meetsRoll = requiredRollDeg <= 0 || achievableRollDeg >= requiredRollDeg - 1;

      recordEnvelopePoint(fk.tcpPosition, torquesNm, ell.yoshikawa);

      rawSamples.push({
        pos: fk.tcpPosition,
        toolAxis: fk.toolAxis,
        q,
        manip: ell.yoshikawa,
        isotropy: ell.isotropy,
        torqueRatio: maxTorqueRatio,
        jointMargin,
        achievableRollDeg,
        maxLinearSpeedMs: velCap.maxLinearSpeedMs,
        maxAngularSpeedDegS: velCap.maxAngularSpeedDegS,
        inTargetZone,
        meetsApproach,
        meetsRoll,
        velocityFeasible,
        collisionFree: col.collisionFree,
        torqueFeasible,
        branchConnected: true,
      });
    }
  }

  // Also estimate maxRawManip if fastTargetOnly
  if (sampleCount === 0) {
    const homeFk = computeForwardKinematics(robot, robot.homeAngles, mount);
    maxRawManip = Math.max(computeManipulabilityEllipsoid(homeFk).yoshikawa * 1.4, 0.01);
  }

  // 2. Structured IK grid inside Target Zone
  const gridPoints = generateTargetGridPoints(task.targetZone, targetGridDims);
  const targetGrid: TargetGridPoint[] = [];

  let failReach = 0;
  let failApproach = 0;
  let failCollision = 0;
  let failTorque = 0;
  let failVelocity = 0;
  let failDexterity = 0;
  let failRoll = 0;
  const collidingNames = new Set<string>();

  let prevQ: number[] | undefined = undefined;

  for (const pt of gridPoints) {
    const ik = solveInverseKinematics(robot, pt, {
      mount,
      approach: task.approach,
      initialAngles: prevQ,
      obstacles: task.obstacles,
      payloadKg: task.payloadKg,
      maxIterations: ikIterations,
      positionToleranceM: Math.max(0.012, robot.maxReachM * 0.015),
      multiStart: !(enforceSingleBranch && prevQ !== undefined),
    });

    if (ik.ellipsoid.yoshikawa > maxRawManip) {
      maxRawManip = ik.ellipsoid.yoshikawa;
    }

    const posTol = Math.max(0.018, robot.maxReachM * 0.022);
    const reachable = ik.positionErrorM <= posTol;
    const meetsApproach =
      task.approach.mode === "any" || ik.orientationErrorDeg <= task.approach.maxTiltDeg + 2;
    const torqueFeasible = ik.maxTorqueRatio <= torqueLimitRatio;
    const velCap = computeVelocityCapabilities(robot, ik.fk, reqLinearSpeed, reqAngularSpeed);
    const velocityFeasible = velCap.feasible;
    const manipNorm = Math.min(1, ik.ellipsoid.yoshikawa / maxRawManip);
    const jointMargin = computeMinJointMargin(robot, ik.jointAngles);
    const dexterous =
      manipNorm >= task.minManipulability && jointMargin >= task.minJointMargin * 0.5;
    const collisionFree = ik.collisionFree;

    let achievableRollDeg = lastJointSpanHalfDeg;
    let rollSpanDeg = lastJointSpanHalfDeg * 2;
    if (reachable && collisionFree && requiredRollDeg > 0) {
      const rollRes = computeContinuousEeRollSpan(robot, ik.jointAngles, {
        mount,
        obstacles: task.obstacles,
        maxTotalSpanDeg: rollCapSpanDeg,
        stepDeg: options.fastTargetOnly ? 25 : 18,
        iterationsPerStep: options.fastTargetOnly ? 6 : 8,
        positionToleranceM: Math.max(0.015, robot.maxReachM * 0.018),
        orientationToleranceDeg: 8.5,
        requiredAngularSpeedDegS: reqAngularSpeed,
      });
      achievableRollDeg = rollRes.achievableRollDeg;
      rollSpanDeg = rollRes.totalSpanDeg;
    } else if (!reachable || !collisionFree) {
      achievableRollDeg = 0;
      rollSpanDeg = 0;
    }
    const meetsRoll = requiredRollDeg <= 0 || achievableRollDeg >= requiredRollDeg - 1;

    const useful =
      reachable &&
      meetsApproach &&
      collisionFree &&
      torqueFeasible &&
      velocityFeasible &&
      dexterous &&
      meetsRoll;

    let failureReason: string | undefined;
    if (!reachable) {
      failReach++;
      failureReason = "Out of kinematic reach";
    } else if (!meetsApproach) {
      failApproach++;
      failureReason = `Approach tilt ${ik.orientationErrorDeg.toFixed(0)}° > ${task.approach.maxTiltDeg}°`;
    } else if (!collisionFree) {
      failCollision++;
      if (ik.collidingObstacle) collidingNames.add(ik.collidingObstacle);
      failureReason = `Collision with ${ik.collidingObstacle || "obstacle"}`;
    } else if (!torqueFeasible) {
      failTorque++;
      failureReason = `Static torque ${(ik.maxTorqueRatio * 100).toFixed(0)}% exceeds safety limit`;
    } else if (!velocityFeasible) {
      failVelocity++;
      failureReason = `Velocity limit: max v=${velCap.maxLinearSpeedMs.toFixed(2)} m/s, ω=${velCap.maxAngularSpeedDegS.toFixed(0)}°/s`;
    } else if (!meetsRoll) {
      failRoll++;
      failureReason = `Continuous tool-Z rotation Δθz = ±${achievableRollDeg.toFixed(0)}° < required ±${requiredRollDeg}° (${rollSpanDeg.toFixed(0)}° sweep about ẑ_TCP)`;
    } else if (!dexterous) {
      failDexterity++;
      failureReason = `Near singularity / low manipulability (${(manipNorm * 100).toFixed(0)}%)`;
    }

    if (reachable) {
      prevQ = ik.jointAngles;
      for (let i = 0; i < n; i++) {
        const qDeg = ik.jointAngles[i];
        if (qDeg < jointMinUsed[i]) jointMinUsed[i] = qDeg;
        if (qDeg > jointMaxUsed[i]) jointMaxUsed[i] = qDeg;
        const absTau = Math.abs(ik.torquesNm[i]);
        if (absTau > jointPeakTorque[i]) jointPeakTorque[i] = absTau;
      }
    }

    targetGrid.push({
      position: pt,
      reachable,
      useful,
      meetsApproach,
      meetsRoll,
      velocityFeasible,
      collisionFree,
      torqueFeasible,
      dexterous,
      manipulability: ik.ellipsoid.yoshikawa,
      manipulabilityNorm: manipNorm,
      isotropy: ik.ellipsoid.isotropy,
      torqueRatio: ik.maxTorqueRatio,
      achievableRollDeg,
      rollSpanDeg,
      maxLinearSpeedMs: velCap.maxLinearSpeedMs,
      maxAngularSpeedDegS: velCap.maxAngularSpeedDegS,
      jointAngles: reachable ? ik.jointAngles : undefined,
      failureReason,
    });
  }

  // Finalize workspace samples with normalized manipulability
  const actualSampleCount = rawSamples.length;
  const samples: WorkspaceSample[] = [];
  let usefulCount = 0;
  let torquePassCount = 0;
  let velPassCount = 0;
  let colPassCount = 0;
  let approachPassCount = 0;
  let rollPassCount = 0;
  let sumManip = 0;
  let sumManipNorm = 0;
  let sumIso = 0;
  let sumSampleRoll = 0;
  let sumLinSpeed = 0;
  let sumAngSpeed = 0;
  let maxSampleRoll = 0;
  let maxTorqueRatioOverall = 0;
  const histBins = [0, 0, 0, 0, 0];

  for (const s of rawSamples) {
    const manipNorm = Math.min(1, s.manip / maxRawManip);
    const dexterous =
      manipNorm >= task.minManipulability && s.jointMargin >= task.minJointMargin;
    const useful =
      s.branchConnected &&
      s.meetsApproach &&
      s.collisionFree &&
      s.torqueFeasible &&
      s.velocityFeasible &&
      dexterous &&
      s.meetsRoll;

    if (useful) {
      usefulCount++;
      const vx = Math.floor(s.pos[0] / voxelSize);
      const vy = Math.floor(s.pos[1] / voxelSize);
      const vz = Math.floor(s.pos[2] / voxelSize);
      usefulVoxels.add(`${vx},${vy},${vz}`);
    }
    if (s.torqueFeasible) torquePassCount++;
    if (s.velocityFeasible) velPassCount++;
    if (s.collisionFree) colPassCount++;
    if (s.meetsApproach) approachPassCount++;
    if (s.meetsRoll) rollPassCount++;
    if (s.torqueRatio > maxTorqueRatioOverall) maxTorqueRatioOverall = s.torqueRatio;
    if (s.achievableRollDeg > maxSampleRoll) maxSampleRoll = s.achievableRollDeg;
    sumSampleRoll += s.achievableRollDeg;
    sumLinSpeed += s.maxLinearSpeedMs;
    sumAngSpeed += s.maxAngularSpeedDegS;

    sumManip += s.manip;
    sumManipNorm += manipNorm;
    sumIso += s.isotropy;

    const binIdx = Math.min(4, Math.floor(manipNorm * 5));
    histBins[binIdx]++;

    samples.push({
      position: s.pos,
      toolAxis: s.toolAxis,
      jointAngles: s.q,
      manipulability: s.manip,
      manipulabilityNorm: manipNorm,
      isotropy: s.isotropy,
      torqueRatio: s.torqueRatio,
      jointMargin: s.jointMargin,
      achievableRollDeg: s.achievableRollDeg,
      maxLinearSpeedMs: s.maxLinearSpeedMs,
      maxAngularSpeedDegS: s.maxAngularSpeedDegS,
      inTargetZone: s.inTargetZone,
      meetsApproach: s.meetsApproach,
      meetsRoll: s.meetsRoll,
      velocityFeasible: s.velocityFeasible,
      collisionFree: s.collisionFree,
      torqueFeasible: s.torqueFeasible,
      dexterous,
      useful,
    });
  }

  // Compute target zone KPIs
  const totalGrid = Math.max(1, targetGrid.length);
  const gridReachable = targetGrid.filter((g) => g.reachable).length;
  const gridUseful = targetGrid.filter((g) => g.useful).length;
  const targetReachOnlyPct = (gridReachable / totalGrid) * 100;
  const targetCoveragePct = (gridUseful / totalGrid) * 100;

  // Check peak torque across target grid too
  for (const g of targetGrid) {
    if (g.reachable && g.torqueRatio > maxTorqueRatioOverall) {
      maxTorqueRatioOverall = g.torqueRatio;
    }
  }

  const reachableGridPoints = targetGrid.filter((g) => g.reachable);
  const meanTargetManip =
    reachableGridPoints.length > 0
      ? reachableGridPoints.reduce((a, b) => a + b.manipulability, 0) /
        reachableGridPoints.length
      : actualSampleCount > 0
      ? sumManip / actualSampleCount
      : 0;
  const meanTargetManipNorm =
    reachableGridPoints.length > 0
      ? reachableGridPoints.reduce((a, b) => a + b.manipulabilityNorm, 0) /
        reachableGridPoints.length
      : actualSampleCount > 0
      ? sumManipNorm / actualSampleCount
      : 0;
  const meanTargetIso =
    reachableGridPoints.length > 0
      ? reachableGridPoints.reduce((a, b) => a + b.isotropy, 0) /
        reachableGridPoints.length
      : actualSampleCount > 0
      ? sumIso / actualSampleCount
      : 0;
  const meanAchievableRoll =
    reachableGridPoints.length > 0
      ? reachableGridPoints.reduce((a, b) => a + b.achievableRollDeg, 0) /
        reachableGridPoints.length
      : actualSampleCount > 0
      ? sumSampleRoll / actualSampleCount
      : lastJointSpanHalfDeg;
  const meanMaxLinearSpeedMs =
    actualSampleCount > 0
      ? sumLinSpeed / actualSampleCount
      : reachableGridPoints.length > 0
      ? reachableGridPoints.reduce((a, b) => a + b.maxLinearSpeedMs, 0) /
        reachableGridPoints.length
      : 0;
  const meanMaxAngularSpeedDegS =
    actualSampleCount > 0
      ? sumAngSpeed / actualSampleCount
      : reachableGridPoints.length > 0
      ? reachableGridPoints.reduce((a, b) => a + b.maxAngularSpeedDegS, 0) /
        reachableGridPoints.length
      : 0;
  const maxGridRoll = reachableGridPoints.reduce(
    (mx, g) => Math.max(mx, g.achievableRollDeg),
    0
  );
  const maxAchievableRoll = Math.max(maxGridRoll, maxSampleRoll);

  // Joint utilization statistics
  const jointUtilization: JointUtilizationStat[] = robot.activeJoints.map((j, i) => {
    const lo = j.type === "continuous" ? -Math.PI : j.limit.lower;
    const hi = j.type === "continuous" ? Math.PI : j.limit.upper;
    const span = Math.max(1e-5, hi - lo);
    const usedMin = Number.isFinite(jointMinUsed[i]) ? jointMinUsed[i] : robot.homeAngles[i] ?? 0;
    const usedMax = Number.isFinite(jointMaxUsed[i]) ? jointMaxUsed[i] : robot.homeAngles[i] ?? 0;
    const utilPct = Math.min(100, Math.max(0, ((usedMax - usedMin) / span) * 100));
    const effortLim = Math.max(0.1, j.limit.effort);
    const peakTau = jointPeakTorque[i];
    return {
      name: j.name,
      lowerDeg: Number((lo * RAD2DEG).toFixed(1)),
      upperDeg: Number((hi * RAD2DEG).toFixed(1)),
      usedMinDeg: Number((usedMin * RAD2DEG).toFixed(1)),
      usedMaxDeg: Number((usedMax * RAD2DEG).toFixed(1)),
      utilizationPct: Number(utilPct.toFixed(1)),
      peakTorqueNm: Number(peakTau.toFixed(2)),
      effortLimitNm: Number(effortLim.toFixed(1)),
      torquePct: Number(Math.min(200, (peakTau / effortLim) * 100).toFixed(1)),
    };
  });

  // Bottleneck diagnostics
  const bottlenecks: string[] = [];
  if (failReach > 0) {
    bottlenecks.push(
      `${Math.round((failReach / totalGrid) * 100)}% of target zone lies outside kinematic reach — consider moving base closer, elevating on a pedestal, or selecting a longer-reach arm.`
    );
  }
  if (failApproach > 0) {
    bottlenecks.push(
      `${Math.round((failApproach / totalGrid) * 100)}% of reachable target points cannot satisfy the ${task.approach.mode} (${task.approach.maxTiltDeg}°) approach angle — try ceiling/wall mounting or an angled wrist/TCP bracket.`
    );
  }
  if (failCollision > 0) {
    const names = Array.from(collidingNames).join(", ") || "scene obstacles";
    bottlenecks.push(
      `${Math.round((failCollision / totalGrid) * 100)}% of target points collide with ${names} — elevate base on a pedestal or invert mount above workspace.`
    );
  }
  if (failTorque > 0) {
    bottlenecks.push(
      `${Math.round((failTorque / totalGrid) * 100)}% of target points exceed static joint torque margin for ${task.payloadKg.toFixed(1)} kg payload — reduce outreach or choose a higher-payload arm.`
    );
  }
  if (failVelocity > 0 || (enforceSingleBranch && (blockedByVelocityCount > 0 || blockedByBranchFlipCount > 0))) {
    const parts: string[] = [];
    if (reqLinearSpeed > 0) parts.push(`v ≥ ${reqLinearSpeed.toFixed(2)} m/s`);
    if (reqAngularSpeed > 0) parts.push(`ω ≥ ${reqAngularSpeed.toFixed(0)}°/s`);
    const specStr = parts.length > 0 ? parts.join(" & ") : "URDF joint velocity limits";
    bottlenecks.push(
      `Velocity / branch continuity: ${
        failVelocity > 0 ? `${Math.round((failVelocity / totalGrid) * 100)}% of target points fail ${specStr}` : `enforcing single-branch continuity (${specStr})`
      } (mean guaranteed v_max = ${meanMaxLinearSpeedMs.toFixed(2)} m/s, ω_max = ${meanMaxAngularSpeedDegS.toFixed(0)}°/s${
        enforceSingleBranch ? `; ${blockedByBranchFlipCount} branch flips & ${blockedByVelocityCount} speed spikes blocked` : ""
      }).`
    );
  }
  if (failRoll > 0 && requiredRollDeg > 0) {
    bottlenecks.push(
      `${Math.round((failRoll / totalGrid) * 100)}% of target points cannot complete continuous axial rotation Δθz = ±${requiredRollDeg}° (${requiredRollDeg * 2}° sweep about tool0 +Z) without hitting joint limits or colliding (mean achievable: ±${meanAchievableRoll.toFixed(0)}°) — align the forearm axis with ẑ_TCP via mounting/tooling, or select an arm with ±360° distal-axis travel.`
    );
  }
  if (failDexterity > 0) {
    bottlenecks.push(
      `${Math.round((failDexterity / totalGrid) * 100)}% of target points sit near kinematic singularities or joint stops (low Yoshikawa manipulability).`
    );
  }
  if (bottlenecks.length === 0) {
    bottlenecks.push(
      requiredRollDeg > 0
        ? `All target points satisfy reachability, approach cone ∠(ẑ_TCP, â_d), continuous tool-Z rotation Δθz = ±${requiredRollDeg}°, obstacle clearance, static gravity torque, and manipulability constraints.`
        : "All target points satisfy reachability, approach cone ∠(ẑ_TCP, â_d), obstacle clearance, static gravity torque, and manipulability constraints."
    );
  }

  let verdict: WorkspaceMetrics["verdict"] = "infeasible";
  if (targetCoveragePct >= 88) verdict = "optimal";
  else if (targetCoveragePct >= 65) verdict = "viable";
  else if (targetCoveragePct >= 30) verdict = "marginal";

  const totalVolL = Number((totalVoxels.size * voxelVolLiters).toFixed(1));
  const usefulVolL = Number((usefulVoxels.size * voxelVolLiters).toFixed(1));

  const metrics: WorkspaceMetrics = {
    totalReachableVolumeLiters: totalVolL,
    usefulVolumeLiters: usefulVolL,
    usefulFractionPct:
      actualSampleCount > 0 ? Number(((usefulCount / actualSampleCount) * 100).toFixed(1)) : 0,
    targetCoveragePct: Number(targetCoveragePct.toFixed(1)),
    targetReachOnlyPct: Number(targetReachOnlyPct.toFixed(1)),
    meanManipulability: Number(meanTargetManip.toFixed(4)),
    meanManipulabilityNorm: Number(meanTargetManipNorm.toFixed(3)),
    meanIsotropy: Number(meanTargetIso.toFixed(3)),
    maxReachRadiusM: Number((Number.isFinite(maxReachR) ? maxReachR : robot.maxReachM).toFixed(3)),
    minReachRadiusM: Number((Number.isFinite(minReachR) ? minReachR : 0).toFixed(3)),
    boundingBox: {
      min: Number.isFinite(bboxMin[0]) ? bboxMin : [-robot.maxReachM, -robot.maxReachM, 0],
      max: Number.isFinite(bboxMax[0]) ? bboxMax : [robot.maxReachM, robot.maxReachM, robot.maxReachM],
    },
    torqueFeasiblePct:
      actualSampleCount > 0 ? Number(((torquePassCount / actualSampleCount) * 100).toFixed(1)) : 100,
    maxTorqueUtilizationPct: Number(Math.min(300, maxTorqueRatioOverall * 100).toFixed(1)),
    collisionFreePct:
      actualSampleCount > 0 ? Number(((colPassCount / actualSampleCount) * 100).toFixed(1)) : 100,
    approachPassPct:
      actualSampleCount > 0 ? Number(((approachPassCount / actualSampleCount) * 100).toFixed(1)) : 100,
    rollPassPct:
      requiredRollDeg <= 0
        ? 100
        : actualSampleCount > 0
        ? Number(((rollPassCount / actualSampleCount) * 100).toFixed(1))
        : Number(
            (
              (targetGrid.filter((g) => g.reachable && g.meetsRoll).length /
                Math.max(1, gridReachable)) *
              100
            ).toFixed(1)
          ),
    meanAchievableRollDeg: Number(meanAchievableRoll.toFixed(1)),
    maxAchievableRollDeg: Number(maxAchievableRoll.toFixed(1)),
    velocityFeasiblePct:
      reqLinearSpeed <= 0 && reqAngularSpeed <= 0 && !enforceSingleBranch
        ? 100
        : actualSampleCount > 0
        ? Number(((velPassCount / actualSampleCount) * 100).toFixed(1))
        : Number(
            (
              (targetGrid.filter((g) => g.reachable && g.velocityFeasible).length /
                Math.max(1, gridReachable)) *
              100
            ).toFixed(1)
          ),
    meanMaxLinearSpeedMs: Number(meanMaxLinearSpeedMs.toFixed(2)),
    meanMaxAngularSpeedDegS: Number(meanMaxAngularSpeedDegS.toFixed(0)),
    singleBranchContinuous: enforceSingleBranch,
    blockedByVelocityCount,
    blockedByBranchFlipCount,
    jointUtilization,
    manipulabilityHistogram: [
      { bin: "0–20%", count: histBins[0] },
      { bin: "20–40%", count: histBins[1] },
      { bin: "40–60%", count: histBins[2] },
      { bin: "60–80%", count: histBins[3] },
      { bin: "80–100%", count: histBins[4] },
    ],
    bottlenecks,
    verdict,
  };

  const solvedVolume = solveUsefulWorkspaceVolume(
    samples,
    robot,
    mount,
    task.minReachabilityPct ?? 80,
    task.bubbleShape ?? "organic"
  );

  return {
    robotId: robot.id,
    robotName: robot.name,
    mount,
    task,
    samples,
    targetGrid,
    metrics,
    solvedVolume,
    maxRawManipulability: maxRawManip,
    computeTimeMs: Math.round(performance.now() - t0),
  };
}
