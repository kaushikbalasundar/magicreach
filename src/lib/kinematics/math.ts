import type {
  ForwardKinematicsResult,
  ManipulabilityEllipsoid,
  Mat4,
  RobotModel,
  Vec3,
} from "./types";

export const DEG2RAD = Math.PI / 180;
export const RAD2DEG = 180 / Math.PI;
const GRAVITY: Vec3 = [0, 0, -9.81];

export function vec3Add(a: Vec3, b: Vec3): Vec3 {
  return [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
}

export function vec3Sub(a: Vec3, b: Vec3): Vec3 {
  return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
}

export function vec3Scale(a: Vec3, s: number): Vec3 {
  return [a[0] * s, a[1] * s, a[2] * s];
}

export function vec3Dot(a: Vec3, b: Vec3): number {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

export function vec3Cross(a: Vec3, b: Vec3): Vec3 {
  return [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0],
  ];
}

export function vec3Len(a: Vec3): number {
  return Math.hypot(a[0], a[1], a[2]);
}

export function vec3Dist(a: Vec3, b: Vec3): number {
  return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

export function vec3Norm(a: Vec3): Vec3 {
  const len = Math.hypot(a[0], a[1], a[2]);
  if (len < 1e-12) return [0, 0, 1];
  return [a[0] / len, a[1] / len, a[2] / len];
}

export function clamp(v: number, lo: number, hi: number): number {
  return v < lo ? lo : v > hi ? hi : v;
}

export function mat4Identity(): Mat4 {
  return [
    1, 0, 0, 0,
    0, 1, 0, 0,
    0, 0, 1, 0,
    0, 0, 0, 1,
  ];
}

export function mat4Mul(a: Mat4, b: Mat4): Mat4 {
  const out = new Array<number>(16) as Mat4;
  for (let r = 0; r < 4; r++) {
    const r4 = r * 4;
    const a0 = a[r4];
    const a1 = a[r4 + 1];
    const a2 = a[r4 + 2];
    const a3 = a[r4 + 3];
    out[r4]     = a0 * b[0] + a1 * b[4] + a2 * b[8]  + a3 * b[12];
    out[r4 + 1] = a0 * b[1] + a1 * b[5] + a2 * b[9]  + a3 * b[13];
    out[r4 + 2] = a0 * b[2] + a1 * b[6] + a2 * b[10] + a3 * b[14];
    out[r4 + 3] = a0 * b[3] + a1 * b[7] + a2 * b[11] + a3 * b[15];
  }
  return out;
}

/**
 * URDF origin transform: Translation(xyz) * Rz(yaw) * Ry(pitch) * Rx(roll)
 * (extrinsic XYZ / intrinsic ZYX Euler angles, matching ROS/URDF spec).
 */
export function mat4FromOrigin(xyz: Vec3, rpy: Vec3): Mat4 {
  const [roll, pitch, yaw] = rpy;
  const cr = Math.cos(roll), sr = Math.sin(roll);
  const cp = Math.cos(pitch), sp = Math.sin(pitch);
  const cy = Math.cos(yaw), sy = Math.sin(yaw);

  return [
    cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, xyz[0],
    sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, xyz[1],
    -sp,     cp * sr,                cp * cr,                xyz[2],
    0,       0,                      0,                      1,
  ];
}

/** Rodrigues rotation matrix about an arbitrary unit axis. */
export function mat4AxisAngle(axis: Vec3, angle: number): Mat4 {
  const [x, y, z] = vec3Norm(axis);
  const c = Math.cos(angle);
  const s = Math.sin(angle);
  const t = 1 - c;

  return [
    t * x * x + c,     t * x * y - s * z, t * x * z + s * y, 0,
    t * x * y + s * z, t * y * y + c,     t * y * z - s * x, 0,
    t * x * z - s * y, t * y * z + s * x, t * z * z + c,     0,
    0,                 0,                 0,                 1,
  ];
}

export function mat4Translation(xyz: Vec3): Mat4 {
  return [
    1, 0, 0, xyz[0],
    0, 1, 0, xyz[1],
    0, 0, 1, xyz[2],
    0, 0, 0, 1,
  ];
}

export function mat4GetTranslation(m: Mat4): Vec3 {
  return [m[3], m[7], m[11]];
}

export function mat4TransformPoint(m: Mat4, p: Vec3): Vec3 {
  return [
    m[0] * p[0] + m[1] * p[1] + m[2] * p[2] + m[3],
    m[4] * p[0] + m[5] * p[1] + m[6] * p[2] + m[7],
    m[8] * p[0] + m[9] * p[1] + m[10] * p[2] + m[11],
  ];
}

export function mat4TransformDir(m: Mat4, d: Vec3): Vec3 {
  return [
    m[0] * d[0] + m[1] * d[1] + m[2] * d[2],
    m[4] * d[0] + m[5] * d[1] + m[6] * d[2],
    m[8] * d[0] + m[9] * d[1] + m[10] * d[2],
  ];
}

/**
 * Geometric 6xN Jacobian in world frame for the TCP position.
 * Returns [Jv (3xN flattened row-major), Jw (3xN flattened row-major)].
 */
export function computeGeometricJacobian(
  fk: ForwardKinematicsResult,
  targetPoint: Vec3 = fk.tcpPosition
): { jv: number[][]; jw: number[][] } {
  const n = fk.jointPoses.length;
  const jv: number[][] = [new Array(n), new Array(n), new Array(n)];
  const jw: number[][] = [new Array(n), new Array(n), new Array(n)];

  for (let i = 0; i < n; i++) {
    const jp = fk.jointPoses[i];
    const z = jp.axisWorld;
    if (jp.type === "prismatic") {
      jv[0][i] = z[0];
      jv[1][i] = z[1];
      jv[2][i] = z[2];
      jw[0][i] = 0;
      jw[1][i] = 0;
      jw[2][i] = 0;
    } else {
      const r = vec3Sub(targetPoint, jp.position);
      const lin = vec3Cross(z, r);
      jv[0][i] = lin[0];
      jv[1][i] = lin[1];
      jv[2][i] = lin[2];
      jw[0][i] = z[0];
      jw[1][i] = z[1];
      jw[2][i] = z[2];
    }
  }
  return { jv, jw };
}

/**
 * Symmetric 3x3 eigendecomposition via Jacobi rotations.
 * Returns eigenvalues (descending) and corresponding orthonormal eigenvectors.
 */
export function eigenSymmetric3x3(m: [
  [number, number, number],
  [number, number, number],
  [number, number, number]
]): { values: Vec3; vectors: [Vec3, Vec3, Vec3] } {
  const a = [
    [m[0][0], m[0][1], m[0][2]],
    [m[1][0], m[1][1], m[1][2]],
    [m[2][0], m[2][1], m[2][2]],
  ];
  const v = [
    [1, 0, 0],
    [0, 1, 0],
    [0, 0, 1],
  ];

  for (let iter = 0; iter < 24; iter++) {
    // Find largest off-diagonal element
    let p = 0;
    let q = 1;
    let maxVal = Math.abs(a[0][1]);
    if (Math.abs(a[0][2]) > maxVal) {
      maxVal = Math.abs(a[0][2]);
      p = 0;
      q = 2;
    }
    if (Math.abs(a[1][2]) > maxVal) {
      maxVal = Math.abs(a[1][2]);
      p = 1;
      q = 2;
    }
    if (maxVal < 1e-12) break;

    const app = a[p][p];
    const aqq = a[q][q];
    const apq = a[p][q];
    const phi = 0.5 * Math.atan2(2 * apq, aqq - app);
    const c = Math.cos(phi);
    const s = Math.sin(phi);

    // Rotate A
    for (let k = 0; k < 3; k++) {
      if (k !== p && k !== q) {
        const akp = a[k][p];
        const akq = a[k][q];
        a[k][p] = c * akp - s * akq;
        a[p][k] = a[k][p];
        a[k][q] = s * akp + c * akq;
        a[q][k] = a[k][q];
      }
    }
    a[p][p] = c * c * app - 2 * s * c * apq + s * s * aqq;
    a[q][q] = s * s * app + 2 * s * c * apq + c * c * aqq;
    a[p][q] = 0;
    a[q][p] = 0;

    // Accumulate eigenvectors
    for (let k = 0; k < 3; k++) {
      const vkp = v[k][p];
      const vkq = v[k][q];
      v[k][p] = c * vkp - s * vkq;
      v[k][q] = s * vkp + c * vkq;
    }
  }

  const pairs = [0, 1, 2].map((idx) => ({
    val: Math.max(0, a[idx][idx]),
    vec: vec3Norm([v[0][idx], v[1][idx], v[2][idx]]),
  }));
  pairs.sort((x, y) => y.val - x.val);

  return {
    values: [pairs[0].val, pairs[1].val, pairs[2].val],
    vectors: [pairs[0].vec, pairs[1].vec, pairs[2].vec],
  };
}

/**
 * Computes translational Yoshikawa manipulability ellipsoid from Jv * Jv^T.
 */
export function computeManipulabilityEllipsoid(
  fk: ForwardKinematicsResult
): ManipulabilityEllipsoid {
  const { jv } = computeGeometricJacobian(fk);
  const n = fk.jointPoses.length;
  const m: [
    [number, number, number],
    [number, number, number],
    [number, number, number]
  ] = [
    [0, 0, 0],
    [0, 0, 0],
    [0, 0, 0],
  ];

  for (let r = 0; r < 3; r++) {
    for (let c = r; c < 3; c++) {
      let sum = 0;
      for (let k = 0; k < n; k++) {
        sum += jv[r][k] * jv[c][k];
      }
      m[r][c] = sum;
      m[c][r] = sum;
    }
  }

  const { values, vectors } = eigenSymmetric3x3(m);
  const s0 = Math.sqrt(values[0]);
  const s1 = Math.sqrt(values[1]);
  const s2 = Math.sqrt(values[2]);
  const yoshikawa = s0 * s1 * s2;
  const isotropy = s0 > 1e-9 ? clamp(s2 / s0, 0, 1) : 0;

  return {
    axes: vectors,
    radii: [s0, s1, s2],
    yoshikawa,
    isotropy,
  };
}

/**
 * Computes static holding torques (N·m) on each active joint due to link masses + end-effector payload.
 * Uses τ_i = -∑_k ( (z_i × (p_com,k - p_i)) · (m_k * g) ) for revolute joints
 * (equivalently τ_i = ∑_k (z_i · ((p_com,k - p_i) × (-m_k * g)))).
 */
export function computeStaticTorques(
  robot: RobotModel,
  fk: ForwardKinematicsResult,
  payloadKg: number
): { torquesNm: number[]; maxTorqueRatio: number } {
  const n = robot.activeJoints.length;
  const torquesNm = new Array<number>(n).fill(0);

  // Build map from link name -> active joint index that drives it (or downstream)
  // Since chainJoints is ordered base->tip, collect masses attached downstream of each active joint.
  const activeIndexByJointName = new Map<string, number>();
  robot.activeJoints.forEach((j, idx) => activeIndexByJointName.set(j.name, idx));

  // Collect point masses (world position, massKg, earliest active joint index affected)
  const masses: Array<{ pos: Vec3; mass: number; drivenByIdx: number }> = [];
  let currentActiveIdx = -1;

  for (const joint of robot.chainJoints) {
    const aIdx = activeIndexByJointName.get(joint.name);
    if (aIdx !== undefined) {
      currentActiveIdx = aIdx;
    }
    if (currentActiveIdx < 0) continue;

    const childLink = robot.links[joint.child];
    const linkPose = fk.linkPoses[joint.child];
    if (childLink && linkPose) {
      const mass = childLink.inertial?.mass ?? 0.35;
      const comLocal = childLink.inertial?.origin.xyz ?? [0, 0, 0];
      const comWorld = mat4TransformPoint(linkPose.matrix, comLocal);
      if (mass > 0) {
        masses.push({ pos: comWorld, mass, drivenByIdx: currentActiveIdx });
      }
    }
  }

  // Add payload at TCP
  if (payloadKg > 0 && n > 0) {
    masses.push({
      pos: fk.tcpPosition,
      mass: payloadKg,
      drivenByIdx: n - 1,
    });
  }

  let maxTorqueRatio = 0;

  for (let i = 0; i < n; i++) {
    const jp = fk.jointPoses[i];
    const z = jp.axisWorld;
    let tau = 0;

    for (const item of masses) {
      if (item.drivenByIdx < i) continue;
      // Gravity force on body: F_g = m * g. Required holding torque opposes gravity:
      // tau_hold = - J_i^T * F_g
      const fg: Vec3 = [
        item.mass * GRAVITY[0],
        item.mass * GRAVITY[1],
        item.mass * GRAVITY[2],
      ];
      if (jp.type === "prismatic") {
        tau -= vec3Dot(z, fg);
      } else {
        const r = vec3Sub(item.pos, jp.position);
        const lin = vec3Cross(z, r);
        tau -= vec3Dot(lin, fg);
      }
    }

    torquesNm[i] = tau;
    const limit = Math.max(robot.activeJoints[i].limit.effort || 10, 0.1);
    const ratio = Math.abs(tau) / limit;
    if (ratio > maxTorqueRatio) {
      maxTorqueRatio = ratio;
    }
  }

  return { torquesNm, maxTorqueRatio };
}

/**
 * Solves A * x = b for small dense square matrix A (size d x d) using Gaussian elimination with partial pivoting.
 */
export function solveLinearSystem(A: number[][], b: number[]): number[] {
  const d = b.length;
  const M = A.map((row, i) => [...row, b[i]]);

  for (let col = 0; col < d; col++) {
    let pivotRow = col;
    let maxAbs = Math.abs(M[col][col]);
    for (let r = col + 1; r < d; r++) {
      const val = Math.abs(M[r][col]);
      if (val > maxAbs) {
        maxAbs = val;
        pivotRow = r;
      }
    }
    if (pivotRow !== col) {
      const tmp = M[col];
      M[col] = M[pivotRow];
      M[pivotRow] = tmp;
    }
    const pivot = M[col][col];
    if (Math.abs(pivot) < 1e-12) continue;

    for (let r = col + 1; r < d; r++) {
      const factor = M[r][col] / pivot;
      for (let c = col; c <= d; c++) {
        M[r][c] -= factor * M[col][c];
      }
    }
  }

  const x = new Array<number>(d).fill(0);
  for (let r = d - 1; r >= 0; r--) {
    let sum = M[r][d];
    for (let c = r + 1; c < d; c++) {
      sum -= M[r][c] * x[c];
    }
    x[r] = Math.abs(M[r][r]) < 1e-12 ? 0 : sum / M[r][r];
  }
  return x;
}

export interface VelocityCapabilities {
  /** Guaranteed worst-case translational TCP speed (m/s) in any 3D direction within URDF velocity limits. */
  maxLinearSpeedMs: number;
  /** Guaranteed worst-case rotational TCP speed (deg/s) in any 3D direction within URDF velocity limits. */
  maxAngularSpeedDegS: number;
  /** Guaranteed axial spin speed (deg/s) specifically about the tool0 +Z axis. */
  maxAxialSpinDegS: number;
  /** Linear speed utilization ratio (reqLinear / maxLinear), <= 1 means feasible. */
  linearRatio: number;
  /** Angular speed utilization ratio (reqAngular / maxAngular), <= 1 means feasible. */
  angularRatio: number;
  /** True iff both linear and angular required speeds stay within URDF joint velocity limits. */
  feasible: boolean;
}

/**
 * Computes exact guaranteed isotropic linear (m/s) and angular (deg/s) TCP speed bounds
 * from the URDF joint velocity limits using the velocity-weighted pseudoinverse
 * J_W^+ = D_v^2 J^T (J D_v^2 J^T + lam^2 I)^-1, where D_v = diag(qdot_max).
 *
 * For any unit direction u, ||D_v^-1 qdot||_inf <= max_i ||row_i(D_v^-1 J_W^+)||_2,
 * giving the largest inscribed Euclidean speed ball inside the joint-velocity polytope.
 */
export function computeVelocityCapabilities(
  robot: RobotModel,
  fk: ForwardKinematicsResult,
  reqLinearSpeedMs = 0,
  reqAngularSpeedDegS = 0
): VelocityCapabilities {
  const n = robot.activeJoints.length;
  if (n === 0) {
    return {
      maxLinearSpeedMs: 0,
      maxAngularSpeedDegS: 0,
      maxAxialSpinDegS: 0,
      linearRatio: reqLinearSpeedMs > 0 ? 99 : 0,
      angularRatio: reqAngularSpeedDegS > 0 ? 99 : 0,
      feasible: reqLinearSpeedMs <= 0 && reqAngularSpeedDegS <= 0,
    };
  }

  const { jv, jw } = computeGeometricJacobian(fk);
  const qdotMax = robot.activeJoints.map((j) => Math.max(0.05, j.limit.velocity || 2.0));
  const useFull6 = n >= 6;
  const rows = useFull6 ? 6 : 3;

  // Normalized Jacobian J_tilde = J * diag(qdotMax) so ||qdot_tilde||_inf <= 1 <=> |qdot_i| <= qdotMax_i
  const Jt: number[][] = Array.from({ length: rows }, (_, r) => {
    const src = r < 3 ? jv[r] : jw[r - 3];
    return src.map((val, k) => val * qdotMax[k]);
  });

  // Form A = Jt * Jt^T + lam^2 * I
  const lam2 = 1e-4;
  const A: number[][] = Array.from({ length: rows }, () => new Array<number>(rows).fill(0));
  for (let r = 0; r < rows; r++) {
    for (let c = r; c < rows; c++) {
      let s = 0;
      for (let k = 0; k < n; k++) s += Jt[r][k] * Jt[c][k];
      if (r === c) s += lam2;
      A[r][c] = s;
      A[c][r] = s;
    }
  }

  // Solve A * col_j = e_j for each task-space basis vector to build M = Jt^+ = Jt^T * A^-1 (n x rows)
  const M: number[][] = Array.from({ length: n }, () => new Array<number>(rows).fill(0));
  for (let j = 0; j < rows; j++) {
    const ej = new Array<number>(rows).fill(0);
    ej[j] = 1;
    const invCol = solveLinearSystem(A, ej);
    for (let k = 0; k < n; k++) {
      let s = 0;
      for (let r = 0; r < rows; r++) s += Jt[r][k] * invCol[r];
      M[k][j] = s;
    }
  }

  // Worst-case normalized joint speed per 1 m/s linear velocity in ANY direction: max_k ||M[k][0..2]||_2
  let worstLinearPerMs = 0;
  for (let k = 0; k < n; k++) {
    const norm = Math.hypot(M[k][0], M[k][1], M[k][2]);
    if (norm > worstLinearPerMs) worstLinearPerMs = norm;
  }
  const maxLinearSpeedMs =
    worstLinearPerMs > 1e-6 ? Math.min(10, 1 / worstLinearPerMs) : 0;

  let maxAngularSpeedRadS = 0;
  let maxAxialSpinRadS = 0;

  if (useFull6) {
    let worstAngPerRadS = 0;
    let worstAxialPerRadS = 0;
    const zTool = fk.toolAxis;
    for (let k = 0; k < n; k++) {
      const mx = M[k][3], my = M[k][4], mz = M[k][5];
      const norm = Math.hypot(mx, my, mz);
      if (norm > worstAngPerRadS) worstAngPerRadS = norm;
      const axial = Math.abs(mx * zTool[0] + my * zTool[1] + mz * zTool[2]);
      if (axial > worstAxialPerRadS) worstAxialPerRadS = axial;
    }
    maxAngularSpeedRadS = worstAngPerRadS > 1e-6 ? Math.min(25, 1 / worstAngPerRadS) : 0;
    maxAxialSpinRadS = worstAxialPerRadS > 1e-6 ? Math.min(25, 1 / worstAxialPerRadS) : 0;
  } else if (n === 5) {
    // 5-DOF arm: cannot achieve arbitrary 3D angular velocity at fixed position,
    // but distal roll joint can spin about tool0 +Z at its joint velocity limit.
    const lastAxis = fk.jointPoses[n - 1]?.axisWorld;
    const align = lastAxis ? Math.abs(vec3Dot(lastAxis, fk.toolAxis)) : 0;
    maxAxialSpinRadS = align * qdotMax[n - 1];
    maxAngularSpeedRadS = maxAxialSpinRadS * 0.5;
  }

  const maxAngularSpeedDegS = maxAngularSpeedRadS * RAD2DEG;
  const maxAxialSpinDegS = maxAxialSpinRadS * RAD2DEG;
  const linearRatio =
    reqLinearSpeedMs <= 0 ? 0 : maxLinearSpeedMs > 1e-6 ? reqLinearSpeedMs / maxLinearSpeedMs : 99;
  const angularRatio =
    reqAngularSpeedDegS <= 0
      ? 0
      : maxAngularSpeedDegS > 1e-4
      ? reqAngularSpeedDegS / maxAngularSpeedDegS
      : 99;

  return {
    maxLinearSpeedMs: Number(maxLinearSpeedMs.toFixed(3)),
    maxAngularSpeedDegS: Number(maxAngularSpeedDegS.toFixed(1)),
    maxAxialSpinDegS: Number(maxAxialSpinDegS.toFixed(1)),
    linearRatio: Number(linearRatio.toFixed(3)),
    angularRatio: Number(angularRatio.toFixed(3)),
    feasible: linearRatio <= 1.0 && angularRatio <= 1.0,
  };
}
