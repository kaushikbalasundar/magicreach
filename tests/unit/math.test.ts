import { describe, expect, it } from "vitest";
import {
  computeForwardKinematics,
  computeGeometricJacobian,
  computeManipulabilityEllipsoid,
  computeStaticTorques,
  DEFAULT_MOUNT,
  DEG2RAD,
  eigenSymmetric3x3,
  mat4AxisAngle,
  mat4FromOrigin,
  mat4GetTranslation,
  mat4Identity,
  mat4Mul,
  mat4TransformDir,
  mat4TransformPoint,
  mat4Translation,
  parseUrdf,
  solveLinearSystem,
  vec3Add,
  vec3Cross,
  vec3Dist,
  vec3Dot,
  vec3Len,
  vec3Norm,
  vec3Scale,
  vec3Sub,
  type Mat4,
  type MountConfig,
  type Vec3,
} from "../../src/lib/kinematics";
import { getRobotById } from "../../src/lib/robots/catalog";

function extractRot3x3(m: Mat4): number[][] {
  return [
    [m[0], m[1], m[2]],
    [m[4], m[5], m[6]],
    [m[8], m[9], m[10]],
  ];
}

function det3x3(R: number[][]): number {
  return (
    R[0][0] * (R[1][1] * R[2][2] - R[1][2] * R[2][1]) -
    R[0][1] * (R[1][0] * R[2][2] - R[1][2] * R[2][0]) +
    R[0][2] * (R[1][0] * R[2][1] - R[1][1] * R[2][0])
  );
}

function expectValidSE3(m: Mat4, tol = 1e-10) {
  const R = extractRot3x3(m);
  // Bottom row must be [0, 0, 0, 1]
  expect(m[12]).toBeCloseTo(0, 10);
  expect(m[13]).toBeCloseTo(0, 10);
  expect(m[14]).toBeCloseTo(0, 10);
  expect(m[15]).toBeCloseTo(1, 10);

  // Orthonormality: R^T * R = I
  for (let i = 0; i < 3; i++) {
    for (let j = 0; j < 3; j++) {
      const dot = R[0][i] * R[0][j] + R[1][i] * R[1][j] + R[2][i] * R[2][j];
      expect(Math.abs(dot - (i === j ? 1 : 0))).toBeLessThan(tol);
    }
  }

  // Right-handed proper rotation: det(R) = +1
  expect(Math.abs(det3x3(R) - 1)).toBeLessThan(tol);
}

describe("Vector & SE(3) Homogeneous Transforms", () => {
  it("satisfies basic 3D vector algebra invariants", () => {
    const a: Vec3 = [1, 2, 3];
    const b: Vec3 = [-4, 5, -6];
    expect(vec3Add(a, b)).toEqual([-3, 7, -3]);
    expect(vec3Sub(a, b)).toEqual([5, -3, 9]);
    expect(vec3Scale(a, 2.5)).toEqual([2.5, 5, 7.5]);
    expect(vec3Dot(a, b)).toBe(-12);
    const c = vec3Cross(a, b);
    // Cross product is orthogonal to both inputs
    expect(vec3Dot(c, a)).toBeCloseTo(0, 12);
    expect(vec3Dot(c, b)).toBeCloseTo(0, 12);
    expect(vec3Len([3, 4, 12])).toBeCloseTo(13, 12);
    expect(vec3Dist([1, 2, 3], [4, 6, 3])).toBeCloseTo(5, 12);
    expect(vec3Len(vec3Norm([10, -20, 30]))).toBeCloseTo(1, 12);
    // Degenerate zero vector returns unit vector rather than NaN
    const zeroNorm = vec3Norm([0, 0, 0]);
    expect(vec3Len(zeroNorm)).toBeCloseTo(1, 12);
  });

  it("produces valid SO(3)/SE(3) matrices from mat4AxisAngle across angles and arbitrary axes", () => {
    const axes: Vec3[] = [
      [1, 0, 0],
      [0, 1, 0],
      [0, 0, 1],
      [1, 1, 0],
      [2, -3, 5],
    ];
    const anglesDeg = [0, 90, 180, -90, 37.5, -142.3];

    for (const axis of axes) {
      const unitAxis = vec3Norm(axis);
      for (const deg of anglesDeg) {
        const rad = deg * DEG2RAD;
        const m = mat4AxisAngle(axis, rad);
        expectValidSE3(m);

        // Rotation axis is an invariant eigenvector with eigenvalue +1
        const rotAxis = mat4TransformDir(m, unitAxis);
        expect(vec3Dist(rotAxis, unitAxis)).toBeLessThan(1e-10);

        // Inverse rotation R(a, -theta) * R(a, theta) = I
        const inv = mat4AxisAngle(axis, -rad);
        const prod = mat4Mul(m, inv);
        const id = mat4Identity();
        for (let k = 0; k < 16; k++) {
          expect(Math.abs(prod[k] - id[k])).toBeLessThan(1e-10);
        }
      }
    }

    // Specific geometric checks: 90 deg about +Z maps +X -> +Y, +Y -> -X
    const rz90 = mat4AxisAngle([0, 0, 1], Math.PI / 2);
    expect(vec3Dist(mat4TransformDir(rz90, [1, 0, 0]), [0, 1, 0])).toBeLessThan(1e-12);
    expect(vec3Dist(mat4TransformDir(rz90, [0, 1, 0]), [-1, 0, 0])).toBeLessThan(1e-12);

    // 180 deg about +Z negates any vector in XY plane and keeps Z unchanged
    const rz180 = mat4AxisAngle([0, 0, 1], Math.PI);
    expect(vec3Dist(mat4TransformDir(rz180, [0.7, -0.4, 1.2]), [-0.7, 0.4, 1.2])).toBeLessThan(1e-12);

    // 0 deg equals identity
    const r0 = mat4AxisAngle([3, 4, 5], 0);
    expect(r0).toEqual(mat4Identity());
  });

  it("matches ROS/URDF T(xyz) * Rz(yaw) * Ry(pitch) * Rx(roll) in mat4FromOrigin", () => {
    const cases: Array<{ xyz: Vec3; rpy: Vec3 }> = [
      { xyz: [0, 0, 0], rpy: [0, 0, 0] },
      { xyz: [0.3, -0.4, 0.5], rpy: [0.4, -0.7, 1.2] },
      { xyz: [-1.2, 0.8, 0.15], rpy: [Math.PI, -Math.PI / 2, Math.PI / 3] },
    ];

    for (const { xyz, rpy } of cases) {
      const m = mat4FromOrigin(xyz, rpy);
      expectValidSE3(m);
      expect(vec3Dist(mat4GetTranslation(m), xyz)).toBeLessThan(1e-12);

      // Independent composition: T(xyz) * Rz(yaw) * Ry(pitch) * Rx(roll)
      const composed = mat4Mul(
        mat4Translation(xyz),
        mat4Mul(
          mat4AxisAngle([0, 0, 1], rpy[2]),
          mat4Mul(mat4AxisAngle([0, 1, 0], rpy[1]), mat4AxisAngle([1, 0, 0], rpy[0]))
        )
      );
      for (let k = 0; k < 16; k++) {
        expect(Math.abs(m[k] - composed[k])).toBeLessThan(1e-10);
      }
    }
  });

  it("preserves associativity in mat4Mul and distinguishes point vs direction transform", () => {
    const A = mat4FromOrigin([0.5, -0.2, 0.3], [0.3, -0.5, 0.8]);
    const B = mat4FromOrigin([-0.1, 0.4, 0.2], [-0.2, 0.9, -0.4]);
    const C = mat4FromOrigin([0.2, 0.2, -0.6], [1.1, 0.1, -0.7]);

    const ab_c = mat4Mul(mat4Mul(A, B), C);
    const a_bc = mat4Mul(A, mat4Mul(B, C));
    expectValidSE3(ab_c);
    for (let k = 0; k < 16; k++) {
      expect(Math.abs(ab_c[k] - a_bc[k])).toBeLessThan(1e-10);
    }

    const p: Vec3 = [1, 2, 3];
    const pTransformed = mat4TransformPoint(A, p);
    const dTransformed = mat4TransformDir(A, p);

    // Point transform = dir transform + translation
    const expectedPoint = vec3Add(dTransformed, mat4GetTranslation(A));
    expect(vec3Dist(pTransformed, expectedPoint)).toBeLessThan(1e-12);
    // Direction transform preserves length under rigid SE(3)
    expect(vec3Len(dTransformed)).toBeCloseTo(vec3Len(p), 10);
    // Point transform differs from direction transform when translation != 0
    expect(vec3Dist(pTransformed, dTransformed)).toBeCloseTo(vec3Len(mat4GetTranslation(A)), 10);
  });
});

describe("Symmetric 3x3 Eigendecomposition & Linear Solver", () => {
  function verifySpectralDecomposition(
    M: [[number, number, number], [number, number, number], [number, number, number]],
    tol = 1e-8
  ) {
    const { values, vectors } = eigenSymmetric3x3(M);
    // Descending order
    expect(values[0]).toBeGreaterThanOrEqual(values[1] - 1e-12);
    expect(values[1]).toBeGreaterThanOrEqual(values[2] - 1e-12);

    // Eigenvectors are orthonormal
    for (let i = 0; i < 3; i++) {
      expect(vec3Len(vectors[i])).toBeCloseTo(1, 9);
      for (let j = i + 1; j < 3; j++) {
        expect(Math.abs(vec3Dot(vectors[i], vectors[j]))).toBeLessThan(tol);
      }
    }

    // Reconstruct V * diag(lambda) * V^T and compare to M
    for (let r = 0; r < 3; r++) {
      for (let c = 0; c < 3; c++) {
        const reconstructed =
          values[0] * vectors[0][r] * vectors[0][c] +
          values[1] * vectors[1][r] * vectors[1][c] +
          values[2] * vectors[2][r] * vectors[2][c];
        expect(Math.abs(reconstructed - M[r][c])).toBeLessThan(tol);
      }
    }
    return { values, vectors };
  }

  it("reconstructs general PSD matrices via V * Lambda * V^T = M", () => {
    // Construct M = Q * diag(7.5, 2.25, 0.4) * Q^T from an arbitrary SO(3) rotation Q
    const rotMat = mat4FromOrigin([0, 0, 0], [0.65, -0.42, 1.15]);
    const Q = extractRot3x3(rotMat);
    const trueVals = [7.5, 2.25, 0.4];
    const M: [[number, number, number], [number, number, number], [number, number, number]] = [
      [0, 0, 0],
      [0, 0, 0],
      [0, 0, 0],
    ];
    for (let r = 0; r < 3; r++) {
      for (let c = 0; c < 3; c++) {
        M[r][c] =
          trueVals[0] * Q[r][0] * Q[c][0] +
          trueVals[1] * Q[r][1] * Q[c][1] +
          trueVals[2] * Q[r][2] * Q[c][2];
      }
    }

    const { values } = verifySpectralDecomposition(M, 1e-7);
    expect(values[0]).toBeCloseTo(7.5, 6);
    expect(values[1]).toBeCloseTo(2.25, 6);
    expect(values[2]).toBeCloseTo(0.4, 6);
  });

  it("handles identity, diagonal, rank-deficient, and zero matrices", () => {
    const id = verifySpectralDecomposition([
      [1, 0, 0],
      [0, 1, 0],
      [0, 0, 1],
    ]);
    expect(id.values[0]).toBeCloseTo(1, 9);
    expect(id.values[1]).toBeCloseTo(1, 9);
    expect(id.values[2]).toBeCloseTo(1, 9);

    // Rank-1 matrix u * u^T where u = [1, 2, 2], ||u||^2 = 9
    const rank1 = verifySpectralDecomposition([
      [1, 2, 2],
      [2, 4, 4],
      [2, 4, 4],
    ]);
    expect(rank1.values[0]).toBeCloseTo(9, 7);
    expect(rank1.values[1]).toBeCloseTo(0, 7);
    expect(rank1.values[2]).toBeCloseTo(0, 7);

    // Rank-2 matrix (singular in Z)
    const rank2 = verifySpectralDecomposition([
      [5, 2, 0],
      [2, 2, 0],
      [0, 0, 0],
    ]);
    // Eigenvalues of [[5,2],[2,2]]: trace=7, det=6 => 6 and 1
    expect(rank2.values[0]).toBeCloseTo(6, 7);
    expect(rank2.values[1]).toBeCloseTo(1, 7);
    expect(rank2.values[2]).toBeCloseTo(0, 7);

    // Zero matrix
    const zero = verifySpectralDecomposition([
      [0, 0, 0],
      [0, 0, 0],
      [0, 0, 0],
    ]);
    expect(zero.values).toEqual([0, 0, 0]);
  });

  it("solves dense linear systems accurately including zero-diagonal row-pivoting cases", () => {
    // Requires row pivoting: A[0][0] === 0
    const A = [
      [0, 2, 1],
      [1, -2, -3],
      [-1, 1, 2],
    ];
    const xTrue = [2, -3, 4];
    const b = A.map((row) => row.reduce((acc, v, j) => acc + v * xTrue[j], 0));
    const x = solveLinearSystem(A, b);
    for (let i = 0; i < 3; i++) {
      expect(x[i]).toBeCloseTo(xTrue[i], 9);
    }

    // 6x6 system with off-diagonal dominance
    const A6 = [
      [0, 0, 0, 0, 0, 2],
      [0, 0, 0, 0, 3, 1],
      [0, 0, 0, 4, 1, 0],
      [0, 0, 5, 1, 0, 0],
      [0, 6, 1, 0, 0, 0],
      [7, 1, 0, 0, 0, 0],
    ];
    const x6True = [1.5, -2.0, 0.5, 3.25, -1.75, 4.0];
    const b6 = A6.map((row) => row.reduce((acc, v, j) => acc + v * x6True[j], 0));
    const x6 = solveLinearSystem(A6, b6);
    for (let i = 0; i < 6; i++) {
      expect(x6[i]).toBeCloseTo(x6True[i], 9);
    }
  });
});

describe("Central Finite-Difference Verification of Geometric Jacobian", () => {
  function verifyJacobianAgainstFiniteDiff(
    robotId: string,
    q: number[],
    mount: MountConfig,
    tol = 1e-4
  ) {
    const robot = getRobotById(robotId)!;
    const fk = computeForwardKinematics(robot, q, mount);
    const { jv, jw } = computeGeometricJacobian(fk);
    const eps = 1e-6;
    const n = robot.activeJoints.length;

    expect(jv[0].length).toBe(n);
    expect(jw[0].length).toBe(n);

    for (let i = 0; i < n; i++) {
      const qPlus = [...q];
      const qMinus = [...q];
      qPlus[i] += eps;
      qMinus[i] -= eps;

      const fkPlus = computeForwardKinematics(robot, qPlus, mount);
      const fkMinus = computeForwardKinematics(robot, qMinus, mount);

      // Translational Jacobian Jv: dp_tcp / dq_i
      const numJv: Vec3 = [
        (fkPlus.tcpPosition[0] - fkMinus.tcpPosition[0]) / (2 * eps),
        (fkPlus.tcpPosition[1] - fkMinus.tcpPosition[1]) / (2 * eps),
        (fkPlus.tcpPosition[2] - fkMinus.tcpPosition[2]) / (2 * eps),
      ];

      expect(Math.abs(jv[0][i] - numJv[0])).toBeLessThan(tol);
      expect(Math.abs(jv[1][i] - numJv[1])).toBeLessThan(tol);
      expect(Math.abs(jv[2][i] - numJv[2])).toBeLessThan(tol);

      // Angular Jacobian Jw: [omega]_x = (dR/dq_i) * R^T
      const Rp = extractRot3x3(fkPlus.tcpMatrix);
      const Rm = extractRot3x3(fkMinus.tcpMatrix);
      const R = extractRot3x3(fk.tcpMatrix);
      const dR = [0, 1, 2].map((r) => [0, 1, 2].map((c) => (Rp[r][c] - Rm[r][c]) / (2 * eps)));
      // S = dR * R^T is skew-symmetric: [[0, -wz, wy], [wz, 0, -wx], [-wy, wx, 0]]
      const S = [0, 1, 2].map((r) =>
        [0, 1, 2].map((c) => dR[r][0] * R[c][0] + dR[r][1] * R[c][1] + dR[r][2] * R[c][2])
      );
      const numJw: Vec3 = [S[2][1], S[0][2], S[1][0]];

      expect(Math.abs(jw[0][i] - numJw[0])).toBeLessThan(tol);
      expect(Math.abs(jw[1][i] - numJw[1])).toBeLessThan(tol);
      expect(Math.abs(jw[2][i] - numJw[2])).toBeLessThan(tol);
    }
  }

  it("matches central finite differences on 6-DOF UR5e across tabletop and tilted mounts", () => {
    const q1 = [0.4, -0.75, 1.1, -0.6, 0.9, -0.3];
    verifyJacobianAgainstFiniteDiff("ur5e", q1, DEFAULT_MOUNT, 1e-4);

    const tiltedMount: MountConfig = {
      type: "tilted",
      label: "Tilted + Offset TCP",
      basePosition: [0.25, -0.15, 0.4],
      baseRpy: [0.3, 0.55, -0.8],
      tcpOffset: [0.05, -0.03, 0.14],
      tcpRpy: [0.2, -0.4, 0.6],
    };
    const q2 = [-0.8, 0.35, -1.2, 0.85, -0.5, 1.1];
    verifyJacobianAgainstFiniteDiff("ur5e", q2, tiltedMount, 1e-4);
  });

  it("matches central finite differences on 7-DOF KUKA LBR Med 7 across poses and inverted mount", () => {
    const q1 = [0.3, 0.5, -0.4, -1.1, 0.6, 0.9, -0.5];
    verifyJacobianAgainstFiniteDiff("kuka-lbr-med-7", q1, DEFAULT_MOUNT, 1e-4);

    const ceilingMount: MountConfig = {
      type: "ceiling",
      label: "Inverted Ceiling",
      basePosition: [0.1, 0.2, 1.1],
      baseRpy: [Math.PI, 0.1, 0.4],
      tcpOffset: [0.02, 0.04, 0.12],
      tcpRpy: [0, 0.3, 0],
    };
    const q2 = [-0.5, -0.3, 0.7, 0.9, -0.8, -0.6, 0.4];
    verifyJacobianAgainstFiniteDiff("kuka-lbr-med-7", q2, ceilingMount, 1e-4);
  });

  it("matches central finite differences on a mixed revolute + prismatic arm", () => {
    const rpUrdf = `<?xml version="1.0"?>
    <robot name="rp_arm">
      <link name="base"/>
      <joint name="j_rev" type="revolute">
        <parent link="base"/><child link="l1"/>
        <origin xyz="0 0 0.2" rpy="0 0 0"/><axis xyz="0 0 1"/>
        <limit lower="-3.14" upper="3.14" effort="50" velocity="2"/>
      </joint>
      <link name="l1"/>
      <joint name="j_pris" type="prismatic">
        <parent link="l1"/><child link="l2"/>
        <origin xyz="0.2 0 0" rpy="0 0.3 0"/><axis xyz="1 0 0"/>
        <limit lower="0" upper="0.5" effort="100" velocity="1"/>
      </joint>
      <link name="l2"/>
    </robot>`;
    const arm = parseUrdf(rpUrdf);
    const q = [0.65, 0.22];
    const fk = computeForwardKinematics(arm, q, DEFAULT_MOUNT);
    const { jv } = computeGeometricJacobian(fk);
    const eps = 1e-6;
    for (let i = 0; i < 2; i++) {
      const qp = [...q];
      const qm = [...q];
      qp[i] += eps;
      qm[i] -= eps;
      const fkp = computeForwardKinematics(arm, qp, DEFAULT_MOUNT);
      const fkm = computeForwardKinematics(arm, qm, DEFAULT_MOUNT);
      for (let d = 0; d < 3; d++) {
        const num = (fkp.tcpPosition[d] - fkm.tcpPosition[d]) / (2 * eps);
        expect(Math.abs(jv[d][i] - num)).toBeLessThan(1e-5);
      }
    }
    // Manipulability ellipsoid singular values are non-negative and descending
    const ell = computeManipulabilityEllipsoid(fk);
    expect(ell.radii[0]).toBeGreaterThanOrEqual(ell.radii[1]);
    expect(ell.radii[1]).toBeGreaterThanOrEqual(ell.radii[2]);
    // 2-DOF arm cannot span 3D translational space => smallest singular value == 0
    expect(ell.radii[2]).toBeCloseTo(0, 6);
    expect(ell.yoshikawa).toBeCloseTo(0, 6);
  });
});

describe("Analytical Static Gravity Torque Verification", () => {
  const G = 9.81;

  function buildCantileverArm(linkLengthM: number, linkMassKg: number, effortNm = 100) {
    const urdf = `<?xml version="1.0"?>
    <robot name="cantilever_1dof">
      <link name="base_link"/>
      <joint name="shoulder_pitch" type="revolute">
        <parent link="base_link"/>
        <child link="beam"/>
        <origin xyz="0 0 0.5" rpy="0 0 0"/>
        <axis xyz="0 1 0"/>
        <limit lower="-3.14159" upper="3.14159" effort="${effortNm}" velocity="2.0"/>
      </joint>
      <link name="beam">
        <inertial>
          <origin xyz="${(linkLengthM * 0.5).toFixed(6)} 0 0" rpy="0 0 0"/>
          <mass value="${linkMassKg}"/>
        </inertial>
      </link>
      <joint name="tip_fixed" type="fixed">
        <parent link="beam"/>
        <child link="tip"/>
        <origin xyz="${linkLengthM.toFixed(6)} 0 0" rpy="0 0 0"/>
      </joint>
      <link name="tip">
        <inertial>
          <origin xyz="0 0 0" rpy="0 0 0"/>
          <mass value="0"/>
        </inertial>
      </link>
    </robot>`;
    return parseUrdf(urdf);
  }

  const zeroTcpMount: MountConfig = {
    ...DEFAULT_MOUNT,
    tcpOffset: [0, 0, 0],
    tcpRpy: [0, 0, 0],
  };

  it("matches analytical cantilever torque tau = m * g * L horizontally and ~0 vertically", () => {
    const L = 0.6;
    const payloadKg = 2.5;
    const arm = buildCantileverArm(L, 0, 50);

    // Horizontal (q = 0): |tau| = m * g * L
    const fkHoriz = computeForwardKinematics(arm, [0], zeroTcpMount);
    const resHoriz = computeStaticTorques(arm, fkHoriz, payloadKg);
    const expectedNm = payloadKg * G * L;
    expect(Math.abs(resHoriz.torquesNm[0])).toBeCloseTo(expectedNm, 5);
    expect(resHoriz.maxTorqueRatio).toBeCloseTo(expectedNm / 50, 5);

    // Pointing straight UP (q = -pi/2 about +Y maps +X -> +Z): tau = 0
    const fkUp = computeForwardKinematics(arm, [-Math.PI / 2], zeroTcpMount);
    expect(fkUp.tcpPosition[2]).toBeCloseTo(0.5 + L, 5);
    const resUp = computeStaticTorques(arm, fkUp, payloadKg);
    expect(Math.abs(resUp.torquesNm[0])).toBeLessThan(1e-6);

    // Pointing straight DOWN (q = +pi/2 about +Y maps +X -> -Z): tau = 0
    const fkDown = computeForwardKinematics(arm, [Math.PI / 2], zeroTcpMount);
    expect(fkDown.tcpPosition[2]).toBeCloseTo(0.5 - L, 5);
    const resDown = computeStaticTorques(arm, fkDown, payloadKg);
    expect(Math.abs(resDown.torquesNm[0])).toBeLessThan(1e-6);

    // Angled 60 deg below horizontal (q = +pi/3): |tau| = m * g * L * cos(60 deg)
    const fk60 = computeForwardKinematics(arm, [Math.PI / 3], zeroTcpMount);
    const res60 = computeStaticTorques(arm, fk60, payloadKg);
    expect(Math.abs(res60.torquesNm[0])).toBeCloseTo(expectedNm * Math.cos(Math.PI / 3), 5);
  });

  it("superposes link CoM gravity torque and payload torque accurately", () => {
    const L = 0.8;
    const linkMass = 3.0;
    const payload = 1.5;
    const arm = buildCantileverArm(L, linkMass, 100);

    const fk = computeForwardKinematics(arm, [0], zeroTcpMount);
    const res = computeStaticTorques(arm, fk, payload);
    const expected = (linkMass * (L / 2) + payload * L) * G;
    expect(Math.abs(res.torquesNm[0])).toBeCloseTo(expected, 5);
  });

  it("returns exactly zero torque for zero link mass and zero payload", () => {
    const arm = buildCantileverArm(0.5, 0, 20);
    const fk = computeForwardKinematics(arm, [0], zeroTcpMount);
    const res = computeStaticTorques(arm, fk, 0);
    expect(res.torquesNm).toEqual([0]);
    expect(res.maxTorqueRatio).toBe(0);
  });

  it("computes holding force F = m * g for a vertical prismatic lift joint", () => {
    const urdf = `<?xml version="1.0"?>
    <robot name="vertical_lift">
      <link name="base_link"/>
      <joint name="lift" type="prismatic">
        <parent link="base_link"/><child link="carriage"/>
        <origin xyz="0 0 0" rpy="0 0 0"/><axis xyz="0 0 1"/>
        <limit lower="0" upper="1.0" effort="200" velocity="1"/>
      </joint>
      <link name="carriage">
        <inertial><origin xyz="0 0 0" rpy="0 0 0"/><mass value="2.0"/></inertial>
      </link>
    </robot>`;
    const arm = parseUrdf(urdf);
    const fk = computeForwardKinematics(arm, [0.4], zeroTcpMount);
    const res = computeStaticTorques(arm, fk, 3.0);
    // Total mass = 5 kg lifted against -Z gravity => +5 * 9.81 N along +Z
    expect(res.torquesNm[0]).toBeCloseTo(5.0 * G, 5);
  });
});
