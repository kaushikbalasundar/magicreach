import { describe, expect, it } from "vitest";
import {
  analyzeWorkspace,
  buildFreeformIsoSurface,
  checkChainCollisions,
  checkSelfCollisions,
  computeApproachErrorDeg,
  computeContinuousEeRollSpan,
  computeForwardKinematics,
  computeVelocityCapabilities,
  DEFAULT_MOUNT,
  DEFAULT_TASK,
  getApproachAxis,
  solveInverseKinematics,
  solveUsefulWorkspaceVolume,
  vec3Dist,
  vec3Dot,
  type ApproachConstraint,
  type ObstacleBox,
  type Vec3,
} from "../../src/lib/kinematics";
import { getRobotById, getRobotCatalog } from "../../src/lib/robots/catalog";

function expectWithinJointLimits(robotId: string, angles: number[]) {
  const robot = getRobotById(robotId)!;
  expect(angles.length).toBe(robot.activeJoints.length);
  for (let i = 0; i < robot.activeJoints.length; i++) {
    const j = robot.activeJoints[i];
    expect(Number.isFinite(angles[i])).toBe(true);
    if (j.type !== "continuous") {
      expect(angles[i]).toBeGreaterThanOrEqual(j.limit.lower - 1e-9);
      expect(angles[i]).toBeLessThanOrEqual(j.limit.upper + 1e-9);
    }
  }
}

describe("FK -> IK Round-Trip Across 4-DOF, 5-DOF, 6-DOF, and 7-DOF Arms", () => {
  const cases: Array<{ id: string; dof: number; qSamples: number[][] }> = [
    {
      id: "openmanipulator-x",
      dof: 4,
      qSamples: [
        [0.2, 0.35, -0.45, 0.3],
        [-0.5, 0.15, 0.25, -0.4],
      ],
    },
    {
      id: "lerobot-so101",
      dof: 5,
      qSamples: [
        [0.25, 0.3, -0.5, 0.4, 0.2],
        [-0.4, -0.2, 0.6, -0.35, -0.5],
      ],
    },
    {
      id: "ur5e",
      dof: 6,
      qSamples: [
        [0.3, -0.7, 1.1, -0.5, 0.8, 0.2],
        [-0.6, -0.4, 0.9, -0.8, -0.7, -0.3],
      ],
    },
    {
      id: "seeed-rebot-b601",
      dof: 6,
      qSamples: [
        [0.25, 0.4, -0.9, 0.3, 0.6, -0.2],
        [-0.45, 0.25, -0.75, -0.25, 0.5, 0.4],
      ],
    },
    {
      id: "kuka-lbr-med-7",
      dof: 7,
      qSamples: [
        [0.2, 0.5, -0.1, -1.2, 0.2, 0.9, 0.1],
        [-0.4, 0.45, 0.25, -1.1, -0.3, 1.0, -0.2],
      ],
    },
    {
      id: "franka-panda",
      dof: 7,
      qSamples: [
        [0.2, -0.35, 0.1, -1.8, 0.15, 1.5, 0.4],
        [-0.35, 0.25, -0.2, -1.6, -0.2, 1.4, -0.3],
      ],
    },
  ];

  for (const tc of cases) {
    it(`recovers FK positions via IK for ${tc.dof}-DOF ${tc.id} without violating joint limits`, () => {
      const robot = getRobotById(tc.id)!;
      expect(robot.dof).toBe(tc.dof);

      for (const qTrue of tc.qSamples) {
        const fkTrue = computeForwardKinematics(robot, qTrue, DEFAULT_MOUNT);
        const ik = solveInverseKinematics(robot, fkTrue.tcpPosition, {
          mount: DEFAULT_MOUNT,
          approach: { mode: "any", axis: [0, 0, -1], maxTiltDeg: 180 },
          multiStart: true,
          maxIterations: 60,
          positionToleranceM: 0.01,
        });

        expect(ik.success).toBe(true);
        expect(ik.positionErrorM).toBeLessThan(0.015);
        expect(vec3Dist(ik.fk.tcpPosition, fkTrue.tcpPosition)).toBeCloseTo(ik.positionErrorM, 8);
        expectWithinJointLimits(tc.id, ik.jointAngles);
      }
    });
  }
});

describe("Joint-Limit Invariant & Unreachable Targets", () => {
  it("never violates joint limits even for wildly unreachable targets and reports success: false", () => {
    const armIds = ["openmanipulator-x", "lerobot-so101", "ur5e", "seeed-rebot-b601", "kuka-lbr-med-7", "franka-panda"];
    const impossibleTargets: Vec3[] = [
      [5.0, 0.0, 0.5],
      [-3.5, 4.2, 2.8],
      [0.0, 0.0, -4.0],
    ];

    for (const id of armIds) {
      const robot = getRobotById(id)!;
      for (const target of impossibleTargets) {
        const ik = solveInverseKinematics(robot, target, {
          mount: DEFAULT_MOUNT,
          approach: { mode: "top-down", axis: [0, 0, -1], maxTiltDeg: 25 },
          multiStart: true,
        });
        expect(ik.success).toBe(false);
        expect(ik.positionErrorM).toBeGreaterThan(1.0);
        expectWithinJointLimits(id, ik.jointAngles);
      }
    }
  });
});

describe("Approach Orientation Constraints", () => {
  it("computes exact approach axes and angular deviations", () => {
    expect(getApproachAxis({ mode: "top-down", axis: [0, 0, 0], maxTiltDeg: 20 })).toEqual([0, 0, -1]);
    expect(getApproachAxis({ mode: "bottom-up", axis: [0, 0, 0], maxTiltDeg: 20 })).toEqual([0, 0, 1]);
    expect(getApproachAxis({ mode: "horizontal-x", axis: [0, 0, 0], maxTiltDeg: 20 })).toEqual([1, 0, 0]);
    expect(getApproachAxis({ mode: "horizontal-neg-x", axis: [0, 0, 0], maxTiltDeg: 20 })).toEqual([-1, 0, 0]);
    expect(getApproachAxis({ mode: "horizontal-y", axis: [0, 0, 0], maxTiltDeg: 20 })).toEqual([0, 1, 0]);
    expect(getApproachAxis({ mode: "horizontal-neg-y", axis: [0, 0, 0], maxTiltDeg: 20 })).toEqual([0, -1, 0]);
    expect(getApproachAxis({ mode: "any", axis: [0, 0, -1], maxTiltDeg: 20 })).toBeNull();

    expect(
      computeApproachErrorDeg([0, 0, -1], { mode: "top-down", axis: [0, 0, -1], maxTiltDeg: 20 })
    ).toBeCloseTo(0, 6);
    expect(
      computeApproachErrorDeg([1, 0, 0], { mode: "top-down", axis: [0, 0, -1], maxTiltDeg: 20 })
    ).toBeCloseTo(90, 6);
    expect(
      computeApproachErrorDeg([0, 0, 1], { mode: "top-down", axis: [0, 0, -1], maxTiltDeg: 20 })
    ).toBeCloseTo(180, 6);
    expect(
      computeApproachErrorDeg([1, 0, 0], { mode: "any", axis: [0, 0, -1], maxTiltDeg: 20 })
    ).toBe(0);
  });

  it("enforces top-down, horizontal-x, bottom-up, and any approach modes in IK", () => {
    const ur5e = getRobotById("ur5e")!;

    const modes: Array<{
      approach: ApproachConstraint;
      target: Vec3;
      expectedDir: Vec3 | null;
    }> = [
      {
        approach: { mode: "top-down", axis: [0, 0, -1], maxTiltDeg: 20 },
        target: [0.45, 0.0, 0.25],
        expectedDir: [0, 0, -1],
      },
      {
        approach: { mode: "horizontal-x", axis: [1, 0, 0], maxTiltDeg: 20 },
        target: [0.48, 0.0, 0.4],
        expectedDir: [1, 0, 0],
      },
      {
        approach: { mode: "bottom-up", axis: [0, 0, 1], maxTiltDeg: 25 },
        target: [0.4, 0.1, 0.45],
        expectedDir: [0, 0, 1],
      },
      {
        approach: { mode: "any", axis: [0, 0, -1], maxTiltDeg: 180 },
        target: [0.45, 0.1, 0.3],
        expectedDir: null,
      },
    ];

    for (const m of modes) {
      const ik = solveInverseKinematics(ur5e, m.target, {
        mount: DEFAULT_MOUNT,
        approach: m.approach,
        multiStart: true,
        maxIterations: 65,
      });
      expect(ik.success).toBe(true);
      expect(ik.positionErrorM).toBeLessThan(0.018);
      if (m.expectedDir) {
        expect(ik.orientationErrorDeg).toBeLessThanOrEqual(m.approach.maxTiltDeg + 1.5);
        expect(vec3Dot(ik.fk.toolAxis, m.expectedDir)).toBeGreaterThan(
          Math.cos(((m.approach.maxTiltDeg + 2) * Math.PI) / 180)
        );
      } else {
        expect(ik.orientationErrorDeg).toBe(0);
      }
      expectWithinJointLimits("ur5e", ik.jointAngles);
    }
  });
});

describe("Obstacle AABB Collision Checking", () => {
  const ur5e = getRobotById("ur5e")!;

  it("does NOT falsely flag base link seated on a table obstacle", () => {
    const table: ObstacleBox = {
      id: "worktable",
      label: "Workbench Surface",
      kind: "table",
      center: [0.25, 0, -0.025],
      size: [1.4, 1.2, 0.05], // top surface at Z = 0.00, exactly touching base_link at [0,0,0]
    };

    const fk = computeForwardKinematics(ur5e, [0, -0.6, 1.0, -0.5, 0.4, 0], DEFAULT_MOUNT);
    // Confirm arm stays above table (Z > 0.05) on all distal links
    const res = checkChainCollisions(fk, [table]);
    expect(res.collisionFree).toBe(true);
    expect(res.collidingObstacle).toBeUndefined();
  });

  it("flags collisions with wall, ceiling, and keepout obstacles with the obstacle label", () => {
    const fk = computeForwardKinematics(ur5e, [0, -0.5, 0.9, -0.4, 0.5, 0], DEFAULT_MOUNT);
    const tcp = fk.tcpPosition;
    // Choose a midpoint along the arm chain to place obstacles right on the arm
    const midLinkPos = fk.chainPositions[Math.floor(fk.chainPositions.length / 2)];

    const wall: ObstacleBox = {
      id: "wall-1",
      label: "Safety Partition Wall",
      kind: "wall",
      center: [midLinkPos[0], midLinkPos[1], midLinkPos[2]],
      size: [0.06, 0.6, 0.6],
    };
    const wallCheck = checkChainCollisions(fk, [wall]);
    expect(wallCheck.collisionFree).toBe(false);
    expect(wallCheck.collidingObstacle).toBe("Safety Partition Wall");

    const ceiling: ObstacleBox = {
      id: "ceil-1",
      label: "Low Fume Hood Ceiling",
      kind: "ceiling",
      center: [midLinkPos[0], midLinkPos[1], midLinkPos[2]],
      size: [1.0, 1.0, 0.05],
    };
    const ceilCheck = checkChainCollisions(fk, [ceiling]);
    expect(ceilCheck.collisionFree).toBe(false);
    expect(ceilCheck.collidingObstacle).toBe("Low Fume Hood Ceiling");

    const keepout: ObstacleBox = {
      id: "keepout-1",
      label: "Optical Sensor Keep-Out",
      kind: "keepout",
      center: [tcp[0], tcp[1], tcp[2]],
      size: [0.12, 0.12, 0.12],
    };
    const keepoutCheck = checkChainCollisions(fk, [keepout]);
    expect(keepoutCheck.collisionFree).toBe(false);
    expect(keepoutCheck.collidingObstacle).toBe("Optical Sensor Keep-Out");

    // Distant obstacle far away should NOT collide
    const farKeepout: ObstacleBox = {
      id: "far-1",
      label: "Distant Pillar",
      kind: "keepout",
      center: [3.0, 3.0, 3.0],
      size: [0.2, 0.2, 0.2],
    };
    expect(checkChainCollisions(fk, [farKeepout]).collisionFree).toBe(true);
  });

  it("flags distal links colliding into a table surface", () => {
    // Solve IK for a point embedded inside the table at Z = -0.02
    const table: ObstacleBox = {
      id: "worktable",
      label: "Workbench Surface",
      kind: "table",
      center: [0.25, 0, -0.025],
      size: [1.4, 1.2, 0.05],
    };
    const ik = solveInverseKinematics(ur5e, [0.45, 0.0, -0.02], {
      mount: DEFAULT_MOUNT,
      obstacles: [table],
      approach: { mode: "top-down", axis: [0, 0, -1], maxTiltDeg: 35 },
    });
    expect(ik.collisionFree).toBe(false);
    expect(ik.collidingObstacle).toBe("Workbench Surface");
  });
});

describe("Continuous End-Effector Roll Sweep (±270°)", () => {
  it("achieves ≥ ±270° (540°+) continuous roll on 7-DOF KUKA LBR Med 7 when wrist is aligned", () => {
    const kuka = getRobotById("kuka-lbr-med-7")!;
    const qStraight = [0, 0.9, 0, 1.1, 0, 0.0, 0];
    const roll = computeContinuousEeRollSpan(kuka, qStraight, {
      mount: DEFAULT_MOUNT,
      obstacles: [],
      maxTotalSpanDeg: 720,
    });
    expect(roll.achievableRollDeg).toBeGreaterThanOrEqual(270);
    expect(roll.totalSpanDeg).toBeGreaterThanOrEqual(540);
  });

  it("returns 0° independent tool roll for 4-DOF OpenManipulator-X", () => {
    const omx = getRobotById("openmanipulator-x")!;
    const roll = computeContinuousEeRollSpan(omx, omx.homeAngles, {
      mount: DEFAULT_MOUNT,
      obstacles: [],
    });
    expect(roll.achievableRollDeg).toBe(0);
    expect(roll.totalSpanDeg).toBe(0);
  });

  it("filters useful workspace volume and reports rollPassPct when requiredEeRollDeg = 270", () => {
    const kuka = getRobotById("kuka-lbr-med-7")!;
    const taskRoll = {
      ...DEFAULT_TASK,
      approach: { mode: "any" as const, axis: [0, 0, -1] as Vec3, maxTiltDeg: 35 },
      obstacles: [],
      payloadKg: 1.5,
      requiredEeRollDeg: 270,
    };
    const res = analyzeWorkspace(kuka, DEFAULT_MOUNT, taskRoll, { sampleCount: 300 });
    expect(res.metrics.maxAchievableRollDeg).toBeGreaterThanOrEqual(270);
    expect(res.metrics.rollPassPct).toBeGreaterThan(0);
    expect(res.metrics.rollPassPct).toBeLessThan(100);
    expect(res.metrics.usefulVolumeLiters).toBeGreaterThan(0);
    expect(res.metrics.usefulVolumeLiters).toBeLessThan(res.metrics.totalReachableVolumeLiters);
  });

  it("solves useful workspace bubbles across 0-100% reachability thresholds with monotonic volume", () => {
    const kuka = getRobotById("kuka-lbr-med-7")!;
    const task = {
      ...DEFAULT_TASK,
      approach: { mode: "any" as const, axis: [0, 0, -1] as Vec3, maxTiltDeg: 35 },
      obstacles: [],
      payloadKg: 1.5,
      requiredEeRollDeg: 0,
    };
    const res = analyzeWorkspace(kuka, DEFAULT_MOUNT, task, { sampleCount: 600 });
    const v0 = solveUsefulWorkspaceVolume(res.samples, kuka, DEFAULT_MOUNT, 0, "organic");
    const v50 = solveUsefulWorkspaceVolume(res.samples, kuka, DEFAULT_MOUNT, 50, "organic");
    const v80 = solveUsefulWorkspaceVolume(res.samples, kuka, DEFAULT_MOUNT, 80, "organic");
    const v100 = solveUsefulWorkspaceVolume(res.samples, kuka, DEFAULT_MOUNT, 100, "organic");

    expect(v0.active.volumeLiters).toBeGreaterThanOrEqual(v50.active.volumeLiters);
    expect(v50.active.volumeLiters).toBeGreaterThanOrEqual(v80.active.volumeLiters);
    expect(v80.active.volumeLiters).toBeGreaterThanOrEqual(v100.active.volumeLiters);
    expect(v80.shapes.sphere.volumeLiters).toBeGreaterThan(0);
    expect(v80.shapes.ellipsoid.volumeLiters).toBeGreaterThan(0);
    expect(v80.shapes.cylinder.volumeLiters).toBeGreaterThan(0);
    expect(v80.shapes.cuboid.volumeLiters).toBeGreaterThan(0);

    const iso50 = buildFreeformIsoSurface(res.samples, 50);
    const iso80 = buildFreeformIsoSurface(res.samples, 80);
    expect(iso50.indices.length).toBeGreaterThan(0);
    expect(iso50.positions.length).toBeGreaterThan(0);
    expect(iso50.volumeLiters).toBeGreaterThanOrEqual(iso80.volumeLiters);
  });
});

describe("Linear & Angular Velocity Bounds and Single-Branch Continuous Workspace", () => {
  it("computes realistic positive linear (m/s) and angular (deg/s) TCP speed bounds and flags violations", () => {
    const kuka = getRobotById("kuka-lbr-med-7")!;
    const fk = computeForwardKinematics(kuka, [0, 0.55, 0, -1.15, 0, 0.9, 0], DEFAULT_MOUNT);

    const lowReq = computeVelocityCapabilities(kuka, fk, 0.15, 30);
    expect(lowReq.maxLinearSpeedMs).toBeGreaterThan(0.15);
    expect(lowReq.maxAngularSpeedDegS).toBeGreaterThan(30);
    expect(lowReq.maxAxialSpinDegS).toBeGreaterThan(30);
    expect(lowReq.feasible).toBe(true);

    const excessiveLinear = computeVelocityCapabilities(kuka, fk, 8.0, 0);
    expect(excessiveLinear.feasible).toBe(false);
    expect(excessiveLinear.linearRatio).toBeGreaterThan(1.0);

    const excessiveAngular = computeVelocityCapabilities(kuka, fk, 0, 900);
    expect(excessiveAngular.feasible).toBe(false);
    expect(excessiveAngular.angularRatio).toBeGreaterThan(1.0);
  });

  it("solves a single-branch aspect-connected continuous workspace that shrinks under high linear & rotational speed limits", () => {
    const kuka = getRobotById("kuka-lbr-med-7")!;
    const moderate = analyzeWorkspace(
      kuka,
      DEFAULT_MOUNT,
      {
        ...DEFAULT_TASK,
        approach: { mode: "any", axis: [0, 0, -1], maxTiltDeg: 35 },
        obstacles: [],
        payloadKg: 1.5,
        enforceSingleBranch: true,
        maxCartesianSpeedMs: 0.25,
        maxAngularSpeedDegS: 60,
      },
      { sampleCount: 600 }
    );

    const extreme = analyzeWorkspace(
      kuka,
      DEFAULT_MOUNT,
      {
        ...DEFAULT_TASK,
        approach: { mode: "any", axis: [0, 0, -1], maxTiltDeg: 35 },
        obstacles: [],
        payloadKg: 1.5,
        enforceSingleBranch: true,
        maxCartesianSpeedMs: 2.5,
        maxAngularSpeedDegS: 360,
      },
      { sampleCount: 600 }
    );

    expect(moderate.metrics.singleBranchContinuous).toBe(true);
    expect(moderate.metrics.usefulVolumeLiters).toBeGreaterThan(0);
    expect(moderate.metrics.meanMaxLinearSpeedMs).toBeGreaterThan(0.1);
    expect(moderate.metrics.meanMaxAngularSpeedDegS).toBeGreaterThan(20);
    expect(extreme.metrics.usefulVolumeLiters).toBeLessThan(moderate.metrics.usefulVolumeLiters);
  });
});

describe("Self-Collision Detection & Avoidance Across All 12 Library Arms", () => {
  it("passes all 12 built-in arms at their neutral homeAngles without false positives", () => {
    for (const robot of getRobotCatalog()) {
      const fk = computeForwardKinematics(robot, robot.homeAngles, DEFAULT_MOUNT);
      const res = checkSelfCollisions(fk);
      expect(res.collisionFree, `${robot.id} home pose flagged: ${res.collidingObstacle}`).toBe(true);
    }
  });

  it("detects self-intersection when an arm folds back into its own base housing", () => {
    const rebot = getRobotById("seeed-rebot-b601")!;
    // Fold Seeed reBot B601 tightly shut (joint3 = 0 collapses forearm through base/shoulder)
    const fkFolded = computeForwardKinematics(rebot, [0, -0.7854, 0, 0, 0.6109, 0], DEFAULT_MOUNT);
    const col = checkSelfCollisions(fkFolded);
    expect(col.collisionFree).toBe(false);
    expect(col.collidingObstacle).toContain("Self-collision");

    // Also verify checkChainCollisions reports self-collision even with zero scene obstacles
    const chainCol = checkChainCollisions(fkFolded, []);
    expect(chainCol.collisionFree).toBe(false);
    expect(chainCol.collidingObstacle).toContain("Self-collision");
  });

  it("steers IK away from self-colliding branches for valid workspace targets", () => {
    const rebot = getRobotById("seeed-rebot-b601")!;
    const ik = solveInverseKinematics(rebot, [0.32, 0.0, 0.25], {
      mount: DEFAULT_MOUNT,
      approach: { mode: "horizontal-x", axis: [1, 0, 0], maxTiltDeg: 35 },
      multiStart: true,
    });
    expect(ik.success).toBe(true);
    expect(ik.collisionFree).toBe(true);
  });
});
