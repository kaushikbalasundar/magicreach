import { describe, expect, it } from "vitest";
import {
  analyzeWorkspace,
  DEFAULT_MOUNT,
  DEFAULT_TASK,
  envisionConfigurations,
  generateTargetGridPoints,
  isPointInTargetZone,
  type ObstacleBox,
  type TargetZone,
  type TaskConstraintSpec,
} from "../../src/lib/kinematics";
import { getRobotById, getRobotCatalog } from "../../src/lib/robots/catalog";

describe("Workspace Analysis Determinism & Target Shapes", () => {
  it("produces bit-identical WorkspaceMetrics for identical PRNG seeds", () => {
    const ur5e = getRobotById("ur5e")!;
    const opts = { sampleCount: 500, targetGridDims: [3, 3, 2] as [number, number, number], seed: 1337 };

    const runA = analyzeWorkspace(ur5e, DEFAULT_MOUNT, DEFAULT_TASK, opts);
    const runB = analyzeWorkspace(ur5e, DEFAULT_MOUNT, DEFAULT_TASK, opts);

    expect(runA.metrics).toEqual(runB.metrics);
    expect(runA.targetGrid).toEqual(runB.targetGrid);
    expect(runA.samples.length).toBe(500);
    expect(runA.samples[0].position).toEqual(runB.samples[0].position);
    expect(runA.samples[499].position).toEqual(runB.samples[499].position);
  });

  it("generates valid target grids strictly within bounds for box, surface, and cylinder shapes", () => {
    const boxZone: TargetZone = {
      label: "Box",
      shape: "box",
      center: [0.45, 0.1, 0.25],
      size: [0.4, 0.3, 0.2],
    };
    const boxPts = generateTargetGridPoints(boxZone, [4, 3, 2]);
    expect(boxPts.length).toBe(24);
    for (const p of boxPts) {
      expect(isPointInTargetZone(p, boxZone)).toBe(true);
    }

    const surfaceZone: TargetZone = {
      label: "Surface",
      shape: "surface",
      center: [0.4, 0.0, 0.12],
      size: [0.3, 0.25, 0.08],
    };
    const surfPts = generateTargetGridPoints(surfaceZone, [4, 3, 5]);
    // Surface collapses Z to 1 layer at center[2]
    expect(surfPts.length).toBe(12);
    for (const p of surfPts) {
      expect(p[2]).toBeCloseTo(0.12, 9);
      expect(isPointInTargetZone(p, surfaceZone)).toBe(true);
    }

    const cylZone: TargetZone = {
      label: "Cylinder",
      shape: "cylinder",
      center: [0.45, 0.0, 0.2],
      size: [0.4, 0.4, 0.2], // diameter = 0.4 => radius = 0.2
    };
    const cylPts = generateTargetGridPoints(cylZone, [5, 5, 2]);
    // Corners of the 5x5 grid lie at sqrt(0.2^2 + 0.2^2) = 0.283 > 0.2 and must be excluded
    expect(cylPts.length).toBeLessThan(50);
    expect(cylPts.length).toBeGreaterThan(0);
    for (const p of cylPts) {
      const radialDist = Math.hypot(p[0] - cylZone.center[0], p[1] - cylZone.center[1]);
      expect(radialDist).toBeLessThanOrEqual(0.2 + 1e-6);
      expect(Math.abs(p[2] - cylZone.center[2])).toBeLessThanOrEqual(0.1 + 1e-6);
    }
  });
});

describe("Workspace Physics Sensitivity: Obstacles & Payload Overload", () => {
  it("reduces collisionFreePct and targetCoveragePct when a blocking wall is placed in the workcell", () => {
    const ur5e = getRobotById("ur5e")!;
    const cleanTask: TaskConstraintSpec = {
      ...DEFAULT_TASK,
      obstacles: [],
    };
    const blockingWall: ObstacleBox = {
      id: "blocking-wall",
      label: "Mid-Workcell Steel Bulkhead",
      kind: "wall",
      center: [0.25, 0.0, 0.3],
      size: [0.12, 1.4, 0.9],
    };
    const blockedTask: TaskConstraintSpec = {
      ...cleanTask,
      obstacles: [blockingWall],
    };

    const baseline = analyzeWorkspace(ur5e, DEFAULT_MOUNT, cleanTask, {
      sampleCount: 400,
      targetGridDims: [3, 3, 2],
      seed: 99,
    });
    const blocked = analyzeWorkspace(ur5e, DEFAULT_MOUNT, blockedTask, {
      sampleCount: 400,
      targetGridDims: [3, 3, 2],
      seed: 99,
    });

    expect(blocked.metrics.collisionFreePct).toBeLessThan(baseline.metrics.collisionFreePct);
    expect(blocked.metrics.targetCoveragePct).toBeLessThan(baseline.metrics.targetCoveragePct);
    expect(
      blocked.metrics.bottlenecks.some((b) => b.includes("Mid-Workcell Steel Bulkhead"))
    ).toBe(true);
  });

  it("flags torque overload (>100% utilization) and diagnostic bottleneck when overloading lerobot-so101 with 25 kg", () => {
    const so101 = getRobotById("lerobot-so101")!;
    const overloadedTask: TaskConstraintSpec = {
      ...DEFAULT_TASK,
      targetZone: {
        label: "Desktop Zone",
        shape: "box",
        center: [0.24, 0.0, 0.14],
        size: [0.14, 0.14, 0.08],
      },
      approach: { mode: "any", axis: [0, 0, -1], maxTiltDeg: 180 },
      obstacles: [],
      payloadKg: 25.0,
    };

    const res = analyzeWorkspace(so101, DEFAULT_MOUNT, overloadedTask, {
      sampleCount: 300,
      targetGridDims: [3, 3, 2],
      seed: 7,
    });

    expect(res.metrics.maxTorqueUtilizationPct).toBeGreaterThan(100);
    expect(res.metrics.torqueFeasiblePct).toBeLessThan(20);
    expect(res.metrics.bottlenecks.some((b) => /torque/i.test(b))).toBe(true);
  });
});

describe("Configuration Optimizer (envisionConfigurations)", () => {
  it("returns sorted candidates with current-arm mounts, cross-arm benchmarks, and exact deltaCoveragePct", () => {
    const rebot = getRobotById("seeed-rebot-b601")!;
    const task: TaskConstraintSpec = {
      ...DEFAULT_TASK,
      targetZone: {
        label: "Worktray",
        shape: "box",
        center: [0.38, 0.0, 0.16],
        size: [0.3, 0.24, 0.12],
      },
      payloadKg: 1.0,
    };

    const baseline = analyzeWorkspace(rebot, DEFAULT_MOUNT, task, {
      fastTargetOnly: true,
      targetGridDims: [3, 3, 2],
    });
    const baselineCov = baseline.metrics.targetCoveragePct;

    const librarySubset = [
      rebot,
      getRobotById("ur5e")!,
      getRobotById("kuka-lbr-med-7")!,
      getRobotById("lerobot-so101")!,
    ];

    const candidates = envisionConfigurations(rebot, task, {
      currentMount: DEFAULT_MOUNT,
      baselineCoveragePct: baselineCov,
      libraryArms: librarySubset,
      includeArmComparison: true,
    });

    // 6 mount proposals for current arm + 3 alternative arms = 9 candidates
    expect(candidates.length).toBe(9);
    expect(candidates.filter((c) => c.isCurrentArm).length).toBe(6);
    expect(candidates.filter((c) => !c.isCurrentArm).length).toBe(3);

    // Strictly sorted descending by composite score
    for (let i = 0; i < candidates.length - 1; i++) {
      expect(candidates[i].score).toBeGreaterThanOrEqual(candidates[i + 1].score);
    }

    // Verify deltaCoveragePct arithmetic and score bounds
    for (const c of candidates) {
      expect(c.score).toBeGreaterThanOrEqual(0);
      expect(c.score).toBeLessThanOrEqual(100);
      expect(c.deltaCoveragePct).toBeCloseTo(
        Number((c.targetCoveragePct - baselineCov).toFixed(1)),
        5
      );
    }

    // Also verify includeArmComparison: false excludes cross-arm candidates
    const sameArmOnly = envisionConfigurations(rebot, task, {
      currentMount: DEFAULT_MOUNT,
      baselineCoveragePct: baselineCov,
      libraryArms: getRobotCatalog(),
      includeArmComparison: false,
    });
    expect(sameArmOnly.length).toBe(6);
    expect(sameArmOnly.every((c) => c.isCurrentArm)).toBe(true);
  });
});
