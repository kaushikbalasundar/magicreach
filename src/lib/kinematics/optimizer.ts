import type {
  ConfigCandidate,
  MountConfig,
  RobotModel,
  TaskConstraintSpec,
} from "./types";
import { analyzeWorkspace } from "./workspace";
import { DEG2RAD } from "./math";

function scoreCandidate(
  targetCoveragePct: number,
  meanManipNorm: number,
  meanIsotropy: number,
  maxTorquePct: number
): number {
  const torquePenalty = maxTorquePct > 100 ? Math.min(30, (maxTorquePct - 100) * 0.4) : 0;
  const raw =
    targetCoveragePct * 0.68 +
    meanManipNorm * 100 * 0.17 +
    meanIsotropy * 100 * 0.15 -
    torquePenalty;
  return Number(Math.max(0, Math.min(100, raw)).toFixed(1));
}

/**
 * Generates diverse mount + TCP configurations tailored to a robot & task envelope.
 */
export function generateMountProposals(
  robot: RobotModel,
  task: TaskConstraintSpec,
  baseTcpOffset: [number, number, number] = [0, 0, 0.08]
): Array<{ id: string; title: string; subtitle: string; rationale: string; mount: MountConfig }> {
  const tz = task.targetZone;
  const idealRadius = Math.max(0.18, Math.min(robot.maxReachM * 0.56, robot.maxReachM - 0.16));
  const targetTopZ = tz.center[2] + tz.size[2] * 0.5;
  const targetBottomZ = tz.center[2] - tz.size[2] * 0.5;

  // Table surface height if present
  const tableObs = task.obstacles.find((o) => o.kind === "table");
  const tableZ = tableObs ? tableObs.center[2] + tableObs.size[2] * 0.5 : 0;

  const proposals: Array<{
    id: string;
    title: string;
    subtitle: string;
    rationale: string;
    mount: MountConfig;
  }> = [
    {
      id: "tabletop-optimized",
      title: "Optimized Tabletop Placement",
      subtitle: `Base at (${(tz.center[0] - idealRadius).toFixed(2)}m, ${tz.center[1].toFixed(2)}m, ${tableZ.toFixed(2)}m)`,
      rationale:
        "Positions the base at ~56% of maximum reach from the target centroid — the sweet spot for peak Yoshikawa manipulability and minimal shoulder torque.",
      mount: {
        type: "tabletop",
        label: "Optimized Tabletop",
        basePosition: [
          Number((tz.center[0] - idealRadius).toFixed(3)),
          Number(tz.center[1].toFixed(3)),
          Number(tableZ.toFixed(3)),
        ],
        baseRpy: [0, 0, 0],
        tcpOffset: [...baseTcpOffset],
        tcpRpy: [0, 0, 0],
      },
    },
    {
      id: "elevated-pedestal",
      title: "Elevated Pedestal Mount",
      subtitle: `Riser +${Math.max(0.15, Math.min(0.45, tz.center[2] + 0.15 - tableZ)).toFixed(2)}m above workplane`,
      rationale:
        "Elevates the shoulder above table obstacles, expanding collision-free vertical reach and improving top-down approach clearance.",
      mount: {
        type: "pedestal",
        label: "Elevated Pedestal",
        basePosition: [
          Number((tz.center[0] - idealRadius * 0.92).toFixed(3)),
          Number(tz.center[1].toFixed(3)),
          Number((tableZ + Math.max(0.16, Math.min(0.42, tz.center[2] + 0.14 - tableZ))).toFixed(3)),
        ],
        baseRpy: [0, 0, 0],
        tcpOffset: [...baseTcpOffset],
        tcpRpy: [0, 0, 0],
      },
    },
    {
      id: "ceiling-inverted",
      title: "Overhead / Ceiling Inverted Mount",
      subtitle: `Inverted gantry at Z=${(targetTopZ + Math.min(robot.maxReachM * 0.62, 0.72)).toFixed(2)}m`,
      rationale:
        "Suspends the arm upside-down above the target envelope, eliminating table collisions and maximizing uniform top-down dexterity across bins and trays.",
      mount: {
        type: "ceiling",
        label: "Overhead Inverted",
        basePosition: [
          Number((tz.center[0] - Math.min(0.18, idealRadius * 0.35)).toFixed(3)),
          Number(tz.center[1].toFixed(3)),
          Number((targetTopZ + Math.max(0.28, Math.min(robot.maxReachM * 0.62, 0.72))).toFixed(3)),
        ],
        baseRpy: [Math.PI, 0, 0],
        tcpOffset: [...baseTcpOffset],
        tcpRpy: [0, 0, 0],
      },
    },
    {
      id: "tilted-pedestal",
      title: "35° Forward-Tilted Pedestal",
      subtitle: "Angled base aimed into task centroid",
      rationale:
        "Tilts the base cone 35° forward toward the work zone, shifting the singular vertical axis out of the working volume and extending forward reach.",
      mount: {
        type: "tilted",
        label: "35° Tilted Pedestal",
        basePosition: [
          Number((tz.center[0] - idealRadius * 0.95).toFixed(3)),
          Number(tz.center[1].toFixed(3)),
          Number((tableZ + Math.max(0.14, Math.min(0.35, targetBottomZ + 0.16 - tableZ))).toFixed(3)),
        ],
        baseRpy: [0, 35 * DEG2RAD, 0],
        tcpOffset: [...baseTcpOffset],
        tcpRpy: [0, 0, 0],
      },
    },
    {
      id: "wall-side-mount",
      title: "Rear Wall Horizontal Mount",
      subtitle: `Wall bracket at X=${(tz.center[0] - idealRadius * 0.85).toFixed(2)}m, Z=${(tz.center[2] + 0.1).toFixed(2)}m`,
      rationale:
        "Mounts the base horizontally on a rear bulkhead/column, freeing floor/table space and excelling at shelf picking, machine tending, and horizontal insertions.",
      mount: {
        type: "wall",
        label: "Rear Wall Mount",
        basePosition: [
          Number((tz.center[0] - idealRadius * 0.85).toFixed(3)),
          Number(tz.center[1].toFixed(3)),
          Number(Math.max(tableZ + 0.22, tz.center[2] + 0.1).toFixed(3)),
        ],
        baseRpy: [0, 90 * DEG2RAD, 0],
        tcpOffset: [...baseTcpOffset],
        tcpRpy: [0, 0, 0],
      },
    },
    {
      id: "angled-tcp-bracket",
      title: "Extended Reach + 45° Angled Wrist TCP",
      subtitle: "140 mm tool extension with 45° pitch bracket",
      rationale:
        "Adds a lightweight angled end-effector bracket to align the tool axis cleanly with constrained approach vectors without hitting wrist joint stops.",
      mount: {
        type: "pedestal",
        label: "Angled 45° TCP Bracket",
        basePosition: [
          Number((tz.center[0] - idealRadius * 0.98).toFixed(3)),
          Number(tz.center[1].toFixed(3)),
          Number((tableZ + 0.16).toFixed(3)),
        ],
        baseRpy: [0, 0, 0],
        tcpOffset: [0, 0, 0.14],
        tcpRpy: [0, 45 * DEG2RAD, 0],
      },
    },
  ];

  return proposals;
}

export interface EnvisionOptions {
  /** Current baseline mount to compute deltaCoveragePct against. */
  currentMount: MountConfig;
  /** Baseline target coverage % of current config. */
  baselineCoveragePct: number;
  /** Additional library arms to benchmark for cross-arm comparison. */
  libraryArms?: RobotModel[];
  /** Include cross-arm comparison candidates. */
  includeArmComparison?: boolean;
}

/**
 * Envisions and ranks alternative configurations:
 * 1. Different mountings, placements, and TCP toolings for the active arm
 * 2. Best-fit alternative arms across Industrial, Medical, and Hobbyist categories
 */
export function envisionConfigurations(
  robot: RobotModel,
  task: TaskConstraintSpec,
  options: EnvisionOptions
): ConfigCandidate[] {
  const candidates: ConfigCandidate[] = [];

  // 1. Evaluate all mount/tooling proposals for the current robot
  const proposals = generateMountProposals(robot, task, options.currentMount.tcpOffset);

  for (const prop of proposals) {
    const res = analyzeWorkspace(robot, prop.mount, task, {
      fastTargetOnly: true,
      targetGridDims: [3, 3, 3],
      ikIterations: 30,
    });
    const m = res.metrics;
    const score = scoreCandidate(
      m.targetCoveragePct,
      m.meanManipulabilityNorm,
      m.meanIsotropy,
      m.maxTorqueUtilizationPct
    );
    candidates.push({
      id: `${robot.id}::${prop.id}`,
      title: prop.title,
      subtitle: prop.subtitle,
      rationale: prop.rationale,
      robotId: robot.id,
      robotName: robot.name,
      category: robot.category,
      mount: prop.mount,
      score,
      targetCoveragePct: m.targetCoveragePct,
      deltaCoveragePct: Number((m.targetCoveragePct - options.baselineCoveragePct).toFixed(1)),
      meanManipulabilityNorm: m.meanManipulabilityNorm,
      meanIsotropy: m.meanIsotropy,
      maxTorqueUtilizationPct: m.maxTorqueUtilizationPct,
      usefulVolumeLiters: m.usefulVolumeLiters,
      isCurrentArm: true,
      verdict: m.verdict,
      bottlenecks: m.bottlenecks,
    });
  }

  // 2. Cross-arm comparison across library arms
  if (options.includeArmComparison && options.libraryArms && options.libraryArms.length > 0) {
    for (const altArm of options.libraryArms) {
      if (altArm.id === robot.id) continue;
      // Pick the best of 2 fast mounts (optimized tabletop vs overhead inverted) for this arm
      const altProps = generateMountProposals(altArm, task, options.currentMount.tcpOffset);
      const quickSet = [altProps[0], altProps[2], altProps[1]];
      let bestAlt: { prop: (typeof altProps)[number]; res: ReturnType<typeof analyzeWorkspace>; score: number } | null = null;

      for (const p of quickSet) {
        const res = analyzeWorkspace(altArm, p.mount, task, {
          fastTargetOnly: true,
          targetGridDims: [3, 3, 2],
          ikIterations: 26,
        });
        const m = res.metrics;
        const sc = scoreCandidate(
          m.targetCoveragePct,
          m.meanManipulabilityNorm,
          m.meanIsotropy,
          m.maxTorqueUtilizationPct
        );
        if (!bestAlt || sc > bestAlt.score) {
          bestAlt = { prop: p, res, score: sc };
        }
      }

      if (bestAlt) {
        const m = bestAlt.res.metrics;
        candidates.push({
          id: `${altArm.id}::${bestAlt.prop.id}`,
          title: `${altArm.name} (${bestAlt.prop.mount.label})`,
          subtitle: `${altArm.category.toUpperCase()} • ${altArm.dof}-DOF • ${(altArm.maxReachM * 1000).toFixed(0)}mm reach • ${altArm.payloadKg}kg payload`,
          rationale: `Alternative ${altArm.category} arm paired with ${bestAlt.prop.mount.label.toLowerCase()} mounting for this task.`,
          robotId: altArm.id,
          robotName: altArm.name,
          category: altArm.category,
          mount: bestAlt.prop.mount,
          score: bestAlt.score,
          targetCoveragePct: m.targetCoveragePct,
          deltaCoveragePct: Number((m.targetCoveragePct - options.baselineCoveragePct).toFixed(1)),
          meanManipulabilityNorm: m.meanManipulabilityNorm,
          meanIsotropy: m.meanIsotropy,
          maxTorqueUtilizationPct: m.maxTorqueUtilizationPct,
          usefulVolumeLiters: m.usefulVolumeLiters,
          isCurrentArm: false,
          verdict: m.verdict,
          bottlenecks: m.bottlenecks,
        });
      }
    }
  }

  candidates.sort((a, b) => b.score - a.score);
  return candidates;
}
