import type {
  ConfigCandidate,
  RobotModel,
  WorkspaceAnalysisResult,
} from "./types";

export type CheckStatus = "pass" | "warn" | "fail";

export interface GlanceCheck {
  label: string;
  value: string;
  status: CheckStatus;
  detail: string;
}

export interface ExecutiveSummary30s {
  /** Plain-English 1-line verdict headline readable in 3 seconds. */
  headline: string;
  /** Go / Conditional / No-Go decision badge. */
  decision: "GO" | "CONDITIONAL" | "NO-GO";
  /** 1-sentence plain-English explanation of what passed or failed and why. */
  diagnosis: string;
  /** Single highest-leverage next action (concrete mount/arm recommendation). */
  topAction: string;
  /** Expected coverage gain if topAction is applied (percentage points, >= 0). */
  potentialGainPct: number;
  /** 4 scannable health checks (Coverage, Dexterity, Torque, Clearance). */
  checks: GlanceCheck[];
  /** Compact 5-line plain-text brief suitable for terminal or agent logs. */
  plainTextBrief: string;
}

/**
 * Generates a concise Decision Brief from any workspace analysis + envisioned candidates.
 * Designed so an engineer or AI agent understands Go/No-Go, root cause, and #1 fix immediately.
 */
export function buildExecutiveSummary30s(
  robot: RobotModel,
  analysis: WorkspaceAnalysisResult,
  candidates: ConfigCandidate[] = []
): ExecutiveSummary30s {
  const m = analysis.metrics;
  const bestSameArm = candidates.find((c) => c.isCurrentArm);
  const bestOverall = candidates[0];

  const decision: ExecutiveSummary30s["decision"] =
    m.verdict === "optimal"
      ? "GO"
      : m.verdict === "viable"
      ? "CONDITIONAL"
      : "NO-GO";

  const headline =
    decision === "GO"
      ? `Ready to deploy: ${robot.name} covers ${m.targetCoveragePct}% of your task cleanly.`
      : decision === "CONDITIONAL"
      ? `Partially viable: ${robot.name} covers ${m.targetCoveragePct}% — a mount adjustment can optimize it.`
      : `Current setup blocked: ${robot.name} covers only ${m.targetCoveragePct}% under your constraints.`;

  // Root-cause diagnosis in 1 crisp sentence
  const primaryBottleneck = m.bottlenecks[0] || "Constraints evaluated across target grid.";
  const reqRoll = analysis.task.requiredEeRollDeg ?? 0;
  const rollClause = reqRoll > 0 ? `, continuous tool-Z rotation Δθz = ±${reqRoll}° about ẑ_TCP` : "";
  const diagnosis =
    decision === "GO"
      ? `All SE(3) task constraints (reach, approach cone ∠(ẑ_TCP, â_d) ≤ ${analysis.task.approach.maxTiltDeg}°${rollClause}, ${analysis.task.payloadKg} kg static gravity torque, and obstacle clearance) are satisfied with ${(m.meanManipulabilityNorm * 100).toFixed(0)}% normalized Yoshikawa manipulability.`
      : primaryBottleneck;

  // Single highest-leverage recommendation
  let topAction =
    "Proceed with current mount configuration — export the report or URDF to move into trajectory planning.";
  let potentialGainPct = 0;

  if (bestSameArm && bestSameArm.deltaCoveragePct >= 5) {
    potentialGainPct = Number(bestSameArm.deltaCoveragePct.toFixed(1));
    topAction = `Switch ${robot.name} to "${bestSameArm.title}" to lift coverage from ${m.targetCoveragePct}% → ${bestSameArm.targetCoveragePct}% (+${potentialGainPct}%).`;
    if (
      bestOverall &&
      !bestOverall.isCurrentArm &&
      bestOverall.targetCoveragePct - bestSameArm.targetCoveragePct >= 12
    ) {
      topAction += ` Or upgrade to ${bestOverall.robotName} (${bestOverall.mount.label}) for ${bestOverall.targetCoveragePct}% coverage.`;
    }
  } else if (bestOverall && !bestOverall.isCurrentArm && bestOverall.deltaCoveragePct >= 8) {
    potentialGainPct = Number(bestOverall.deltaCoveragePct.toFixed(1));
    topAction = `Switch to ${bestOverall.robotName} with "${bestOverall.mount.label}" to jump coverage from ${m.targetCoveragePct}% → ${bestOverall.targetCoveragePct}% (+${potentialGainPct}%).`;
  } else if (decision !== "GO") {
    topAction =
      "Move the target zone closer to ~55% of arm reach, relax the approach tilt cone, or elevate the robot base on a pedestal.";
  }

  // 4-Glance Health Checks
  const covStatus: CheckStatus =
    m.targetCoveragePct >= 88 ? "pass" : m.targetCoveragePct >= 65 ? "warn" : "fail";
  const dexPct = Math.round(m.meanManipulabilityNorm * 100);
  const dexStatus: CheckStatus = dexPct >= 30 ? "pass" : dexPct >= 15 ? "warn" : "fail";
  const torqueStatus: CheckStatus =
    m.maxTorqueUtilizationPct <= 80
      ? "pass"
      : m.maxTorqueUtilizationPct <= 100
      ? "warn"
      : "fail";

  const targetColFree = analysis.targetGrid.filter((g) => g.reachable && g.collisionFree).length;
  const targetReachable = Math.max(1, analysis.targetGrid.filter((g) => g.reachable).length);
  const colClearPct = Math.round((targetColFree / targetReachable) * 100);
  const colStatus: CheckStatus = colClearPct >= 95 ? "pass" : colClearPct >= 75 ? "warn" : "fail";

  const checks: GlanceCheck[] = [
    {
      label: "Task Coverage",
      value: `${m.targetCoveragePct}%`,
      status: covStatus,
      detail: `Raw reach ${m.targetReachOnlyPct}% • ${m.usefulVolumeLiters} L useful`,
    },
    {
      label: "Dexterity",
      value: `${dexPct}%`,
      status: dexStatus,
      detail: `Isotropy ${Math.round(m.meanIsotropy * 100)}% (singularity margin)`,
    },
    {
      label: "Torque Safety",
      value: `${m.maxTorqueUtilizationPct}%`,
      status: torqueStatus,
      detail: `Peak load at ${analysis.task.payloadKg} kg payload`,
    },
    {
      label: "Obstacle Clearance",
      value: `${colClearPct}%`,
      status: colStatus,
      detail: `${analysis.task.obstacles.length} scene keep-out${analysis.task.obstacles.length === 1 ? "" : "s"}`,
    },
  ];

  if (reqRoll > 0) {
    const rollGridPass = analysis.targetGrid.filter((g) => g.reachable && g.meetsRoll).length;
    const rollPct = Math.round((rollGridPass / targetReachable) * 100);
    const rollStatus: CheckStatus =
      rollPct >= 88 ? "pass" : rollPct >= 50 ? "warn" : "fail";
    checks.push({
      label: `Tool-Z Rz (±${reqRoll}°)`,
      value: `${rollPct}%`,
      status: rollStatus,
      detail: `Mean Δθz ±${m.meanAchievableRollDeg.toFixed(0)}° (peak ±${m.maxAchievableRollDeg.toFixed(0)}° about ẑ_TCP)`,
    });
  }

  const reqLin = analysis.task.maxCartesianSpeedMs ?? 0;
  const reqAng = analysis.task.maxAngularSpeedDegS ?? 0;
  if (reqLin > 0 || reqAng > 0 || analysis.task.enforceSingleBranch) {
    const velStatus: CheckStatus =
      m.velocityFeasiblePct >= 85 ? "pass" : m.velocityFeasiblePct >= 50 ? "warn" : "fail";
    checks.push({
      label: analysis.task.enforceSingleBranch ? "1-Branch Velocity" : "TCP Velocity",
      value: `${m.velocityFeasiblePct}%`,
      status: velStatus,
      detail: `Mean v_max ${m.meanMaxLinearSpeedMs.toFixed(2)} m/s · ω_max ${m.meanMaxAngularSpeedDegS.toFixed(0)}°/s`,
    });
  }

  const icon = (s: CheckStatus) => (s === "pass" ? "PASS" : s === "warn" ? "WARN" : "FAIL");
  const plainTextBrief = [
    `[${decision}] ${headline}`,
    `Why:    ${diagnosis}`,
    `Action: ${topAction}`,
    `Checks: ${checks.map((c) => `${c.label}=${c.value} (${icon(c.status)})`).join(" | ")}`,
  ].join("\n");

  return {
    headline,
    decision,
    diagnosis,
    topAction,
    potentialGainPct,
    checks,
    plainTextBrief,
  };
}
