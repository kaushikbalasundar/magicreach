import { describe, expect, it } from "vitest";
import {
  analyzeWorkspace,
  buildExecutiveSummary30s,
  DEFAULT_MOUNT,
  DEFAULT_TASK,
  type ConfigCandidate,
  type WorkspaceAnalysisResult,
} from "../../src/lib/kinematics";
import { getRobotById } from "../../src/lib/robots/catalog";
import { parseTaskDeterministic } from "../../src/lib/assistant/fallback-parser";
import { runTaskAssistant } from "../../src/lib/assistant/llm-client";
import {
  exportReportHtml,
  exportReportJson,
  exportReportMarkdown,
} from "../../src/lib/report/exporter";

const ROBOT_INFO = {
  name: "Universal Robots UR5e",
  maxReachM: 0.85,
  payloadKg: 5.0,
  category: "industrial",
};

describe("Deterministic Task Parser: Units, Presets & Obstacles", () => {
  it("converts mm, cm, m, in length units and g, kg, lbs payload units accurately", () => {
    const mmRes = parseTaskDeterministic(
      "Inspect a 500 x 300 x 150 mm board with a 500g camera",
      DEFAULT_TASK,
      ROBOT_INFO
    );
    expect(mmRes.updatedTask.targetZone.size).toEqual([0.5, 0.3, 0.15]);
    expect(mmRes.updatedTask.payloadKg).toBeCloseTo(0.5, 4);

    const cmRes = parseTaskDeterministic(
      "Sort parts over a 45x35cm area at distance 55cm and height 30cm with 2.4 kg gripper",
      DEFAULT_TASK,
      ROBOT_INFO
    );
    expect(cmRes.updatedTask.targetZone.size[0]).toBeCloseTo(0.45, 4);
    expect(cmRes.updatedTask.targetZone.size[1]).toBeCloseTo(0.35, 4);
    expect(cmRes.updatedTask.targetZone.center[0]).toBeCloseTo(0.55, 4);
    expect(cmRes.updatedTask.targetZone.center[2]).toBeCloseTo(0.3, 4);
    expect(cmRes.updatedTask.payloadKg).toBeCloseTo(2.4, 4);

    const mRes = parseTaskDeterministic(
      "Work envelope 0.8m by 0.6m by 0.25m with 4 lbs tool",
      DEFAULT_TASK,
      ROBOT_INFO
    );
    expect(mRes.updatedTask.targetZone.size).toEqual([0.8, 0.6, 0.25]);
    expect(mRes.updatedTask.payloadKg).toBeCloseTo(4 * 0.453592, 2);

    const inRes = parseTaskDeterministic(
      "Target zone 20 x 10 in with 1.5 kg payload",
      DEFAULT_TASK,
      ROBOT_INFO
    );
    expect(inRes.updatedTask.targetZone.size[0]).toBeCloseTo(20 * 0.0254, 3);
    expect(inRes.updatedTask.targetZone.size[1]).toBeCloseTo(10 * 0.0254, 3);
  });

  it("applies all five domain presets: surgical, palletizing, shelf/CNC, deep bin, and PCB", () => {
    const surgical = parseTaskDeterministic(
      "Robotic ultrasound probe scanning over patient torso",
      DEFAULT_TASK,
      { name: "KUKA LBR Med 7", maxReachM: 0.8, payloadKg: 7, category: "medical" }
    );
    expect(surgical.updatedTask.targetZone.label).toMatch(/clinical/i);
    expect(surgical.updatedTask.minManipulability).toBeGreaterThanOrEqual(0.2);
    expect(surgical.updatedTask.torqueSafetyFactor).toBeCloseTo(1.4, 4);
    expect(surgical.updatedTask.approach.mode).toBe("top-down");

    const pallet = parseTaskDeterministic(
      "Warehouse carton palletizing stack",
      DEFAULT_TASK,
      ROBOT_INFO
    );
    expect(pallet.updatedTask.targetZone.label).toMatch(/palletizing/i);
    expect(pallet.updatedTask.approach.mode).toBe("top-down");
    expect(pallet.updatedTask.approach.maxTiltDeg).toBe(20);

    const cnc = parseTaskDeterministic(
      "CNC machine tending into a front rack",
      DEFAULT_TASK,
      ROBOT_INFO
    );
    expect(cnc.updatedTask.targetZone.label).toMatch(/shelf|machine/i);
    expect(cnc.updatedTask.approach.mode).toBe("horizontal-x");
    expect(cnc.updatedTask.approach.axis).toEqual([1, 0, 0]);

    const bin = parseTaskDeterministic(
      "Deep bin picking from industrial tote",
      DEFAULT_TASK,
      ROBOT_INFO
    );
    expect(bin.updatedTask.targetZone.label).toMatch(/bin/i);
    expect(bin.updatedTask.approach.mode).toBe("top-down");
    expect(bin.updatedTask.obstacles.some((o) => o.id === "bin-rim")).toBe(true);

    const pcb = parseTaskDeterministic(
      "Precision PCB solder dispensing on bench",
      DEFAULT_TASK,
      ROBOT_INFO
    );
    expect(pcb.updatedTask.targetZone.shape).toBe("surface");
    expect(pcb.updatedTask.approach.maxTiltDeg).toBe(18);
  });

  it("handles explicit obstacle additions and removals cleanly", () => {
    const added = parseTaskDeterministic(
      "Add a rear wall behind the robot, a side partition guard, and a fume hood overhead",
      DEFAULT_TASK,
      ROBOT_INFO
    );
    const ids = added.updatedTask.obstacles.map((o) => o.id);
    expect(ids).toContain("rear-wall");
    expect(ids).toContain("side-partition");
    expect(ids).toContain("overhead-hood");

    const cleared = parseTaskDeterministic(
      "Remove obstacles and run in open air",
      added.updatedTask,
      ROBOT_INFO
    );
    expect(cleared.updatedTask.obstacles).toEqual([]);

    const openTable = parseTaskDeterministic(
      "Reset to open table workbench only",
      added.updatedTask,
      ROBOT_INFO
    );
    expect(openTable.updatedTask.obstacles.length).toBe(1);
    expect(openTable.updatedTask.obstacles[0].kind).toBe("table");
  });
});

describe("Clarifying Questions & Assistant Welcome-Message Isolation", () => {
  it("generates clarifying questions for missing fields and suppresses them once answered", () => {
    const initial = parseTaskDeterministic(
      "Help me pick parts from a tray",
      DEFAULT_TASK,
      ROBOT_INFO
    );
    const fields = initial.clarifyingQuestions.map((q) => q.field);
    expect(fields).toContain("approach");
    expect(fields).toContain("payload");
    expect(fields).toContain("obstacles");

    const fullySpecified = parseTaskDeterministic(
      "Pick from a 40x30x15 cm tray with top-down ±20 degrees approach, 1.5 kg payload, and a rear wall",
      DEFAULT_TASK,
      ROBOT_INFO
    );
    expect(fullySpecified.clarifyingQuestions).toEqual([]);
  });

  it("ignores assistant welcome messages in runTaskAssistant so first-turn clarifying questions still trigger", async () => {
    const ur5e = getRobotById("ur5e")!;
    const welcomeContainingKeywords =
      "Welcome to MagicReach! Describe your task (e.g. 40x30 cm tray, 2 kg payload, top-down approach, or rear wall obstacles) and I'll analyze workspace reachability.";

    const firstTurn = await runTaskAssistant({
      message: "I want to pick and sort objects on a desk",
      history: [{ role: "assistant", content: welcomeContainingKeywords }],
      currentTask: DEFAULT_TASK,
      robotSummary: {
        id: ur5e.id,
        name: ur5e.name,
        category: ur5e.category,
        dof: ur5e.dof,
        maxReachM: ur5e.maxReachM,
        payloadKg: ur5e.payloadKg,
      },
      llmConfig: { provider: "local" },
    });

    expect(firstTurn.mode).toBe("deterministic");
    expect(firstTurn.clarifyingQuestions.length).toBeGreaterThanOrEqual(2);
    const firstFields = firstTurn.clarifyingQuestions.map((q) => q.field);
    expect(firstFields).toContain("payload");
    expect(firstFields).toContain("approach");

    // Now simulate a second turn where the USER actually answered payload & approach in prior history
    const secondTurn = await runTaskAssistant({
      message: "Include a rear wall behind the robot",
      history: [
        { role: "assistant", content: welcomeContainingKeywords },
        { role: "user", content: "Pick over a 40x30 cm tray with 1.5 kg payload and top-down approach" },
        { role: "assistant", content: "Got it, what about obstacles?" },
      ],
      currentTask: firstTurn.updatedTask,
      robotSummary: {
        id: ur5e.id,
        name: ur5e.name,
        category: ur5e.category,
        dof: ur5e.dof,
        maxReachM: ur5e.maxReachM,
        payloadKg: ur5e.payloadKg,
      },
      llmConfig: { provider: "local" },
    });

    const secondFields = secondTurn.clarifyingQuestions.map((q) => q.field);
    expect(secondFields).not.toContain("payload");
    expect(secondFields).not.toContain("approach");
    expect(secondFields).not.toContain("obstacles");
    expect(secondFields).not.toContain("dimensions");
  });
});

describe("Executive Summary 30s Decision Boundaries & Health Checks", () => {
  const ur5e = getRobotById("ur5e")!;
  const baseAnalysis = analyzeWorkspace(ur5e, DEFAULT_MOUNT, DEFAULT_TASK, {
    sampleCount: 100,
    targetGridDims: [2, 2, 2],
  });

  function makeAnalysis(
    overrides: Partial<WorkspaceAnalysisResult["metrics"]>,
    gridOverride?: WorkspaceAnalysisResult["targetGrid"]
  ): WorkspaceAnalysisResult {
    return {
      ...baseAnalysis,
      targetGrid: gridOverride ?? baseAnalysis.targetGrid,
      metrics: {
        ...baseAnalysis.metrics,
        ...overrides,
      },
    };
  }

  function makeCandidate(overrides: Partial<ConfigCandidate>): ConfigCandidate {
    return {
      id: "cand-1",
      title: "Overhead / Ceiling Inverted Mount",
      subtitle: "Inverted gantry",
      rationale: "Better clearance",
      robotId: ur5e.id,
      robotName: ur5e.name,
      category: ur5e.category,
      mount: { ...DEFAULT_MOUNT, type: "ceiling", label: "Overhead Inverted" },
      score: 92,
      targetCoveragePct: 95,
      deltaCoveragePct: 25,
      meanManipulabilityNorm: 0.65,
      meanIsotropy: 0.55,
      maxTorqueUtilizationPct: 45,
      usefulVolumeLiters: 400,
      isCurrentArm: true,
      verdict: "optimal",
      bottlenecks: [],
      ...overrides,
    };
  }

  it("maps optimal -> GO, viable -> CONDITIONAL, and marginal/infeasible -> NO-GO", () => {
    const go = buildExecutiveSummary30s(
      ur5e,
      makeAnalysis({
        verdict: "optimal",
        targetCoveragePct: 92,
        meanManipulabilityNorm: 0.45,
        maxTorqueUtilizationPct: 55,
      })
    );
    expect(go.decision).toBe("GO");
    expect(go.checks.length).toBe(4);
    expect(go.checks[0].status).toBe("pass");
    expect(go.checks[1].status).toBe("pass");
    expect(go.checks[2].status).toBe("pass");
    expect(go.topAction).toMatch(/proceed with current mount/i);

    const cond = buildExecutiveSummary30s(
      ur5e,
      makeAnalysis({
        verdict: "viable",
        targetCoveragePct: 72,
        meanManipulabilityNorm: 0.2,
        maxTorqueUtilizationPct: 90,
      }),
      [makeCandidate({ targetCoveragePct: 94, deltaCoveragePct: 22, isCurrentArm: true })]
    );
    expect(cond.decision).toBe("CONDITIONAL");
    expect(cond.checks[0].status).toBe("warn");
    expect(cond.checks[1].status).toBe("warn");
    expect(cond.checks[2].status).toBe("warn");
    expect(cond.potentialGainPct).toBe(22);
    expect(cond.topAction).toContain("Overhead / Ceiling Inverted Mount");
    expect(cond.topAction).toContain("+22%");

    const noGoMarginal = buildExecutiveSummary30s(
      ur5e,
      makeAnalysis({
        verdict: "marginal",
        targetCoveragePct: 40,
        meanManipulabilityNorm: 0.1,
        maxTorqueUtilizationPct: 135,
      })
    );
    expect(noGoMarginal.decision).toBe("NO-GO");
    expect(noGoMarginal.checks[0].status).toBe("fail");
    expect(noGoMarginal.checks[1].status).toBe("fail");
    expect(noGoMarginal.checks[2].status).toBe("fail");

    const noGoInfeasible = buildExecutiveSummary30s(
      ur5e,
      makeAnalysis({
        verdict: "infeasible",
        targetCoveragePct: 10,
      }),
      [
        makeCandidate({
          robotId: "ur10e",
          robotName: "Universal Robots UR10e",
          isCurrentArm: false,
          targetCoveragePct: 95,
          deltaCoveragePct: 85,
        }),
      ]
    );
    expect(noGoInfeasible.decision).toBe("NO-GO");
    expect(noGoInfeasible.topAction).toContain("Universal Robots UR10e");
    expect(noGoInfeasible.potentialGainPct).toBe(85);
    expect(noGoInfeasible.plainTextBrief).toContain("[NO-GO]");
    expect(noGoInfeasible.plainTextBrief).toContain("Action:");
    expect(noGoInfeasible.plainTextBrief).toContain("Checks:");
  });
});

describe("Report Exporters: XSS HTML Escaping, Valid JSON & Markdown Tables", () => {
  it("escapes <script> and HTML special characters in HTML export, and produces valid JSON & Markdown", () => {
    const ur5e = getRobotById("ur5e")!;
    const xssPayload = `<script>alert("xss")</script> & <img src=x onerror=alert(1)>`;

    const taintedRobot = {
      ...ur5e,
      name: `Arm ${xssPayload}`,
    };
    const taintedTask = {
      ...DEFAULT_TASK,
      summary: `Task ${xssPayload}`,
    };
    const analysis = analyzeWorkspace(taintedRobot, DEFAULT_MOUNT, taintedTask, {
      sampleCount: 80,
      targetGridDims: [2, 2, 2],
    });
    analysis.metrics.bottlenecks = [`Blocked by ${xssPayload}`];

    const candidates: ConfigCandidate[] = [
      {
        id: "xss-cand",
        title: `Mount ${xssPayload}`,
        subtitle: `Sub ${xssPayload}`,
        rationale: "test",
        robotId: taintedRobot.id,
        robotName: taintedRobot.name,
        category: "industrial",
        mount: DEFAULT_MOUNT,
        score: 88,
        targetCoveragePct: 90,
        deltaCoveragePct: 10,
        meanManipulabilityNorm: 0.5,
        meanIsotropy: 0.5,
        maxTorqueUtilizationPct: 40,
        usefulVolumeLiters: 200,
        isCurrentArm: true,
        verdict: "optimal",
        bottlenecks: [],
      },
    ];

    // 1. HTML export must NEVER contain unescaped <script> or <img tags
    const html = exportReportHtml(taintedRobot, analysis, candidates);
    expect(html).not.toContain("<script>");
    expect(html).not.toContain("<img src=x");
    expect(html).toContain("&lt;script&gt;alert(&quot;xss&quot;)&lt;/script&gt;");
    expect(html).toContain("&amp;");

    // 2. JSON export parses cleanly and preserves structure
    const jsonStr = exportReportJson(taintedRobot, analysis, candidates);
    const parsed = JSON.parse(jsonStr);
    expect(parsed.generator).toContain("MagicReach");
    expect(parsed.robot.id).toBe(ur5e.id);
    expect(parsed.summary30s.checks.length).toBe(4);
    expect(parsed.envisionedConfigurations.length).toBe(1);

    // 3. Markdown export contains all key sections and tables
    const md = exportReportMarkdown(taintedRobot, analysis, candidates);
    expect(md).toContain("## Decision Brief");
    expect(md).toContain("| Check | Value | Status | Detail |");
    expect(md).toContain("## 2. Kinematic Performance KPIs");
    expect(md).toContain("## 4. Joint Utilization & Static Torque Breakdown");
    expect(md).toContain("## 5. Envisioned Configurations & Alternative Arms");
    expect(md).toContain("shoulder_pan_joint");
  });
});
