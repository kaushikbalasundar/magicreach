import { describe, expect, it } from "vitest";
import JSZip from "jszip";
import {
  analyzeWorkspace,
  buildExecutiveSummary30s,
  computeForwardKinematics,
  computeManipulabilityEllipsoid,
  computeStaticTorques,
  DEFAULT_MOUNT,
  DEFAULT_TASK,
  envisionConfigurations,
  parseUrdf,
  parseUrdfFromZip,
  solveInverseKinematics,
} from "../src/lib/kinematics";
import { getRobotById, getRobotCatalog } from "../src/lib/robots/catalog";
import { parseTaskDeterministic } from "../src/lib/assistant/fallback-parser";
import {
  exportReportHtml,
  exportReportJson,
  exportReportMarkdown,
} from "../src/lib/report/exporter";

describe("MagicReach Robot Catalog & URDF Engine", () => {
  it("loads all 12 curated arms across industrial, medical, and hobbyist categories", () => {
    const catalog = getRobotCatalog();
    expect(catalog.length).toBe(12);
    expect(catalog.filter((r) => r.category === "industrial").length).toBe(5);
    expect(catalog.filter((r) => r.category === "medical").length).toBe(2);
    expect(catalog.filter((r) => r.category === "hobbyist").length).toBe(5);

    // Check key user-requested arms exist
    expect(getRobotById("seeed-rebot-b601")?.dof).toBe(6);
    expect(getRobotById("lerobot-so101")?.dof).toBe(5);
    expect(getRobotById("kuka-lbr-med-7")?.dof).toBe(7);
    expect(getRobotById("kuka-lbr-med-14")?.dof).toBe(7);
    expect(getRobotById("ur5e")?.dof).toBe(6);
  });

  it("parses custom URDF XML and ZIP bundles with mesh files", async () => {
    const customXml = `<?xml version="1.0"?>
    <robot name="test_3dof_arm">
      <link name="base_link"/>
      <joint name="j1" type="revolute">
        <parent link="base_link"/><child link="l1"/>
        <origin xyz="0 0 0.1" rpy="0 0 0"/><axis xyz="0 0 1"/>
        <limit lower="-3.14" upper="3.14" effort="20" velocity="2"/>
      </joint>
      <link name="l1"><inertial><mass value="1.0"/></inertial></link>
      <joint name="j2" type="revolute">
        <parent link="l1"/><child link="l2"/>
        <origin xyz="0 0 0.25" rpy="0 0 0"/><axis xyz="0 1 0"/>
        <limit lower="-1.57" upper="1.57" effort="20" velocity="2"/>
      </joint>
      <link name="l2">
        <visual><geometry><mesh filename="package://demo/meshes/arm.stl"/></geometry></visual>
        <inertial><mass value="0.8"/></inertial>
      </link>
      <joint name="j3" type="revolute">
        <parent link="l2"/><child link="tip"/>
        <origin xyz="0.25 0 0" rpy="0 0 0"/><axis xyz="0 1 0"/>
        <limit lower="-2.0" upper="2.0" effort="15" velocity="2"/>
      </joint>
      <link name="tip"/>
    </robot>`;

    const parsed = parseUrdf(customXml);
    expect(parsed.dof).toBe(3);
    expect(parsed.baseLink).toBe("base_link");
    expect(parsed.tipLink).toBe("tip");

    const zip = new JSZip();
    zip.file("robot/custom.urdf", customXml);
    zip.file("robot/meshes/arm.stl", new Uint8Array([1, 2, 3, 4]));
    const zipBuf = await zip.generateAsync({ type: "uint8array" });
    const zipModel = await parseUrdfFromZip(zipBuf, "custom.zip");
    expect(zipModel.dof).toBe(3);
    expect(zipModel.meshBuffers?.["arm.stl"]?.length).toBe(4);
  });
});

describe("Forward Kinematics, Inverse Kinematics, Manipulability & Torque", () => {
  it("solves IK accurately for UR5e and KUKA LBR Med 7 and computes manipulability & static torque", () => {
    const ur5e = getRobotById("ur5e")!;
    const target: [number, number, number] = [0.45, 0.1, 0.25];
    const ik = solveInverseKinematics(ur5e, target, {
      mount: DEFAULT_MOUNT,
      approach: { mode: "top-down", axis: [0, 0, -1], maxTiltDeg: 30 },
      payloadKg: 2.0,
      multiStart: true,
    });

    expect(ik.success).toBe(true);
    expect(ik.positionErrorM).toBeLessThan(0.015);
    expect(ik.orientationErrorDeg).toBeLessThan(32);
    expect(ik.ellipsoid.yoshikawa).toBeGreaterThan(0);
    expect(ik.ellipsoid.isotropy).toBeGreaterThan(0);
    expect(ik.maxTorqueRatio).toBeGreaterThan(0);
    expect(ik.maxTorqueRatio).toBeLessThan(1.0);

    // KUKA LBR Med 7 (7-DOF redundant medical arm)
    const lbr7 = getRobotById("kuka-lbr-med-7")!;
    const fk = computeForwardKinematics(lbr7, lbr7.homeAngles, DEFAULT_MOUNT);
    const ell = computeManipulabilityEllipsoid(fk);
    const tau = computeStaticTorques(lbr7, fk, 4.0);
    expect(ell.radii[0]).toBeGreaterThanOrEqual(ell.radii[1]);
    expect(tau.torquesNm.length).toBe(7);
    expect(tau.maxTorqueRatio).toBeLessThan(1.0);
  });
});

describe("Workspace Analysis, Configuration Optimizer & Report Exporters", () => {
  it("analyzes useful workspace and envisions mount & cross-arm configurations", () => {
    const rebot = getRobotById("seeed-rebot-b601")!;
    const task = {
      ...DEFAULT_TASK,
      targetZone: {
        label: "Desktop Bin",
        shape: "box" as const,
        center: [0.34, 0, 0.12] as [number, number, number],
        size: [0.28, 0.24, 0.12] as [number, number, number],
      },
      payloadKg: 0.7,
    };

    const res = analyzeWorkspace(rebot, DEFAULT_MOUNT, task, {
      sampleCount: 600,
      targetGridDims: [3, 3, 2],
    });
    expect(res.samples.length).toBe(600);
    expect(res.targetGrid.length).toBe(18);
    expect(res.metrics.totalReachableVolumeLiters).toBeGreaterThan(0);
    expect(res.metrics.targetReachOnlyPct).toBeGreaterThan(50);

    const candidates = envisionConfigurations(rebot, task, {
      currentMount: DEFAULT_MOUNT,
      baselineCoveragePct: res.metrics.targetCoveragePct,
      libraryArms: getRobotCatalog().slice(0, 5),
      includeArmComparison: true,
    });
    expect(candidates.length).toBeGreaterThanOrEqual(6);
    expect(candidates[0].score).toBeGreaterThanOrEqual(candidates[candidates.length - 1].score);

    // 30-Second Executive Brief & Exporters produce valid non-empty HTML, Markdown, and JSON
    const brief = buildExecutiveSummary30s(rebot, res, candidates);
    expect(["GO", "CONDITIONAL", "NO-GO"]).toContain(brief.decision);
    expect(brief.checks.length).toBe(4);
    expect(brief.plainTextBrief).toContain("Checks:");

    const html = exportReportHtml(rebot, res, candidates);
    const md = exportReportMarkdown(rebot, res, candidates);
    const json = exportReportJson(rebot, res, candidates);
    expect(html).toContain("30-Second Decision Brief");
    expect(md).toContain("30-Second Decision Brief");
    expect(md).toContain("Seeed reBot Arm B601");
    expect(JSON.parse(json).summary30s.decision).toBe(brief.decision);
  });
});

describe("Natural Language Task Parser & Clarifying Questions", () => {
  it("extracts constraints from natural language and asks clarifying questions for missing specs", () => {
    const res = parseTaskDeterministic(
      "I want to do bin picking over a 40x30cm tray",
      DEFAULT_TASK,
      { name: "Universal Robots UR5e", maxReachM: 0.85, payloadKg: 5, category: "industrial" }
    );
    expect(res.updatedTask.targetZone.size[0]).toBeCloseTo(0.4, 2);
    expect(res.updatedTask.targetZone.size[1]).toBeCloseTo(0.3, 2);
    // Should ask clarifying questions since payload wasn't specified
    expect(res.clarifyingQuestions.length).toBeGreaterThan(0);
    expect(res.clarifyingQuestions.some((q) => q.field === "payload")).toBe(true);
  });
});
