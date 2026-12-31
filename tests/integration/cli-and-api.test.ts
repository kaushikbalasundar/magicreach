import { afterAll, describe, expect, it } from "vitest";
import { execFileSync } from "node:child_process";
import fs from "node:fs";
import os from "node:os";
import path from "node:path";
import { POST } from "../../src/app/api/assistant/route";
import { DEFAULT_TASK } from "../../src/lib/kinematics";
import { getRobotById } from "../../src/lib/robots/catalog";

const REPO_ROOT = path.resolve(__dirname, "../..");
const TSX_BIN = path.join(REPO_ROOT, "node_modules", ".bin", "tsx");
const CLI_ENTRY = path.join(REPO_ROOT, "bin", "magicreach.ts");

function runCli(args: string[]): { status: number; stdout: string; stderr: string } {
  try {
    const stdout = execFileSync(TSX_BIN, [CLI_ENTRY, ...args], {
      cwd: REPO_ROOT,
      encoding: "utf-8",
      stdio: ["ignore", "pipe", "pipe"],
    });
    return { status: 0, stdout, stderr: "" };
  } catch (err: unknown) {
    const e = err as { status?: number; stdout?: string; stderr?: string };
    return {
      status: e.status ?? 1,
      stdout: String(e.stdout ?? ""),
      stderr: String(e.stderr ?? ""),
    };
  }
}

const tempDir = fs.mkdtempSync(path.join(os.tmpdir(), "magicreach-cli-test-"));

afterAll(() => {
  fs.rmSync(tempDir, { recursive: true, force: true });
});

describe("MagicReach Headless CLI End-to-End Integration", () => {
  it("lists all 12 built-in arms via list-arms", () => {
    const res = runCli(["list-arms"]);
    expect(res.status).toBe(0);
    const data = JSON.parse(res.stdout);
    expect(data.count).toBe(12);
    expect(Array.isArray(data.arms)).toBe(true);
    expect(data.arms.some((a: { id: string }) => a.id === "ur5e")).toBe(true);
    expect(data.arms.some((a: { id: string }) => a.id === "kuka-lbr-med-7")).toBe(true);
  });

  it("round-trips export-urdf -> temp .urdf file -> validate-urdf cleanly", () => {
    const exp = runCli(["export-urdf", "--arm", "seeed-rebot-b601"]);
    expect(exp.status).toBe(0);
    expect(exp.stdout).toContain(`<robot name="seeed-rebot-b601">`);

    const urdfPath = path.join(tempDir, "seeed-rebot-b601.urdf");
    fs.writeFileSync(urdfPath, exp.stdout, "utf-8");

    const val = runCli(["validate-urdf", "--urdf", urdfPath]);
    expect(val.status).toBe(0);
    const parsed = JSON.parse(val.stdout);
    expect(parsed.valid).toBe(true);
    expect(parsed.dof).toBe(6);
    expect(parsed.baseLink).toBe("base_link");
    expect(parsed.tipLink).toBe("tool0");
    expect(parsed.activeJoints.length).toBe(6);
  });

  it("runs analyze in both --brief and full JSON modes", () => {
    const brief = runCli(["analyze", "--arm", "ur5e", "--samples", "300", "--brief"]);
    expect(brief.status).toBe(0);
    expect(brief.stdout).toMatch(/^\[(GO|CONDITIONAL|NO-GO)\]/);
    expect(brief.stdout).toContain("Why:");
    expect(brief.stdout).toContain("Action:");
    expect(brief.stdout).toContain("Checks:");

    const full = runCli([
      "analyze",
      "--arm",
      "ur5e",
      "--center",
      "0.46,0,0.22",
      "--size",
      "0.36,0.28,0.14",
      "--approach",
      "top-down",
      "--payload",
      "1.5",
      "--samples",
      "300",
    ]);
    expect(full.status).toBe(0);
    const parsed = JSON.parse(full.stdout);
    expect(parsed.robotId).toBe("ur5e");
    expect(parsed.summary30s.checks.length).toBe(4);
    expect(parsed.metrics.targetCoveragePct).toBeGreaterThanOrEqual(0);
    expect(parsed.metrics.targetCoveragePct).toBeLessThanOrEqual(100);
  });

  it("runs optimize-config --no-arm-compare --brief and compare-arms --category medical", () => {
    const opt = runCli([
      "optimize-config",
      "--arm",
      "seeed-rebot-b601",
      "--center",
      "0.35,0,0.14",
      "--size",
      "0.28,0.24,0.10",
      "--no-arm-compare",
      "--brief",
    ]);
    expect(opt.status).toBe(0);
    expect(opt.stdout).toMatch(/^\[(GO|CONDITIONAL|NO-GO)\]/);
    expect(opt.stdout).toContain("Checks:");

    const cmp = runCli([
      "compare-arms",
      "--category",
      "medical",
      "--center",
      "0.46,0,0.24",
      "--size",
      "0.32,0.28,0.14",
      "--payload",
      "3.0",
    ]);
    expect(cmp.status).toBe(0);
    const parsed = JSON.parse(cmp.stdout);
    expect(parsed.category).toBe("medical");
    expect(parsed.ranking.length).toBe(2);
    const ids = new Set(parsed.ranking.map((r: { robotId: string }) => r.robotId));
    expect(ids).toEqual(new Set(["kuka-lbr-med-7", "kuka-lbr-med-14"]));
  });

  it("runs check-pose and returns IK joint angles, manipulability, and torque", () => {
    const pose = runCli([
      "check-pose",
      "--arm",
      "ur5e",
      "--target",
      "0.45,0.1,0.25",
      "--approach",
      "top-down",
      "--payload",
      "1.5",
    ]);
    expect(pose.status).toBe(0);
    const parsed = JSON.parse(pose.stdout);
    expect(parsed.robotId).toBe("ur5e");
    expect(parsed.reachable).toBe(true);
    expect(parsed.jointAnglesRad.length).toBe(6);
    expect(parsed.torquesNm.length).toBe(6);
    expect(parsed.yoshikawaManipulability).toBeGreaterThan(0);
  });

  it("exits non-zero with structured error JSON on unknown command or unknown arm", () => {
    const badCmd = runCli(["nonexistent-command"]);
    expect(badCmd.status).not.toBe(0);
    expect(JSON.parse(badCmd.stderr).error).toMatch(/unknown command/i);

    const badArm = runCli(["analyze", "--arm", "does-not-exist"]);
    expect(badArm.status).not.toBe(0);
    expect(JSON.parse(badArm.stderr).error).toMatch(/unknown arm/i);
  });
});

describe("Next.js Assistant API Route (POST /api/assistant)", () => {
  it("returns 200 with updated task and clarifying questions for a valid prompt", async () => {
    const ur5e = getRobotById("ur5e")!;
    const req = new Request("http://localhost:3000/api/assistant", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({
        message: "Bin picking over a 40x30cm tray",
        history: [
          {
            role: "assistant",
            content: "Welcome! Tell me about your payload, approach, or obstacles.",
          },
        ],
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
      }),
    });

    const res = await POST(req);
    expect(res.status).toBe(200);
    const body = await res.json();
    expect(body.mode).toBe("deterministic");
    expect(body.updatedTask.targetZone.size[0]).toBeCloseTo(0.4, 3);
    expect(body.updatedTask.targetZone.size[1]).toBeCloseTo(0.3, 3);
    expect(Array.isArray(body.clarifyingQuestions)).toBe(true);
    expect(body.clarifyingQuestions.some((q: { field: string }) => q.field === "payload")).toBe(
      true
    );
  });

  it("returns 400 when required fields are missing and 500 on invalid JSON", async () => {
    const missingReq = new Request("http://localhost:3000/api/assistant", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ message: "only message provided" }),
    });
    const missingRes = await POST(missingReq);
    expect(missingRes.status).toBe(400);
    const missingBody = await missingRes.json();
    expect(missingBody.error).toMatch(/missing required fields/i);

    const malformedReq = new Request("http://localhost:3000/api/assistant", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: "{not valid json",
    });
    const malformedRes = await POST(malformedReq);
    expect(malformedRes.status).toBe(500);
    const malformedBody = await malformedRes.json();
    expect(typeof malformedBody.error).toBe("string");
  });
});
