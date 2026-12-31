#!/usr/bin/env tsx
import fs from "node:fs";
import path from "node:path";
import {
  analyzeWorkspace,
  buildExecutiveSummary30s,
  computeContinuousEeRollSpan,
  DEFAULT_MOUNT,
  DEFAULT_TASK,
  envisionConfigurations,
  parseUrdf,
  parseUrdfFromZip,
  solveInverseKinematics,
  type ApproachMode,
  type MountConfig,
  type RobotModel,
  type TaskConstraintSpec,
  type Vec3,
} from "../src/lib/kinematics";
import { getRobotById, getRobotCatalog } from "../src/lib/robots/catalog";

function parseArgs(argv: string[]) {
  const positional: string[] = [];
  const flags: Record<string, string | boolean> = {};
  for (let i = 0; i < argv.length; i++) {
    const arg = argv[i];
    if (arg.startsWith("--")) {
      const key = arg.slice(2);
      const next = argv[i + 1];
      if (!next || next.startsWith("--")) {
        flags[key] = true;
      } else {
        flags[key] = next;
        i++;
      }
    } else {
      positional.push(arg);
    }
  }
  return { positional, flags };
}

function parseVec3Flag(val: string | boolean | undefined, fallback: Vec3): Vec3 {
  if (typeof val !== "string") return fallback;
  const nums = val.split(",").map((s) => Number.parseFloat(s.trim()));
  if (nums.length !== 3 || nums.some((n) => Number.isNaN(n))) return fallback;
  return [nums[0], nums[1], nums[2]];
}

async function loadRobot(flags: Record<string, string | boolean>): Promise<RobotModel> {
  if (typeof flags.urdf === "string") {
    const fullPath = path.resolve(flags.urdf);
    if (fullPath.toLowerCase().endsWith(".zip")) {
      const buf = fs.readFileSync(fullPath);
      return parseUrdfFromZip(buf, path.basename(fullPath));
    }
    const xml = fs.readFileSync(fullPath, "utf-8");
    return parseUrdf(xml, { name: path.basename(fullPath, ".urdf") });
  }

  const armId = typeof flags.arm === "string" ? flags.arm : "ur5e";
  const found = getRobotById(armId);
  if (!found) {
    const available = getRobotCatalog().map((r) => r.id).join(", ");
    throw new Error(`Unknown arm "${armId}". Available: ${available}`);
  }
  return found;
}

function loadTask(flags: Record<string, string | boolean>): TaskConstraintSpec {
  let task: TaskConstraintSpec = structuredClone(DEFAULT_TASK);
  if (typeof flags.task === "string") {
    const raw = fs.readFileSync(path.resolve(flags.task), "utf-8");
    const parsed = JSON.parse(raw) as Partial<TaskConstraintSpec>;
    task = { ...task, ...parsed };
  }
  if (typeof flags.center === "string") {
    task.targetZone.center = parseVec3Flag(flags.center, task.targetZone.center);
  }
  if (typeof flags.size === "string") {
    task.targetZone.size = parseVec3Flag(flags.size, task.targetZone.size);
  }
  if (typeof flags.approach === "string") {
    const mode = flags.approach as ApproachMode;
    const axisMap: Record<ApproachMode, Vec3> = {
      any: [0, 0, -1],
      "top-down": [0, 0, -1],
      "bottom-up": [0, 0, 1],
      "horizontal-x": [1, 0, 0],
      "horizontal-neg-x": [-1, 0, 0],
      "horizontal-y": [0, 1, 0],
      "horizontal-neg-y": [0, -1, 0],
      custom: [0, 0, -1],
    };
    task.approach.mode = mode;
    task.approach.axis = axisMap[mode] ?? [0, 0, -1];
  }
  if (typeof flags["max-tilt"] === "string") {
    task.approach.maxTiltDeg = Number.parseFloat(flags["max-tilt"]) || task.approach.maxTiltDeg;
  }
  if (typeof flags.payload === "string") {
    task.payloadKg = Number.parseFloat(flags.payload) || 0;
  }
  const toolRzFlag = flags["tool-rz"] ?? flags["ee-roll"];
  if (typeof toolRzFlag === "string") {
    task.requiredEeRollDeg = Math.max(0, Math.min(360, Number.parseFloat(toolRzFlag) || 0));
  }
  if (flags["single-branch"] === true || flags["single-branch"] === "true") {
    task.enforceSingleBranch = true;
  }
  if (typeof flags["linear-speed"] === "string") {
    task.maxCartesianSpeedMs = Math.max(0, Number.parseFloat(flags["linear-speed"]) || 0);
  }
  if (typeof flags["angular-speed"] === "string") {
    task.maxAngularSpeedDegS = Math.max(0, Number.parseFloat(flags["angular-speed"]) || 0);
  }
  return task;
}

function loadMount(flags: Record<string, string | boolean>): MountConfig {
  const mount: MountConfig = structuredClone(DEFAULT_MOUNT);
  if (typeof flags.mount === "string") {
    const raw = fs.readFileSync(path.resolve(flags.mount), "utf-8");
    Object.assign(mount, JSON.parse(raw));
  }
  if (typeof flags["base-pos"] === "string") {
    mount.basePosition = parseVec3Flag(flags["base-pos"], mount.basePosition);
  }
  if (typeof flags["base-rpy"] === "string") {
    mount.baseRpy = parseVec3Flag(flags["base-rpy"], mount.baseRpy);
  }
  if (typeof flags["tcp-offset"] === "string") {
    mount.tcpOffset = parseVec3Flag(flags["tcp-offset"], mount.tcpOffset);
  }
  if (typeof flags["tcp-rpy"] === "string") {
    mount.tcpRpy = parseVec3Flag(flags["tcp-rpy"], mount.tcpRpy);
  }
  return mount;
}

function printHelp() {
  console.log(`MagicReach CLI — Headless Kinematic Workspace Analysis Engine for AI Agents & Engineers

Usage:
  npm run cli -- <command> [options]

Commands:
  list-arms                           List all 12 built-in industrial, medical, and hobbyist arms (JSON)
  analyze                             Run workspace & task reachability analysis
  optimize-config                     Envision optimal mountings, TCP offsets, and alternative arms
  compare-arms                        Benchmark all library arms (or a category) against a task
  check-pose                          Solve IK, manipulability, torque, and collision for one 3D target point
  validate-urdf --urdf <file>         Validate a .urdf or .zip file and inspect its kinematic chain
  export-urdf --arm <id>              Print the valid ROS 2 URDF XML of a built-in arm to stdout

Common Options:
  --arm <id>                          Built-in robot ID (default: ur5e)
  --urdf <path>                       Custom .urdf or .zip bundle path
  --task <task.json>                  TaskConstraintSpec JSON file
  --mount <mount.json>                MountConfig JSON file
  --center <x,y,z>                    Target zone center in meters (world Z-up)
  --size <dx,dy,dz>                   Target zone extents in meters
  --approach <mode>                   any | top-down | bottom-up | horizontal-x | horizontal-neg-x | horizontal-y | horizontal-neg-y | custom
  --max-tilt <deg>                    Approach cone half-angle ∠(ẑ_TCP, â_d) in degrees
  --tool-rz <deg>                     Required continuous axial rotation Δθz (±deg) about tool0 +Z (alias: --ee-roll)
  --single-branch                     Solve aspect-connected single-branch continuous workspace (no elbow flips)
  --linear-speed <m/s>                Required guaranteed isotropic linear TCP speed (m/s)
  --angular-speed <deg/s>             Required guaranteed isotropic angular TCP speed (deg/s)
  --payload <kg>                      End-effector payload mass in kg
  --base-pos <x,y,z>                  Base mount position in meters
  --base-rpy <r,p,y>                  Base mount orientation in radians
  --tcp-offset <x,y,z>                TCP offset in meters
  --target <x,y,z>                    Single target point for check-pose
  --category <cat>                    Filter for compare-arms: industrial | medical | hobbyist | all
  --samples <n>                       Monte Carlo sample count (default: 2000)
  --brief                             Print a concise human-readable Decision Brief instead of full JSON
`);
}

async function main() {
  const { positional, flags } = parseArgs(process.argv.slice(2));
  const cmd = positional[0];

  if (!cmd || cmd === "help" || flags.help) {
    printHelp();
    process.exit(0);
  }

  if (cmd === "list-arms") {
    const arms = getRobotCatalog().map((r) => ({
      id: r.id,
      name: r.name,
      manufacturer: r.manufacturer,
      category: r.category,
      dof: r.dof,
      maxReachM: r.maxReachM,
      payloadKg: r.payloadKg,
      weightKg: r.weightKg,
      repeatabilityMm: r.repeatabilityMm,
      tags: r.tags,
    }));
    console.log(JSON.stringify({ count: arms.length, arms }, null, 2));
    return;
  }

  if (cmd === "export-urdf") {
    const robot = await loadRobot(flags);
    process.stdout.write(robot.urdfXml + "\n");
    return;
  }

  if (cmd === "validate-urdf") {
    const robot = await loadRobot(flags);
    console.log(
      JSON.stringify(
        {
          valid: true,
          id: robot.id,
          name: robot.name,
          dof: robot.dof,
          baseLink: robot.baseLink,
          tipLink: robot.tipLink,
          estimatedMaxReachM: robot.maxReachM,
          activeJoints: robot.activeJoints.map((j) => ({
            name: j.name,
            type: j.type,
            axis: j.axis,
            lower: j.limit.lower,
            upper: j.limit.upper,
            effortNm: j.limit.effort,
          })),
        },
        null,
        2
      )
    );
    return;
  }

  if (cmd === "check-pose") {
    const robot = await loadRobot(flags);
    const mount = loadMount(flags);
    const task = loadTask(flags);
    const target = parseVec3Flag(flags.target, task.targetZone.center);
    const sol = solveInverseKinematics(robot, target, {
      mount,
      approach: task.approach,
      obstacles: task.obstacles,
      payloadKg: task.payloadKg,
      multiStart: true,
    });
    const roll = sol.success
      ? computeContinuousEeRollSpan(robot, sol.jointAngles, {
          mount,
          obstacles: task.obstacles,
          maxTotalSpanDeg: Math.max(580, (task.requiredEeRollDeg ?? 0) * 2 + 40),
        })
      : { posRollDeg: 0, negRollDeg: 0, totalSpanDeg: 0, achievableRollDeg: 0 };

    console.log(
      JSON.stringify(
        {
          robotId: robot.id,
          target,
          reachable: sol.success,
          positionErrorM: Number(sol.positionErrorM.toFixed(5)),
          orientationErrorDeg: Number(sol.orientationErrorDeg.toFixed(2)),
          collisionFree: sol.collisionFree,
          collidingObstacle: sol.collidingObstacle ?? null,
          yoshikawaManipulability: Number(sol.ellipsoid.yoshikawa.toFixed(5)),
          isotropy: Number(sol.ellipsoid.isotropy.toFixed(3)),
          maxTorqueUtilizationPct: Number((sol.maxTorqueRatio * 100).toFixed(1)),
          maxLinearSpeedMs: sol.maxLinearSpeedMs ?? 0,
          maxAngularSpeedDegS: sol.maxAngularSpeedDegS ?? 0,
          achievableEeRollDeg: roll.achievableRollDeg,
          eeRollSpanDeg: roll.totalSpanDeg,
          meetsEeRoll: (task.requiredEeRollDeg ?? 0) <= 0 || roll.achievableRollDeg >= (task.requiredEeRollDeg ?? 0) - 1,
          jointAnglesRad: sol.jointAngles.map((a) => Number(a.toFixed(4))),
          torquesNm: sol.torquesNm.map((t) => Number(t.toFixed(2))),
          tcpPosition: sol.fk.tcpPosition.map((v) => Number(v.toFixed(4))),
          toolAxis: sol.fk.toolAxis.map((v) => Number(v.toFixed(4))),
        },
        null,
        2
      )
    );
    return;
  }

  if (cmd === "analyze") {
    const robot = await loadRobot(flags);
    const mount = loadMount(flags);
    const task = loadTask(flags);
    const sampleCount =
      typeof flags.samples === "string" ? Number.parseInt(flags.samples, 10) || 2000 : 2000;
    const res = analyzeWorkspace(robot, mount, task, { sampleCount });
    const summary30s = buildExecutiveSummary30s(robot, res);
    if (flags.brief) {
      console.log(summary30s.plainTextBrief);
      return;
    }
    console.log(
      JSON.stringify(
        {
          summary30s,
          robotId: res.robotId,
          robotName: res.robotName,
          mount: res.mount,
          task: res.task,
          metrics: res.metrics,
          computeTimeMs: res.computeTimeMs,
        },
        null,
        2
      )
    );
    return;
  }

  if (cmd === "optimize-config") {
    const robot = await loadRobot(flags);
    const mount = loadMount(flags);
    const task = loadTask(flags);
    const baseline = analyzeWorkspace(robot, mount, task, {
      fastTargetOnly: true,
      targetGridDims: [3, 3, 3],
    });
    const candidates = envisionConfigurations(robot, task, {
      currentMount: mount,
      baselineCoveragePct: baseline.metrics.targetCoveragePct,
      libraryArms: getRobotCatalog(),
      includeArmComparison: flags["no-arm-compare"] !== true,
    });
    const summary30s = buildExecutiveSummary30s(robot, baseline, candidates);
    if (flags.brief) {
      console.log(summary30s.plainTextBrief);
      return;
    }
    console.log(
      JSON.stringify(
        {
          summary30s,
          baseline: {
            robotId: robot.id,
            mount: mount.label,
            targetCoveragePct: baseline.metrics.targetCoveragePct,
            verdict: baseline.metrics.verdict,
          },
          bestForCurrentArm: candidates.find((c) => c.isCurrentArm) ?? null,
          bestOverall: candidates[0] ?? null,
          candidates,
        },
        null,
        2
      )
    );
    return;
  }

  if (cmd === "compare-arms") {
    const task = loadTask(flags);
    const category = typeof flags.category === "string" ? flags.category : "all";
    const arms = getRobotCatalog().filter(
      (r) => category === "all" || r.category === category
    );
    const ranked = envisionConfigurations(arms[0], task, {
      currentMount: DEFAULT_MOUNT,
      baselineCoveragePct: 0,
      libraryArms: arms,
      includeArmComparison: true,
    });
    // Keep top candidate per robotId
    const seen = new Set<string>();
    const perArm = ranked.filter((c) => {
      if (seen.has(c.robotId)) return false;
      seen.add(c.robotId);
      return true;
    });
    console.log(JSON.stringify({ category, taskSummary: task.summary, ranking: perArm }, null, 2));
    return;
  }

  throw new Error(`Unknown command "${cmd}". Run with --help to see available commands.`);
}

main().catch((err) => {
  console.error(JSON.stringify({ error: err instanceof Error ? err.message : String(err) }));
  process.exit(1);
});
