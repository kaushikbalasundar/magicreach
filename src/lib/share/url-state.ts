import type {
  ApproachMode,
  BubbleShape,
  MountConfig,
  MountType,
  RobotModel,
  SolvedWorkspaceVolume,
  TaskConstraintSpec,
  WorkspaceAnalysisResult,
} from "@/lib/kinematics";

export interface ShareableWorkspaceState {
  robotId: string;
  mount: MountConfig;
  task: TaskConstraintSpec;
  minReachabilityPct: number;
  bubbleShape: BubbleShape;
  sampleCount?: number;
  autoSolve?: boolean;
}

const VALID_APPROACHES = new Set<ApproachMode>([
  "any",
  "top-down",
  "bottom-up",
  "horizontal-x",
  "horizontal-neg-x",
  "horizontal-y",
  "horizontal-neg-y",
  "custom",
]);

const VALID_SHAPES = new Set<BubbleShape>([
  "organic",
  "sphere",
  "ellipsoid",
  "cylinder",
  "cuboid",
]);

const VALID_MOUNTS = new Set<MountType>([
  "tabletop",
  "pedestal",
  "ceiling",
  "wall",
  "tilted",
]);

function numParam(p: URLSearchParams, k: string): number | null {
  const raw = p.get(k);
  if (raw === null || raw.trim() === "") return null;
  const v = Number(raw);
  return Number.isFinite(v) ? v : null;
}

function vec3Param(p: URLSearchParams, k: string): [number, number, number] | null {
  const raw = p.get(k);
  if (!raw) return null;
  const parts = raw.split(",").map(Number);
  if (parts.length !== 3 || parts.some((x) => !Number.isFinite(x))) return null;
  return [parts[0], parts[1], parts[2]];
}

/**
 * Encodes the current MagicReach workspace setup into a compact, human-readable shareable URL.
 */
export function encodeWorkspaceUrl(
  baseHref: string,
  state: ShareableWorkspaceState
): string {
  const url = new URL(baseHref);
  const p = new URLSearchParams();
  p.set("arm", state.robotId);
  if (state.mount.type !== "tabletop") p.set("mount", state.mount.type);
  if (
    Math.abs(state.mount.basePosition[0]) > 1e-3 ||
    Math.abs(state.mount.basePosition[1]) > 1e-3 ||
    Math.abs(state.mount.basePosition[2]) > 1e-3
  ) {
    p.set(
      "bpos",
      state.mount.basePosition.map((v) => v.toFixed(2)).join(",")
    );
  }
  if (
    Math.abs(state.mount.baseRpy[0]) > 1e-3 ||
    Math.abs(state.mount.baseRpy[1]) > 1e-3 ||
    Math.abs(state.mount.baseRpy[2]) > 1e-3
  ) {
    p.set("brpy", state.mount.baseRpy.map((v) => v.toFixed(3)).join(","));
  }
  const tcpMm = Math.round(state.mount.tcpOffset[2] * 1000);
  if (tcpMm !== 80) p.set("tcp", String(tcpMm));

  if (state.task.approach.mode !== "any") {
    p.set("app", state.task.approach.mode);
    p.set("tilt", String(Math.round(state.task.approach.maxTiltDeg)));
    if (state.task.approach.mode === "custom") {
      p.set("axis", state.task.approach.axis.map((v) => v.toFixed(3)).join(","));
    }
  }
  if ((state.task.requiredEeRollDeg ?? 0) > 0) {
    p.set("spin", String(Math.round(state.task.requiredEeRollDeg ?? 0)));
  }
  if (Math.abs(state.task.payloadKg - 1.5) > 0.05) {
    p.set("pay", state.task.payloadKg.toFixed(1));
  }
  if ((state.task.maxCartesianSpeedMs ?? 0) > 0) {
    p.set("v", (state.task.maxCartesianSpeedMs ?? 0).toFixed(2));
  }
  if ((state.task.maxAngularSpeedDegS ?? 0) > 0) {
    p.set("w", String(Math.round(state.task.maxAngularSpeedDegS ?? 0)));
  }
  if (state.task.enforceSingleBranch) p.set("branch", "1");
  if (state.minReachabilityPct !== 80) p.set("thr", String(state.minReachabilityPct));
  if (state.bubbleShape !== "organic") p.set("shape", state.bubbleShape);
  if (state.sampleCount && state.sampleCount !== 1400) p.set("pts", String(state.sampleCount));
  if (state.task.targetZone.shape !== "none") {
    p.set("tz", state.task.targetZone.shape);
    p.set("tzc", state.task.targetZone.center.map((v) => v.toFixed(2)).join(","));
    p.set("tzs", state.task.targetZone.size.map((v) => v.toFixed(2)).join(","));
  }
  if (state.autoSolve) p.set("solve", "1");

  url.search = p.toString();
  return url.toString();
}

export interface DecodedWorkspaceParams {
  robotId?: string;
  mountPatch?: Partial<MountConfig>;
  taskPatch?: {
    approach?: TaskConstraintSpec["approach"];
    requiredEeRollDeg?: number;
    payloadKg?: number;
    maxCartesianSpeedMs?: number;
    maxAngularSpeedDegS?: number;
    enforceSingleBranch?: boolean;
    targetZone?: TaskConstraintSpec["targetZone"];
  };
  minReachabilityPct?: number;
  bubbleShape?: BubbleShape;
  sampleCount?: number;
  autoSolve?: boolean;
}

/**
 * Decodes shareable URL parameters if present (returns null if no MagicReach params exist).
 */
export function decodeWorkspaceUrl(search: string): DecodedWorkspaceParams | null {
  const p = new URLSearchParams(search);
  if (!p.has("arm") && !p.has("app") && !p.has("pay") && !p.has("solve")) {
    return null;
  }

  const out: DecodedWorkspaceParams = {};
  const arm = p.get("arm");
  if (arm) out.robotId = arm;

  const mountPatch: Partial<MountConfig> = {};
  const mType = p.get("mount") as MountType | null;
  if (mType && VALID_MOUNTS.has(mType)) {
    mountPatch.type = mType;
    mountPatch.label = mType.charAt(0).toUpperCase() + mType.slice(1);
  }
  const bpos = vec3Param(p, "bpos");
  if (bpos) mountPatch.basePosition = bpos;
  const brpy = vec3Param(p, "brpy");
  if (brpy) mountPatch.baseRpy = brpy;
  const tcpMm = numParam(p, "tcp");
  if (tcpMm !== null) mountPatch.tcpOffset = [0, 0, Math.max(0, Math.min(0.5, tcpMm / 1000))];
  if (Object.keys(mountPatch).length > 0) out.mountPatch = mountPatch;

  const taskPatch: NonNullable<DecodedWorkspaceParams["taskPatch"]> = {};
  const app = p.get("app") as ApproachMode | null;
  if (app && VALID_APPROACHES.has(app)) {
    const defaultAxes: Record<ApproachMode, [number, number, number]> = {
      any: [0, 0, -1],
      "top-down": [0, 0, -1],
      "bottom-up": [0, 0, 1],
      "horizontal-x": [1, 0, 0],
      "horizontal-neg-x": [-1, 0, 0],
      "horizontal-y": [0, 1, 0],
      "horizontal-neg-y": [0, -1, 0],
      custom: [0.577, 0.577, -0.577],
    };
    const tilt = numParam(p, "tilt");
    const axis = vec3Param(p, "axis");
    taskPatch.approach = {
      mode: app,
      axis: axis ?? defaultAxes[app],
      maxTiltDeg: tilt !== null ? Math.max(5, Math.min(85, tilt)) : 35,
    };
  }
  const spin = numParam(p, "spin");
  if (spin !== null) taskPatch.requiredEeRollDeg = Math.max(0, Math.min(360, spin));
  const pay = numParam(p, "pay");
  if (pay !== null) taskPatch.payloadKg = Math.max(0, Math.min(15, pay));
  const v = numParam(p, "v");
  if (v !== null) taskPatch.maxCartesianSpeedMs = Math.max(0, Math.min(2.0, v));
  const w = numParam(p, "w");
  if (w !== null) taskPatch.maxAngularSpeedDegS = Math.max(0, Math.min(360, w));
  if (p.get("branch") === "1") taskPatch.enforceSingleBranch = true;

  const tz = p.get("tz");
  if (tz === "box" || tz === "surface" || tz === "cylinder") {
    taskPatch.targetZone = {
      label: "Shared Target Zone",
      shape: tz,
      center: vec3Param(p, "tzc") ?? [0.45, 0, 0.3],
      size: vec3Param(p, "tzs") ?? [0.42, 0.34, 0.16],
      rpy: [0, 0, 0],
    };
  }
  if (Object.keys(taskPatch).length > 0) out.taskPatch = taskPatch;

  const thr = numParam(p, "thr");
  if (thr !== null) out.minReachabilityPct = Math.max(0, Math.min(100, Math.round(thr / 5) * 5));
  const shape = p.get("shape") as BubbleShape | null;
  if (shape && VALID_SHAPES.has(shape)) out.bubbleShape = shape;
  const pts = numParam(p, "pts");
  if (pts !== null) out.sampleCount = Math.max(400, Math.min(5000, Math.round(pts)));
  if (p.get("solve") === "1") out.autoSolve = true;

  return out;
}

/**
 * Generates a clean GitHub/Notion/Slack-ready Markdown workspace specification table.
 */
export function buildMarkdownSpec(
  robot: RobotModel,
  mount: MountConfig,
  task: TaskConstraintSpec,
  analysis: WorkspaceAnalysisResult | null,
  solvedVolume: SolvedWorkspaceVolume | null,
  minReachabilityPct: number,
  bubbleShape: BubbleShape,
  shareUrl: string
): string {
  const m = analysis?.metrics;
  const shapes = solvedVolume?.shapes;
  const active = shapes?.[bubbleShape];

  const appLabel =
    task.approach.mode === "any"
      ? "Any (Unconstrained)"
      : `${task.approach.mode} (±${Math.round(task.approach.maxTiltDeg)}°)`;
  const spinLabel =
    (task.requiredEeRollDeg ?? 0) > 0 ? `±${Math.round(task.requiredEeRollDeg ?? 0)}°` : "Off";
  const speedLabel =
    (task.maxCartesianSpeedMs ?? 0) > 0 || (task.maxAngularSpeedDegS ?? 0) > 0
      ? `v ≥ ${(task.maxCartesianSpeedMs ?? 0).toFixed(2)} m/s, ω ≥ ${Math.round(
          task.maxAngularSpeedDegS ?? 0
        )}°/s`
      : "Off";

  const lines = [
    `### MagicReach Kinematic Workspace Brief — ${robot.name}`,
    ``,
    `| Parameter | Value |`,
    `| :--- | :--- |`,
    `| **Robot** | ${robot.name} (${robot.dof} DOF · ${(robot.maxReachM * 1000).toFixed(0)} mm · ${robot.payloadKg} kg rated) |`,
    `| **Mount & TCP** | ${mount.label} · Base (${mount.basePosition.map((v) => v.toFixed(2)).join(", ")}) m · TCP Z +${Math.round(mount.tcpOffset[2] * 1000)} mm |`,
    `| **Constraints** | Approach: ${appLabel} · Tool-Z Spin: ${spinLabel} · Payload: ${task.payloadKg.toFixed(1)} kg · Speeds: ${speedLabel} · 1-Branch: ${task.enforceSingleBranch ? "ON" : "OFF"} |`,
  ];

  if (m && shapes && active) {
    lines.push(
      `| **Feasible (ρ ≥ ${minReachabilityPct}%)** | **${active.volumeLiters} L** (${active.label}: ${active.dimensionsLabel}) |`,
      `| **Max Reach Envelope** | ${m.totalReachableVolumeLiters} L |`,
      `| **Inscribed Primitives** | Iso-Surf: ${shapes.organic.volumeLiters} L · Sphere: ${shapes.sphere.volumeLiters} L · Ellipsoid: ${shapes.ellipsoid.volumeLiters} L · Cylinder: ${shapes.cylinder.volumeLiters} L · Cuboid: ${shapes.cuboid.volumeLiters} L |`,
      `| **Peak Torque / Speed** | τ_max: ${m.maxTorqueUtilizationPct.toFixed(0)}% · Mean v: ${m.meanMaxLinearSpeedMs.toFixed(2)} m/s · Mean ω: ${Math.round(m.meanMaxAngularSpeedDegS)}°/s |`,
      `| **Verdict** | **${m.verdict.toUpperCase()}**${m.bottlenecks?.[0] ? ` — ${m.bottlenecks[0]}` : ""} |`
    );
  }

  lines.push(``, `[Open exact configuration in MagicReach](${shareUrl})`);
  return lines.join("\n");
}
