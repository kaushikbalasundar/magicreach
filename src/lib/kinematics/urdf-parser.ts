import { XMLParser } from "fast-xml-parser";
import JSZip from "jszip";
import type {
  JointType,
  RobotCategory,
  RobotModel,
  UrdfGeometry,
  UrdfInertial,
  UrdfJoint,
  UrdfLink,
  UrdfOrigin,
  UrdfVisual,
  Vec3,
} from "./types";
import { vec3Len, vec3Norm } from "./math";

const xmlParser = new XMLParser({
  ignoreAttributes: false,
  attributeNamePrefix: "@_",
  parseAttributeValue: false,
  trimValues: true,
});

function toArray<T>(val: T | T[] | undefined | null): T[] {
  if (val === undefined || val === null) return [];
  return Array.isArray(val) ? val : [val];
}

function parseVec3(str: string | undefined, fallback: Vec3): Vec3 {
  if (!str) return [...fallback];
  const parts = String(str)
    .trim()
    .split(/\s+/)
    .map((s) => Number.parseFloat(s));
  if (parts.length < 3 || parts.some((n) => Number.isNaN(n))) {
    return [...fallback];
  }
  return [parts[0], parts[1], parts[2]];
}

function parseRgbaToHex(str: string | undefined): string | undefined {
  if (!str) return undefined;
  const parts = String(str)
    .trim()
    .split(/\s+/)
    .map((s) => Number.parseFloat(s));
  if (parts.length < 3 || parts.some((n) => Number.isNaN(n))) return undefined;
  const toHex = (c: number) =>
    Math.max(0, Math.min(255, Math.round(c * 255)))
      .toString(16)
      .padStart(2, "0");
  return `#${toHex(parts[0])}${toHex(parts[1])}${toHex(parts[2])}`;
}

function parseOrigin(node: Record<string, unknown> | undefined): UrdfOrigin {
  if (!node) {
    return { xyz: [0, 0, 0], rpy: [0, 0, 0] };
  }
  return {
    xyz: parseVec3(node["@_xyz"] as string | undefined, [0, 0, 0]),
    rpy: parseVec3(node["@_rpy"] as string | undefined, [0, 0, 0]),
  };
}

function parseGeometry(node: Record<string, unknown> | undefined): UrdfGeometry | null {
  if (!node) return null;
  if (node.box) {
    const box = node.box as Record<string, unknown>;
    return {
      type: "box",
      size: parseVec3(box["@_size"] as string | undefined, [0.06, 0.06, 0.06]),
    };
  }
  if (node.cylinder) {
    const cyl = node.cylinder as Record<string, unknown>;
    return {
      type: "cylinder",
      radius: Number.parseFloat(String(cyl["@_radius"] ?? "0.04")) || 0.04,
      length: Number.parseFloat(String(cyl["@_length"] ?? "0.15")) || 0.15,
    };
  }
  if (node.sphere) {
    const sph = node.sphere as Record<string, unknown>;
    return {
      type: "sphere",
      radius: Number.parseFloat(String(sph["@_radius"] ?? "0.04")) || 0.04,
    };
  }
  if (node.mesh) {
    const mesh = node.mesh as Record<string, unknown>;
    return {
      type: "mesh",
      filename: String(mesh["@_filename"] ?? ""),
      scale: parseVec3(mesh["@_scale"] as string | undefined, [1, 1, 1]),
    };
  }
  return null;
}

export interface ParseUrdfOptions {
  id?: string;
  name?: string;
  manufacturer?: string;
  category?: RobotCategory;
  payloadKg?: number;
  weightKg?: number;
  repeatabilityMm?: number;
  description?: string;
  tags?: string[];
  accentColor?: string;
  tipLink?: string;
  /** Optional explicit home joint angles (radians). */
  homeAngles?: number[];
  meshBuffers?: Record<string, Uint8Array>;
}

/**
 * Parses a URDF XML string into a full kinematic RobotModel.
 * Works identically in Node.js (CLI / tests), Browser, and Web Workers.
 */
export function parseUrdf(urdfXml: string, options: ParseUrdfOptions = {}): RobotModel {
  const parsed = xmlParser.parse(urdfXml);
  const robotNode = parsed?.robot as Record<string, unknown> | undefined;
  if (!robotNode) {
    throw new Error("Invalid URDF XML: missing <robot> root element.");
  }

  const robotName = options.name || String(robotNode["@_name"] || "Custom Robot Arm");

  // Parse top-level named materials
  const globalMaterials: Record<string, string> = {};
  for (const mat of toArray(robotNode.material as Record<string, unknown>[])) {
    const name = String(mat["@_name"] || "");
    const colorNode = mat.color as Record<string, unknown> | undefined;
    const hex = parseRgbaToHex(colorNode?.["@_rgba"] as string | undefined);
    if (name && hex) globalMaterials[name] = hex;
  }

  // Parse links
  const links: Record<string, UrdfLink> = {};
  for (const linkNode of toArray(robotNode.link as Record<string, unknown>[])) {
    const name = String(linkNode["@_name"] || "");
    if (!name) continue;

    const visuals: UrdfVisual[] = [];
    for (const visNode of toArray(linkNode.visual as Record<string, unknown>[])) {
      const geom = parseGeometry(visNode.geometry as Record<string, unknown> | undefined);
      if (!geom) continue;
      const matNode = visNode.material as Record<string, unknown> | undefined;
      const inlineColor = parseRgbaToHex(
        (matNode?.color as Record<string, unknown> | undefined)?.["@_rgba"] as string | undefined
      );
      const refColor = matNode?.["@_name"]
        ? globalMaterials[String(matNode["@_name"])]
        : undefined;
      visuals.push({
        origin: parseOrigin(visNode.origin as Record<string, unknown> | undefined),
        geometry: geom,
        color: inlineColor || refColor,
      });
    }

    let inertial: UrdfInertial | undefined;
    if (linkNode.inertial) {
      const inNode = linkNode.inertial as Record<string, unknown>;
      const massNode = inNode.mass as Record<string, unknown> | undefined;
      const massVal = Number.parseFloat(String(massNode?.["@_value"] ?? "0.4"));
      inertial = {
        origin: parseOrigin(inNode.origin as Record<string, unknown> | undefined),
        mass: Number.isNaN(massVal) ? 0.4 : massVal,
      };
    }

    links[name] = { name, visuals, inertial };
  }

  // Parse joints
  const joints: UrdfJoint[] = [];
  const childLinkSet = new Set<string>();
  const childrenByParent = new Map<string, UrdfJoint[]>();

  for (const jNode of toArray(robotNode.joint as Record<string, unknown>[])) {
    const name = String(jNode["@_name"] || "");
    const rawType = String(jNode["@_type"] || "fixed").toLowerCase();
    const type: JointType =
      rawType === "revolute" || rawType === "continuous" || rawType === "prismatic"
        ? rawType
        : "fixed";
    const parent = String((jNode.parent as Record<string, unknown> | undefined)?.["@_link"] || "");
    const child = String((jNode.child as Record<string, unknown> | undefined)?.["@_link"] || "");
    if (!name || !parent || !child) continue;

    // Ensure referenced links exist even if implicit
    if (!links[parent]) links[parent] = { name: parent, visuals: [] };
    if (!links[child]) links[child] = { name: child, visuals: [] };

    const limitNode = jNode.limit as Record<string, unknown> | undefined;
    const isContinuous = type === "continuous";
    const lower = isContinuous
      ? -Math.PI * 2
      : Number.parseFloat(String(limitNode?.["@_lower"] ?? String(-Math.PI)));
    const upper = isContinuous
      ? Math.PI * 2
      : Number.parseFloat(String(limitNode?.["@_upper"] ?? String(Math.PI)));
    const effort = Number.parseFloat(String(limitNode?.["@_effort"] ?? "50"));
    const velocity = Number.parseFloat(String(limitNode?.["@_velocity"] ?? "2.0"));

    const axisNode = jNode.axis as Record<string, unknown> | undefined;
    const axis = vec3Norm(parseVec3(axisNode?.["@_xyz"] as string | undefined, [0, 0, 1]));

    const joint: UrdfJoint = {
      name,
      type,
      parent,
      child,
      origin: parseOrigin(jNode.origin as Record<string, unknown> | undefined),
      axis,
      limit: {
        lower: Number.isNaN(lower) ? -Math.PI : lower,
        upper: Number.isNaN(upper) ? Math.PI : upper,
        effort: Number.isNaN(effort) || effort <= 0 ? 50 : effort,
        velocity: Number.isNaN(velocity) || velocity <= 0 ? 2.0 : velocity,
      },
    };
    joints.push(joint);
    childLinkSet.add(child);
    const list = childrenByParent.get(parent) ?? [];
    list.push(joint);
    childrenByParent.set(parent, list);
  }

  const allLinkNames = Object.keys(links);
  if (allLinkNames.length === 0) {
    throw new Error("Invalid URDF XML: no <link> definitions found.");
  }

  // Root link = first link that is not a child of any joint
  const baseLink = allLinkNames.find((l) => !childLinkSet.has(l)) || allLinkNames[0];

  // Find longest kinematic chain (prioritizing actuated joints, or explicit tipLink)
  let bestChain: UrdfJoint[] = [];
  let bestActiveCount = -1;
  let foundExplicitTip = false;

  function dfs(currentLink: string, path: UrdfJoint[], activeCount: number) {
    if (foundExplicitTip) return;
    const outgoing = childrenByParent.get(currentLink) ?? [];
    if (options.tipLink && currentLink === options.tipLink) {
      bestChain = [...path];
      bestActiveCount = activeCount;
      foundExplicitTip = true;
      return;
    }
    if (outgoing.length === 0) {
      if (
        !foundExplicitTip &&
        (activeCount > bestActiveCount ||
          (activeCount === bestActiveCount && path.length > bestChain.length))
      ) {
        bestChain = [...path];
        bestActiveCount = activeCount;
      }
      return;
    }
    for (const j of outgoing) {
      if (foundExplicitTip) return;
      // Avoid cycles
      if (path.some((pj) => pj.child === j.child)) continue;
      const isAct = j.type !== "fixed";
      dfs(j.child, [...path, j], activeCount + (isAct ? 1 : 0));
    }
  }

  dfs(baseLink, [], 0);

  const tipLink =
    bestChain.length > 0 ? bestChain[bestChain.length - 1].child : baseLink;
  const activeJoints = bestChain.filter((j) => j.type !== "fixed");

  if (activeJoints.length === 0) {
    throw new Error(
      `URDF "${robotName}" has no movable (revolute/continuous/prismatic) joints in its main chain.`
    );
  }

  // Estimate kinematic reach as sum of joint-to-joint link offsets from first movable joint onward
  let estReach = 0;
  let started = false;
  for (const j of bestChain) {
    if (j.type !== "fixed") started = true;
    if (started) {
      estReach += vec3Len(j.origin.xyz);
    }
  }
  const maxReachM = Math.max(0.15, Number((estReach || 0.65).toFixed(3)));

  // Estimate total mass
  const totalMass = Object.values(links).reduce(
    (acc, l) => acc + (l.inertial?.mass ?? 0),
    0
  );

  // Neutral home angles centered safely inside limits (with 7-DOF aware elbow bend!)
  const homeAngles =
    options.homeAngles && options.homeAngles.length === activeJoints.length
      ? [...options.homeAngles]
      : activeJoints.map((j, idx) => {
          const mid = (j.limit.lower + j.limit.upper) * 0.5;
          if (j.type === "continuous") return 0;
          if (activeJoints.length === 7) {
            if (idx === 1 && j.limit.lower <= 0.5 && j.limit.upper >= 0.5) return 0.45;
            if (idx === 3 && j.limit.lower <= -1.25 && j.limit.upper >= -1.25) return -1.25;
            if (idx === 5 && j.limit.lower <= 1.35 && j.limit.upper >= 1.35) return 1.35;
            return 0;
          }
          if (idx === 1 && j.limit.lower <= -0.35 && j.limit.upper >= 0.35) return -0.35;
          if (idx === 2 && j.limit.lower <= -0.9 && j.limit.upper >= 0.9) return 0.75;
          return Math.abs(mid) < 1e-4 ? 0 : Number(mid.toFixed(3));
        });

  const slug =
    options.id ||
    robotName
      .toLowerCase()
      .replace(/[^a-z0-9]+/g, "-")
      .replace(/^-|-$/g, "") ||
    "custom-robot";

  return {
    id: slug,
    name: robotName,
    manufacturer: options.manufacturer || "Custom URDF",
    category: options.category || "custom",
    dof: activeJoints.length,
    maxReachM,
    payloadKg: options.payloadKg ?? Number(Math.max(0.5, maxReachM * 3).toFixed(1)),
    weightKg: options.weightKg ?? Number((totalMass || 8).toFixed(1)),
    repeatabilityMm: options.repeatabilityMm ?? 0.1,
    description:
      options.description ||
      `Imported ${activeJoints.length}-DOF URDF manipulator (${baseLink} → ${tipLink}) with estimated reach ${(maxReachM * 1000).toFixed(0)} mm.`,
    tags: options.tags ?? ["URDF", `${activeJoints.length}-DOF`],
    accentColor: options.accentColor || "#38bdf8",
    baseLink,
    tipLink,
    links,
    joints,
    chainJoints: bestChain,
    activeJoints,
    homeAngles,
    urdfXml,
    meshBuffers: options.meshBuffers,
  };
}

/**
 * Extracts a URDF and any bundled STL/OBJ/DAE mesh files from a ZIP archive.
 */
export async function parseUrdfFromZip(
  zipData: ArrayBuffer | Uint8Array,
  filenameHint = "robot.zip"
): Promise<RobotModel> {
  const zip = await JSZip.loadAsync(zipData);
  let urdfContent: string | null = null;
  let urdfName = filenameHint.replace(/\.zip$/i, "");
  const meshBuffers: Record<string, Uint8Array> = {};

  const entries = Object.values(zip.files);
  for (const entry of entries) {
    if (entry.dir) continue;
    const lower = entry.name.toLowerCase();
    if (lower.endsWith(".urdf") && !lower.includes("__macosx")) {
      urdfContent = await entry.async("string");
      const base = entry.name.split("/").pop() || urdfName;
      urdfName = base.replace(/\.urdf$/i, "");
    } else if (
      (lower.endsWith(".stl") || lower.endsWith(".obj") || lower.endsWith(".dae")) &&
      !lower.includes("__macosx")
    ) {
      const bytes = await entry.async("uint8array");
      // Store both full path and basename so package:// URDF references resolve smoothly
      meshBuffers[entry.name] = bytes;
      const basename = entry.name.split("/").pop();
      if (basename) {
        meshBuffers[basename] = bytes;
        meshBuffers[basename.toLowerCase()] = bytes;
      }
    }
  }

  if (!urdfContent) {
    throw new Error("No .urdf file found inside the uploaded ZIP archive.");
  }

  return parseUrdf(urdfContent, {
    name: urdfName,
    category: "custom",
    meshBuffers,
    tags: ["Custom URDF", "ZIP Bundle", `${Object.keys(meshBuffers).length > 0 ? "With Meshes" : "Procedural"}`],
  });
}
