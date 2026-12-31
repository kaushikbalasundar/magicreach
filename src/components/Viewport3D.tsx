"use client";

import React, { useEffect, useRef } from "react";
import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import { TransformControls } from "three/examples/jsm/controls/TransformControls.js";
import { STLLoader } from "three/examples/jsm/loaders/STLLoader.js";
import { OBJLoader } from "three/examples/jsm/loaders/OBJLoader.js";
import { ColladaLoader } from "three/examples/jsm/loaders/ColladaLoader.js";
import {
  buildFreeformIsoSurface,
  computeForwardKinematics,
  computeManipulabilityEllipsoid,
  DEG2RAD,
  getApproachAxis,
  mat4FromOrigin,
  mat4Mul,
  type BubbleShape,
  type ConfigCandidate,
  type Mat4,
  type MountConfig,
  type RobotModel,
  type SolvedWorkspaceVolume,
  type TaskConstraintSpec,
  type Vec3,
  type WorkspaceAnalysisResult,
} from "@/lib/kinematics";

export type VizMode = "bubbles" | "useful" | "roll" | "manipulability" | "torque" | "velocity" | "voxels" | "target-grid";
export type SliceAxis = "none" | "xy" | "xz" | "yz";
export type InteractionMode = "ik" | "waypoint";

export interface PinnedWaypoint {
  id: string;
  label: string;
  position: Vec3;
  reachable: boolean;
  feasible: boolean;
  reason?: string;
  achievableRzDeg?: number;
  jointAngles?: number[];
}

interface Viewport3DProps {
  robot: RobotModel;
  mount: MountConfig;
  jointAngles: number[];
  task: TaskConstraintSpec;
  analysis: WorkspaceAnalysisResult | null;
  solvedVolume: SolvedWorkspaceVolume | null;
  bubbleShape: BubbleShape;
  ghostCandidate: ConfigCandidate | null;
  ghostRobot: RobotModel | null;
  vizMode: VizMode;
  sliceAxis: SliceAxis;
  slicePosition: number;
  sliceThickness: number;
  showEllipsoid: boolean;
  showObstacles: boolean;
  clickToIkEnabled: boolean;
  interactionMode: InteractionMode;
  ikTarget: Vec3 | null;
  onSelectIkTarget: (worldRosPoint: Vec3) => void;
  waypoints: PinnedWaypoint[];
  onAddWaypoint: (worldRosPoint: Vec3) => void;
  selectedObstacleId: string | null;
  onSelectObstacle: (id: string | null) => void;
  onMoveObstacle: (id: string, newCenterRos: Vec3) => void;
}

/**
 * Converts a ROS Z-up point [x, y, z] to Three.js Y-up Vector3 (x, z, -y).
 */
function rosToThreeVec(p: Vec3): THREE.Vector3 {
  return new THREE.Vector3(p[0], p[2], -p[1]);
}

/**
 * Converts a Three.js Y-up Vector3 to ROS Z-up [x, y, z].
 */
function threeToRosVec(v: THREE.Vector3): Vec3 {
  return [v.x, -v.z, v.y];
}

// Basis change matrix B: v_three = B * v_ros
const ROS_TO_THREE_BASIS = new THREE.Matrix4().set(
  1, 0, 0, 0,
  0, 0, 1, 0,
  0, -1, 0, 0,
  0, 0, 0, 1
);
const THREE_TO_ROS_BASIS = new THREE.Matrix4().set(
  1, 0, 0, 0,
  0, 0, -1, 0,
  0, 1, 0, 0,
  0, 0, 0, 1
);

/**
 * Converts a row-major ROS 4x4 transform matrix into a Three.js Matrix4 in Y-up coordinates.
 */
function rosMat4ToThree(m: Mat4): THREE.Matrix4 {
  const rosThree = new THREE.Matrix4().set(
    m[0], m[1], m[2], m[3],
    m[4], m[5], m[6], m[7],
    m[8], m[9], m[10], m[11],
    m[12], m[13], m[14], m[15]
  );
  // M_three = B * M_ros * B^-1
  return new THREE.Matrix4()
    .multiplyMatrices(ROS_TO_THREE_BASIS, rosThree)
    .multiply(THREE_TO_ROS_BASIS);
}

function heatColor(t: number): THREE.Color {
  const clamped = Math.max(0, Math.min(1, t));
  const c = new THREE.Color();
  // Deep indigo (0.0) -> cyan (0.45) -> emerald (0.75) -> warm gold (1.0)
  if (clamped < 0.35) {
    c.lerpColors(new THREE.Color("#3b82f6"), new THREE.Color("#06b6d4"), clamped / 0.35);
  } else if (clamped < 0.72) {
    c.lerpColors(
      new THREE.Color("#06b6d4"),
      new THREE.Color("#10b981"),
      (clamped - 0.35) / 0.37
    );
  } else {
    c.lerpColors(
      new THREE.Color("#10b981"),
      new THREE.Color("#facc15"),
      (clamped - 0.72) / 0.28
    );
  }
  return c;
}

function resolveMeshBuffer(
  robot: RobotModel,
  filename: string
): { bytes: Uint8Array; ext: string } | null {
  if (!robot.meshBuffers) return null;
  const cleaned = filename.replace(/^package:\/\/[^/]+\//i, "").replace(/^\.\//, "");
  const base = cleaned.split("/").pop() || cleaned;
  const bytes =
    robot.meshBuffers[cleaned] ||
    robot.meshBuffers[base] ||
    robot.meshBuffers[base.toLowerCase()];
  if (!bytes) return null;
  const ext = base.split(".").pop()?.toLowerCase() || "";
  return { bytes, ext };
}

// Global in-memory cache of loaded static CAD meshes (/meshes/<arm-id>/*) so poses update at 60 fps
type CachedMeshAsset =
  | { kind: "stl"; geometry: THREE.BufferGeometry }
  | { kind: "dae"; scene: THREE.Object3D }
  | { kind: "error" };

const staticMeshCache = new Map<string, CachedMeshAsset>();
const staticMeshPending = new Map<string, Promise<void>>();

function ensureStaticMeshLoaded(url: string, onReady: () => void): CachedMeshAsset | null {
  const cached = staticMeshCache.get(url);
  if (cached) return cached;

  if (!staticMeshPending.has(url)) {
    const ext = url.split(".").pop()?.toLowerCase() ?? "";
    const p = fetch(url)
      .then(async (res) => {
        if (!res.ok) throw new Error(`HTTP ${res.status}`);
        if (ext === "stl") {
          const buf = await res.arrayBuffer();
          const geo = new STLLoader().parse(buf);
          geo.computeVertexNormals();
          geo.applyMatrix4(ROS_TO_THREE_BASIS);
          staticMeshCache.set(url, { kind: "stl", geometry: geo });
        } else if (ext === "dae") {
          const txt = await res.text();
          const parsed = new ColladaLoader().parse(txt, "");
          // ColladaLoader auto-sets rotation.x = -pi/2 for <up_axis>Z_UP</up_axis>;
          // normalize scene rotation to identity then apply our single exact ROS_TO_THREE_BASIS wrapper.
          parsed.scene.rotation.set(0, 0, 0);
          parsed.scene.updateMatrix();
          const inner = new THREE.Group();
          inner.applyMatrix4(ROS_TO_THREE_BASIS);
          inner.add(parsed.scene);
          staticMeshCache.set(url, { kind: "dae", scene: inner });
        } else {
          staticMeshCache.set(url, { kind: "error" });
        }
      })
      .catch(() => {
        staticMeshCache.set(url, { kind: "error" });
      })
      .finally(() => {
        staticMeshPending.delete(url);
        onReady();
      });
    staticMeshPending.set(url, p);
  }
  return null;
}

function createRobotGroup(
  robot: RobotModel,
  jointAngles: number[],
  mount: MountConfig,
  options: { ghost?: boolean; ghostColor?: string; onMeshReady?: () => void } = {}
): { group: THREE.Group; fk: ReturnType<typeof computeForwardKinematics> } {
  const group = new THREE.Group();
  const fk = computeForwardKinematics(robot, jointAngles, mount);
  const isGhost = Boolean(options.ghost);
  const ghostHex = options.ghostColor || "#a855f7";

  const makeMat = (hex?: string, metalness = 0.35, roughness = 0.42) => {
    if (isGhost) {
      return new THREE.MeshStandardMaterial({
        color: ghostHex,
        emissive: ghostHex,
        emissiveIntensity: 0.35,
        transparent: true,
        opacity: 0.26,
        wireframe: false,
        depthWrite: false,
      });
    }
    return new THREE.MeshStandardMaterial({
      color: hex || robot.accentColor || "#94a3b8",
      metalness,
      roughness,
    });
  };

  // Visual mounting pedestal / gantry fixture
  const basePos = rosToThreeVec(mount.basePosition);
  if (mount.type === "pedestal" || (mount.type === "tilted" && mount.basePosition[2] > 0.04)) {
    const h = Math.max(0.05, mount.basePosition[2]);
    const pedGeo = new THREE.CylinderGeometry(0.075, 0.095, h, 24);
    const pedMesh = new THREE.Mesh(
      pedGeo,
      isGhost
        ? makeMat(ghostHex)
        : new THREE.MeshStandardMaterial({ color: "#1e293b", metalness: 0.65, roughness: 0.35 })
    );
    pedMesh.position.set(basePos.x, h * 0.5, basePos.z);
    pedMesh.castShadow = !isGhost;
    pedMesh.receiveShadow = !isGhost;
    group.add(pedMesh);
  } else if (mount.type === "ceiling") {
    const plateGeo = new THREE.BoxGeometry(0.24, 0.025, 0.24);
    const plate = new THREE.Mesh(
      plateGeo,
      isGhost
        ? makeMat(ghostHex)
        : new THREE.MeshStandardMaterial({ color: "#334155", metalness: 0.7, roughness: 0.3 })
    );
    plate.position.set(basePos.x, basePos.y + 0.014, basePos.z);
    group.add(plate);
  } else if (mount.type === "wall") {
    const plateGeo = new THREE.BoxGeometry(0.03, 0.22, 0.22);
    const plate = new THREE.Mesh(
      plateGeo,
      isGhost
        ? makeMat(ghostHex)
        : new THREE.MeshStandardMaterial({ color: "#334155", metalness: 0.7, roughness: 0.3 })
    );
    plate.position.set(basePos.x - 0.016, basePos.y, basePos.z);
    group.add(plate);
  }

  // Render each link's visuals
  const stlLoader = new STLLoader();
  const objLoader = new OBJLoader();
  const colladaLoader = new ColladaLoader();

  for (const [linkName, linkPose] of Object.entries(fk.linkPoses)) {
    const linkDef = robot.links[linkName];
    if (!linkDef || linkDef.visuals.length === 0) continue;

    for (const vis of linkDef.visuals) {
      const visLocal = mat4FromOrigin(vis.origin.xyz, vis.origin.rpy);
      const visWorldRos = mat4Mul(linkPose.matrix, visLocal);
      const threeMat = rosMat4ToThree(visWorldRos);

      let obj3d: THREE.Object3D | null = null;
      const g = vis.geometry;

      if (g.type === "box") {
        const [sx, sy, sz] = g.size ?? [0.06, 0.06, 0.06];
        // Box extents in ROS (x, y, z) map to Three local (x, z, y)
        const geo = new THREE.BoxGeometry(sx, sz, sy);
        obj3d = new THREE.Mesh(geo, makeMat(vis.color));
      } else if (g.type === "cylinder") {
        // URDF cylinder axis is local Z; in our ROS->Three basis, local Z maps to Three Y!
        // Three.js CylinderGeometry is already Y-aligned!
        const geo = new THREE.CylinderGeometry(g.radius ?? 0.035, g.radius ?? 0.035, g.length ?? 0.14, 22);
        obj3d = new THREE.Mesh(geo, makeMat(vis.color));
      } else if (g.type === "sphere") {
        const geo = new THREE.SphereGeometry(g.radius ?? 0.04, 18, 16);
        obj3d = new THREE.Mesh(geo, makeMat(vis.color, 0.55, 0.3));
      } else if (g.type === "mesh" && g.filename) {
        if (g.filename.startsWith("/meshes/")) {
          const asset = ensureStaticMeshLoaded(g.filename, () => options.onMeshReady?.());
          if (asset?.kind === "stl") {
            const mesh = new THREE.Mesh(
              asset.geometry.clone(),
              makeMat(vis.color || robot.accentColor, 0.35, 0.45)
            );
            if (g.scale) mesh.scale.set(g.scale[0], g.scale[2], g.scale[1]);
            obj3d = mesh;
          } else if (asset?.kind === "dae") {
            const cloned = asset.scene.clone(true);
            if (isGhost) {
              cloned.traverse((ch) => {
                if ((ch as THREE.Mesh).isMesh) {
                  (ch as THREE.Mesh).material = makeMat(ghostHex);
                }
              });
            }
            if (g.scale) cloned.scale.set(g.scale[0], g.scale[2], g.scale[1]);
            obj3d = cloned;
          }
        } else {
          const resolved = resolveMeshBuffer(robot, g.filename);
          if (resolved) {
            try {
              if (resolved.ext === "stl") {
                const arrayBuf = resolved.bytes.buffer.slice(
                  resolved.bytes.byteOffset,
                  resolved.bytes.byteOffset + resolved.bytes.byteLength
                ) as ArrayBuffer;
                const geo = stlLoader.parse(arrayBuf);
                geo.computeVertexNormals();
                geo.applyMatrix4(ROS_TO_THREE_BASIS);
                const mesh = new THREE.Mesh(geo, makeMat(vis.color));
                if (g.scale) mesh.scale.set(g.scale[0], g.scale[2], g.scale[1]);
                obj3d = mesh;
              } else if (resolved.ext === "obj") {
                const txt = new TextDecoder().decode(resolved.bytes);
                const parsed = objLoader.parse(txt);
                parsed.traverse((child) => {
                  if ((child as THREE.Mesh).isMesh) {
                    (child as THREE.Mesh).material = makeMat(vis.color);
                  }
                });
                const wrap = new THREE.Group();
                parsed.applyMatrix4(ROS_TO_THREE_BASIS);
                wrap.add(parsed);
                if (g.scale) wrap.scale.set(g.scale[0], g.scale[2], g.scale[1]);
                obj3d = wrap;
              } else if (resolved.ext === "dae") {
                const txt = new TextDecoder().decode(resolved.bytes);
                const parsed = colladaLoader.parse(txt, "");
                parsed.scene.rotation.set(0, 0, 0);
                parsed.scene.updateMatrix();
                const wrap = new THREE.Group();
                wrap.applyMatrix4(ROS_TO_THREE_BASIS);
                wrap.add(parsed.scene);
                if (g.scale) wrap.scale.set(g.scale[0], g.scale[2], g.scale[1]);
                obj3d = wrap;
              }
            } catch {
              obj3d = null;
            }
          }
        }
        // Clean procedural fallback while static mesh loads or if single .urdf lacks meshes
        if (!obj3d) {
          const geo = new THREE.CylinderGeometry(0.032, 0.036, 0.12, 16);
          obj3d = new THREE.Mesh(geo, makeMat(vis.color || robot.accentColor));
        }
      }

      if (obj3d) {
        // Place obj3d inside a dedicated frame group so threeMat NEVER overwrites
        // obj3d's own ROS_TO_THREE_BASIS rotation or <mesh scale="..."/>!
        const visFrame = new THREE.Group();
        visFrame.matrixAutoUpdate = false;
        visFrame.matrix.copy(threeMat);
        visFrame.add(obj3d);
        visFrame.traverse((c) => {
          if ((c as THREE.Mesh).isMesh && !isGhost) {
            c.castShadow = true;
            c.receiveShadow = true;
          }
        });
        group.add(visFrame);
      }
    }
  }

  // Fallback skeletal tube rendering if a custom uploaded URDF has no <visual> tags at all
  const hasAnyVisuals = Object.values(robot.links).some((l) => l.visuals.length > 0);
  if (!hasAnyVisuals && fk.chainPositions.length >= 2) {
    for (let i = 0; i < fk.chainPositions.length - 1; i++) {
      const a = rosToThreeVec(fk.chainPositions[i]);
      const b = rosToThreeVec(fk.chainPositions[i + 1]);
      const dir = new THREE.Vector3().subVectors(b, a);
      const len = dir.length();
      if (len < 0.005) continue;
      const cyl = new THREE.Mesh(
        new THREE.CylinderGeometry(0.028, 0.032, len, 16),
        makeMat(robot.accentColor)
      );
      cyl.position.copy(a).addScaledVector(dir, 0.5);
      cyl.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir.clone().normalize());
      group.add(cyl);

      const jointBall = new THREE.Mesh(
        new THREE.SphereGeometry(0.038, 16, 14),
        makeMat("#38bdf8")
      );
      jointBall.position.copy(a);
      group.add(jointBall);
    }
  }

  // TCP indicator + mini tool pointer
  const tcpThree = rosToThreeVec(fk.tcpPosition);
  const tipLinkPos = rosToThreeVec(fk.chainPositions[fk.chainPositions.length - 2] ?? fk.tcpPosition);
  const tcpDir = new THREE.Vector3().subVectors(tcpThree, tipLinkPos);
  if (tcpDir.length() > 0.01) {
    const shaft = new THREE.Mesh(
      new THREE.CylinderGeometry(0.009, 0.014, tcpDir.length(), 12),
      makeMat(isGhost ? ghostHex : "#94a3b8", 0.7, 0.25)
    );
    shaft.position.copy(tipLinkPos).addScaledVector(tcpDir, 0.5);
    shaft.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), tcpDir.clone().normalize());
    group.add(shaft);
  }

  const tcpTip = new THREE.Mesh(
    new THREE.SphereGeometry(0.016, 16, 14),
    new THREE.MeshStandardMaterial({
      color: isGhost ? ghostHex : "#38bdf8",
      emissive: isGhost ? ghostHex : "#38bdf8",
      emissiveIntensity: 0.7,
      transparent: isGhost,
      opacity: isGhost ? 0.5 : 1,
    })
  );
  tcpTip.position.copy(tcpThree);
  group.add(tcpTip);

  if (!isGhost) {
    // Tool Z-axis direction arrow
    const axisThree = rosToThreeVec(fk.toolAxis).normalize();
    const arrow = new THREE.ArrowHelper(axisThree, tcpThree, 0.12, 0x38bdf8, 0.03, 0.018);
    group.add(arrow);
  }

  return { group, fk };
}

function disposeObject3D(root: THREE.Object3D) {
  root.traverse((obj) => {
    const mesh = obj as THREE.Mesh;
    if (mesh.geometry) mesh.geometry.dispose();
    if (mesh.material) {
      if (Array.isArray(mesh.material)) {
        mesh.material.forEach((m) => m.dispose());
      } else {
        mesh.material.dispose();
      }
    }
  });
}

export function Viewport3D({
  robot,
  mount,
  jointAngles,
  task,
  analysis,
  solvedVolume,
  bubbleShape,
  ghostCandidate,
  ghostRobot,
  vizMode,
  sliceAxis,
  slicePosition,
  sliceThickness,
  showEllipsoid,
  showObstacles,
  clickToIkEnabled,
  interactionMode,
  ikTarget,
  onSelectIkTarget,
  waypoints,
  onAddWaypoint,
  selectedObstacleId,
  onSelectObstacle,
  onMoveObstacle,
}: Viewport3DProps) {
  const containerRef = useRef<HTMLDivElement | null>(null);
  const [meshVersion, setMeshVersion] = React.useState(0);
  const sceneRef = useRef<THREE.Scene | null>(null);
  const cameraRef = useRef<THREE.PerspectiveCamera | null>(null);
  const rendererRef = useRef<THREE.WebGLRenderer | null>(null);
  const controlsRef = useRef<OrbitControls | null>(null);
  const transformControlsRef = useRef<TransformControls | null>(null);
  const obstacleMeshMapRef = useRef<Map<string, THREE.Object3D>>(new Map());
  const isDraggingObstacleRef = useRef<boolean>(false);

  const robotLayerRef = useRef<THREE.Group | null>(null);
  const ghostLayerRef = useRef<THREE.Group | null>(null);
  const workspaceLayerRef = useRef<THREE.Group | null>(null);
  const sceneObjectsLayerRef = useRef<THREE.Group | null>(null);
  const ellipsoidLayerRef = useRef<THREE.Group | null>(null);
  const waypointLayerRef = useRef<THREE.Group | null>(null);
  const clickableTargetsRef = useRef<THREE.Object3D[]>([]);

  const clickToIkRef = useRef(clickToIkEnabled);
  clickToIkRef.current = clickToIkEnabled;
  const onSelectRef = useRef(onSelectIkTarget);
  onSelectRef.current = onSelectIkTarget;
  const onAddWaypointRef = useRef(onAddWaypoint);
  onAddWaypointRef.current = onAddWaypoint;
  const onSelectObstacleRef = useRef(onSelectObstacle);
  onSelectObstacleRef.current = onSelectObstacle;
  const onMoveObstacleRef = useRef(onMoveObstacle);
  onMoveObstacleRef.current = onMoveObstacle;
  const interactionModeRef = useRef(interactionMode);
  interactionModeRef.current = interactionMode;
  const selectedObsIdRef = useRef(selectedObstacleId);
  selectedObsIdRef.current = selectedObstacleId;

  // 1. Initialize Three.js Studio Scene once
  useEffect(() => {
    const container = containerRef.current;
    if (!container) return;

    const scene = new THREE.Scene();
    scene.background = new THREE.Color("#0e1014");
    scene.fog = new THREE.FogExp2("#0e1014", 0.11);
    sceneRef.current = scene;

    const camera = new THREE.PerspectiveCamera(
      45,
      container.clientWidth / Math.max(1, container.clientHeight),
      0.02,
      40
    );
    camera.position.set(1.75, 1.38, 1.85);
    cameraRef.current = camera;

    const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: "high-performance" });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    renderer.setSize(container.clientWidth, container.clientHeight);
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    renderer.toneMapping = THREE.ACESFilmicToneMapping;
    renderer.toneMappingExposure = 1.1;
    container.appendChild(renderer.domElement);
    rendererRef.current = renderer;

    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.dampingFactor = 0.07;
    controls.target.set(0.28, 0.42, 0);
    controls.maxDistance = 8;
    controls.minDistance = 0.25;
    controlsRef.current = controls;

    // Studio lighting
    const hemi = new THREE.HemisphereLight("#c7d2fe", "#0f172a", 0.9);
    scene.add(hemi);

    const keyLight = new THREE.DirectionalLight("#f8fafc", 1.55);
    keyLight.position.set(2.5, 4.0, 2.2);
    keyLight.castShadow = true;
    keyLight.shadow.mapSize.set(1024, 1024);
    keyLight.shadow.camera.near = 0.2;
    keyLight.shadow.camera.far = 12;
    keyLight.shadow.camera.left = -2;
    keyLight.shadow.camera.right = 2;
    keyLight.shadow.camera.top = 2;
    keyLight.shadow.camera.bottom = -2;
    scene.add(keyLight);

    const rimLight = new THREE.DirectionalLight("#38bdf8", 0.65);
    rimLight.position.set(-2.5, 1.8, -2.0);
    scene.add(rimLight);

    // Subtle CAD floor grid
    const grid = new THREE.GridHelper(4, 40, 0x2c303a, 0x191c22);
    grid.position.y = -0.001;
    scene.add(grid);

    // ROS coordinate triad at origin: X=red (+X), Y=green (-Z in Three), Z=blue (+Y in Three)
    const triad = new THREE.Group();
    triad.add(new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), 0.2, 0xef4444, 0.035, 0.018));
    triad.add(new THREE.ArrowHelper(new THREE.Vector3(0, 0, -1), new THREE.Vector3(), 0.2, 0x22c55e, 0.035, 0.018));
    triad.add(new THREE.ArrowHelper(new THREE.Vector3(0, 1, 0), new THREE.Vector3(), 0.2, 0x3b82f6, 0.035, 0.018));
    scene.add(triad);

    // Dedicated scene layers
    const robotLayer = new THREE.Group();
    const ghostLayer = new THREE.Group();
    const workspaceLayer = new THREE.Group();
    const sceneObjectsLayer = new THREE.Group();
    const ellipsoidLayer = new THREE.Group();
    const waypointLayer = new THREE.Group();
    scene.add(sceneObjectsLayer, workspaceLayer, ghostLayer, robotLayer, ellipsoidLayer, waypointLayer);

    robotLayerRef.current = robotLayer;
    ghostLayerRef.current = ghostLayer;
    workspaceLayerRef.current = workspaceLayer;
    sceneObjectsLayerRef.current = sceneObjectsLayer;
    ellipsoidLayerRef.current = ellipsoidLayer;
    waypointLayerRef.current = waypointLayer;

    // 3D TransformControls for dragging scene obstacles directly in the viewport
    const tControls = new TransformControls(camera, renderer.domElement);
    tControls.setMode("translate");
    tControls.setSize(0.75);
    tControls.addEventListener("dragging-changed", (ev) => {
      const dragging = Boolean(ev.value);
      isDraggingObstacleRef.current = dragging;
      controls.enabled = !dragging;
      if (!dragging && tControls.object && selectedObsIdRef.current) {
        const pRos = threeToRosVec(tControls.object.position);
        onMoveObstacleRef.current(selectedObsIdRef.current, [
          Number(pRos[0].toFixed(3)),
          Number(pRos[1].toFixed(3)),
          Number(pRos[2].toFixed(3)),
        ]);
      }
    });
    scene.add(tControls.getHelper());
    transformControlsRef.current = tControls;

    // Click-to-IK / Pin Waypoint / Select Obstacle raycasting
    const raycaster = new THREE.Raycaster();
    raycaster.params.Points.threshold = 0.035;
    let pointerDownPos = { x: 0, y: 0 };

    const onPointerDown = (e: PointerEvent) => {
      pointerDownPos = { x: e.clientX, y: e.clientY };
    };

    const onPointerUp = (e: PointerEvent) => {
      if (isDraggingObstacleRef.current) return;
      const dx = e.clientX - pointerDownPos.x;
      const dy = e.clientY - pointerDownPos.y;
      if (Math.hypot(dx, dy) > 5) return; // was an orbit drag

      const rect = renderer.domElement.getBoundingClientRect();
      const mouse = new THREE.Vector2(
        ((e.clientX - rect.left) / rect.width) * 2 - 1,
        -((e.clientY - rect.top) / rect.height) * 2 + 1
      );
      raycaster.setFromCamera(mouse, camera);

      const obsObjs = Array.from(obstacleMeshMapRef.current.values());
      if (obsObjs.length > 0 && interactionModeRef.current !== "waypoint") {
        const obsHits = raycaster.intersectObjects(obsObjs, true);
        if (obsHits.length > 0) {
          let cur: THREE.Object3D | null = obsHits[0].object;
          while (cur && !cur.userData?.obstacleId) cur = cur.parent;
          if (cur?.userData?.obstacleId) {
            onSelectObstacleRef.current(cur.userData.obstacleId);
            return;
          }
        }
      }

      if (!clickToIkRef.current && interactionModeRef.current !== "waypoint") return;

      const hits = raycaster.intersectObjects(clickableTargetsRef.current, true);
      if (hits.length > 0) {
        const ptRos = threeToRosVec(hits[0].point);
        if (interactionModeRef.current === "waypoint") {
          onAddWaypointRef.current(ptRos);
        } else {
          onSelectRef.current(ptRos);
        }
      } else if (interactionModeRef.current === "waypoint") {
        const plane = new THREE.Plane(new THREE.Vector3(0, 1, 0), -0.25);
        const pt = new THREE.Vector3();
        if (raycaster.ray.intersectPlane(plane, pt)) {
          onAddWaypointRef.current(threeToRosVec(pt));
        }
      }
    };

    renderer.domElement.addEventListener("pointerdown", onPointerDown);
    renderer.domElement.addEventListener("pointerup", onPointerUp);

    // ResizeObserver
    const ro = new ResizeObserver(() => {
      if (!container) return;
      const w = container.clientWidth;
      const h = Math.max(1, container.clientHeight);
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
      renderer.setSize(w, h);
    });
    ro.observe(container);

    let animId = 0;
    const animate = () => {
      animId = requestAnimationFrame(animate);
      controls.update();
      renderer.render(scene, camera);
    };
    animate();

    return () => {
      cancelAnimationFrame(animId);
      ro.disconnect();
      renderer.domElement.removeEventListener("pointerdown", onPointerDown);
      renderer.domElement.removeEventListener("pointerup", onPointerUp);
      tControls.detach();
      tControls.dispose();
      controls.dispose();
      renderer.dispose();
      if (renderer.domElement.parentNode === container) {
        container.removeChild(renderer.domElement);
      }
    };
  }, []);

  // 2. Update Active Robot + Manipulability Ellipsoid
  useEffect(() => {
    const rLayer = robotLayerRef.current;
    const eLayer = ellipsoidLayerRef.current;
    if (!rLayer || !eLayer) return;

    while (rLayer.children.length) {
      const c = rLayer.children[0];
      rLayer.remove(c);
      disposeObject3D(c);
    }
    while (eLayer.children.length) {
      const c = eLayer.children[0];
      eLayer.remove(c);
      disposeObject3D(c);
    }

    const { group, fk } = createRobotGroup(robot, jointAngles, mount, {
      onMeshReady: () => setMeshVersion((v) => v + 1),
    });
    rLayer.add(group);

    if (showEllipsoid) {
      const ell = computeManipulabilityEllipsoid(fk);
      const tcpThree = rosToThreeVec(fk.tcpPosition);
      const maxAxis = Math.max(0.01, ell.radii[0]);
      // Preserve true singular-value aspect ratios (radii[0]:radii[1]:radii[2])
      const targetMaxVis = Math.min(0.24, Math.max(0.07, maxAxis * 0.2));
      const ratioScale = targetMaxVis / maxAxis;
      const r0 = Math.max(0.014, ell.radii[0] * ratioScale);
      const r1 = Math.max(0.01, ell.radii[1] * ratioScale);
      const r2 = Math.max(0.008, ell.radii[2] * ratioScale);

      const sphereGeo = new THREE.SphereGeometry(1, 22, 16);
      const ellMat = new THREE.MeshStandardMaterial({
        color: ell.isotropy > 0.35 ? "#10b981" : ell.isotropy > 0.15 ? "#f59e0b" : "#ef4444",
        emissive: ell.isotropy > 0.35 ? "#10b981" : ell.isotropy > 0.15 ? "#f59e0b" : "#ef4444",
        emissiveIntensity: 0.28,
        transparent: true,
        opacity: 0.24,
        wireframe: false,
        depthWrite: false,
      });
      const wireMat = new THREE.MeshBasicMaterial({
        color: ell.isotropy > 0.35 ? "#34d399" : ell.isotropy > 0.15 ? "#fbbf24" : "#f87171",
        transparent: true,
        opacity: 0.45,
        wireframe: true,
      });

      const ax0 = rosToThreeVec(ell.axes[0]).normalize();
      const ax1 = rosToThreeVec(ell.axes[1]).normalize();
      const ax2 = new THREE.Vector3().crossVectors(ax0, ax1).normalize();
      const rotMat = new THREE.Matrix4().makeBasis(ax0, ax1, ax2);

      const ellGroup = new THREE.Group();
      ellGroup.position.copy(tcpThree);
      ellGroup.quaternion.setFromRotationMatrix(rotMat);
      ellGroup.scale.set(r0, r1, r2);
      ellGroup.add(new THREE.Mesh(sphereGeo, ellMat));
      ellGroup.add(new THREE.Mesh(sphereGeo.clone(), wireMat));
      eLayer.add(ellGroup);
    }

    // Direct 3D Visual Constraint Gizmos on the active tool0 TCP frame!
    const tcpThree = rosToThreeVec(fk.tcpPosition);
    const toolDirThree = rosToThreeVec(fk.toolAxis).normalize();

    // A. Approach Cone Gizmo around TCP when approach vector â_d is constrained
    const appAxis = getApproachAxis(task.approach);
    if (appAxis) {
      const targetDir = rosToThreeVec(appAxis).normalize();
      const coneH = 0.14;
      const halfAngleRad = Math.max(5, Math.min(82, task.approach.maxTiltDeg)) * DEG2RAD;
      const coneR = Math.min(0.24, Math.tan(halfAngleRad) * coneH);
      const coneGeo = new THREE.ConeGeometry(coneR, coneH, 28, 1, true);
      coneGeo.translate(0, -coneH * 0.5, 0);
      coneGeo.rotateX(Math.PI);
      const coneMesh = new THREE.Mesh(
        coneGeo,
        new THREE.MeshBasicMaterial({
          color: "#f59e0b",
          transparent: true,
          opacity: 0.18,
          side: THREE.DoubleSide,
          depthWrite: false,
        })
      );
      const rimGeo = new THREE.RingGeometry(Math.max(0.005, coneR - 0.004), coneR, 32);
      rimGeo.rotateX(Math.PI / 2);
      rimGeo.translate(0, coneH, 0);
      const rimMesh = new THREE.Mesh(
        rimGeo,
        new THREE.MeshBasicMaterial({
          color: "#fbbf24",
          transparent: true,
          opacity: 0.78,
          side: THREE.DoubleSide,
        })
      );
      const coneGroup = new THREE.Group();
      coneGroup.position.copy(tcpThree);
      coneGroup.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), targetDir);
      coneGroup.add(coneMesh, rimMesh);
      coneGroup.add(
        new THREE.ArrowHelper(
          new THREE.Vector3(0, 1, 0),
          new THREE.Vector3(0, 0, 0),
          coneH + 0.03,
          0xfbbf24,
          0.025,
          0.015
        )
      );
      eLayer.add(coneGroup);
    }

    // B. Glowing 3D Helical Spin Spiral wrapped directly around tool0 +Z shaft when Δθz > 0
    const reqRz = task.requiredEeRollDeg ?? 0;
    if (reqRz > 0) {
      const totalRad = reqRz * 2 * DEG2RAD;
      const spiralRadius = 0.052;
      const spiralLen = Math.min(0.11, 0.045 + (reqRz / 360) * 0.06);
      const segs = Math.max(24, Math.round((reqRz / 15) * 4));
      const pts: THREE.Vector3[] = [];
      for (let i = 0; i <= segs; i++) {
        const u = i / segs;
        const ang = (u - 0.5) * totalRad;
        const y = -spiralLen * 0.5 + u * spiralLen;
        pts.push(new THREE.Vector3(Math.cos(ang) * spiralRadius, y, Math.sin(ang) * spiralRadius));
      }
      const curve = new THREE.CatmullRomCurve3(pts);
      const tubeGeo = new THREE.TubeGeometry(curve, segs, 0.0042, 8, false);
      const tubeMat = new THREE.MeshStandardMaterial({
        color: "#38bdf8",
        emissive: "#0ea5e9",
        emissiveIntensity: 0.9,
        roughness: 0.25,
      });
      const spiralGroup = new THREE.Group();
      spiralGroup.position.copy(tcpThree).addScaledVector(toolDirThree, -0.02);
      spiralGroup.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), toolDirThree);
      spiralGroup.add(new THREE.Mesh(tubeGeo, tubeMat));

      const arrowHeadGeo = new THREE.ConeGeometry(0.011, 0.024, 10);
      const headMat = new THREE.MeshStandardMaterial({
        color: "#34d399",
        emissive: "#10b981",
        emissiveIntensity: 0.9,
      });
      const pEnd = pts[pts.length - 1];
      const tEnd = curve.getTangent(1).normalize();
      const headPos = new THREE.Mesh(arrowHeadGeo, headMat);
      headPos.position.copy(pEnd);
      headPos.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), tEnd);
      spiralGroup.add(headPos);

      const pStart = pts[0];
      const tStart = curve.getTangent(0).negate().normalize();
      const headNeg = new THREE.Mesh(arrowHeadGeo.clone(), headMat);
      headNeg.position.copy(pStart);
      headNeg.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), tStart);
      spiralGroup.add(headNeg);

      eLayer.add(spiralGroup);
    }

    // Render active click-to-IK marker if set
    if (ikTarget) {
      const mPos = rosToThreeVec(ikTarget);
      const ring = new THREE.Mesh(
        new THREE.OctahedronGeometry(0.022, 0),
        new THREE.MeshStandardMaterial({
          color: "#f43f5e",
          emissive: "#f43f5e",
          emissiveIntensity: 0.85,
        })
      );
      ring.position.copy(mPos);
      eLayer.add(ring);
    }
  }, [robot, mount, jointAngles, showEllipsoid, ikTarget, meshVersion, task.approach, task.requiredEeRollDeg]);

  // 3. Update Ghost Comparison Candidate Arm
  useEffect(() => {
    const gLayer = ghostLayerRef.current;
    if (!gLayer) return;

    while (gLayer.children.length) {
      const c = gLayer.children[0];
      gLayer.remove(c);
      disposeObject3D(c);
    }

    if (ghostCandidate && ghostRobot) {
      const { group } = createRobotGroup(ghostRobot, ghostRobot.homeAngles, ghostCandidate.mount, {
        ghost: true,
        ghostColor: "#c084fc",
        onMeshReady: () => setMeshVersion((v) => v + 1),
      });
      gLayer.add(group);
    }
  }, [ghostCandidate, ghostRobot, meshVersion]);

  // 4. Update Target Zone, Approach Arrow & Obstacles
  useEffect(() => {
    const sLayer = sceneObjectsLayerRef.current;
    if (!sLayer) return;

    while (sLayer.children.length) {
      const c = sLayer.children[0];
      sLayer.remove(c);
      disposeObject3D(c);
    }

    const clickTargets: THREE.Object3D[] = [];

    // Show the fixed cyan target box only in non-bubble modes so solved bubbles stay clean and unobstructed
    if (vizMode !== "bubbles") {
      const tz = task.targetZone;
      const tzCenter = rosToThreeVec(tz.center);
      let tzGeo: THREE.BufferGeometry;
      if (tz.shape === "cylinder") {
        tzGeo = new THREE.CylinderGeometry(tz.size[0] * 0.5, tz.size[0] * 0.5, Math.max(0.02, tz.size[2]), 32);
      } else {
        tzGeo = new THREE.BoxGeometry(tz.size[0], Math.max(0.015, tz.size[2]), tz.size[1]);
      }
      const tzMesh = new THREE.Mesh(
        tzGeo,
        new THREE.MeshStandardMaterial({
          color: "#38bdf8",
          emissive: "#0284c7",
          emissiveIntensity: 0.25,
          transparent: true,
          opacity: 0.14,
          depthWrite: false,
        })
      );
      tzMesh.position.copy(tzCenter);
      sLayer.add(tzMesh);
      clickTargets.push(tzMesh);

      const tzEdges = new THREE.LineSegments(
        new THREE.EdgesGeometry(tzGeo),
        new THREE.LineBasicMaterial({ color: "#38bdf8", transparent: true, opacity: 0.85 })
      );
      tzEdges.position.copy(tzCenter);
      sLayer.add(tzEdges);

      const appAxis = getApproachAxis(task.approach);
      if (appAxis) {
        const dirThree = rosToThreeVec(appAxis).normalize();
        const arrowOrigin = tzCenter.clone().addScaledVector(dirThree, -Math.max(0.16, tz.size[2] * 0.75));
        const appArrow = new THREE.ArrowHelper(dirThree, arrowOrigin, 0.16, 0xfbbf24, 0.04, 0.025);
        sLayer.add(appArrow);
      }
    }

    // Obstacles (clickable & draggable in 3D via TransformControls)
    obstacleMeshMapRef.current.clear();
    if (transformControlsRef.current) {
      transformControlsRef.current.detach();
    }
    if (showObstacles) {
      for (const obs of task.obstacles) {
        const geo = new THREE.BoxGeometry(obs.size[0], obs.size[2], obs.size[1]);
        const isTable = obs.kind === "table";
        const isSelected = obs.id === selectedObstacleId;
        const obsGroup = new THREE.Group();
        obsGroup.position.copy(rosToThreeVec(obs.center));
        obsGroup.userData.obstacleId = obs.id;

        const mat = new THREE.MeshStandardMaterial({
          color: isSelected ? "#1d4ed8" : isTable ? "#1e293b" : obs.kind === "ceiling" ? "#312e81" : "#7f1d1d",
          transparent: !isTable || isSelected,
          opacity: isSelected ? 0.55 : isTable ? 0.92 : 0.3,
          roughness: 0.65,
          metalness: 0.2,
          depthWrite: isTable && !isSelected,
        });
        const mesh = new THREE.Mesh(geo, mat);
        mesh.receiveShadow = isTable;
        obsGroup.add(mesh);

        const edge = new THREE.LineSegments(
          new THREE.EdgesGeometry(geo),
          new THREE.LineBasicMaterial({
            color: isSelected ? "#60a5fa" : isTable ? "#334155" : "#f87171",
            transparent: true,
            opacity: isSelected ? 1.0 : isTable ? 0.6 : 0.75,
          })
        );
        obsGroup.add(edge);
        sLayer.add(obsGroup);
        obstacleMeshMapRef.current.set(obs.id, obsGroup);

        if (isSelected && transformControlsRef.current) {
          transformControlsRef.current.attach(obsGroup);
        }
      }
    }

    // Cross-section visual slice plane indicator
    if (sliceAxis !== "none") {
      const planeGeo = new THREE.PlaneGeometry(2.2, 2.2);
      const planeMat = new THREE.MeshBasicMaterial({
        color: "#38bdf8",
        transparent: true,
        opacity: 0.07,
        side: THREE.DoubleSide,
        depthWrite: false,
      });
      const plane = new THREE.Mesh(planeGeo, planeMat);
      if (sliceAxis === "xy") {
        // Constant ROS Z = Three Y
        plane.rotation.x = -Math.PI / 2;
        plane.position.y = slicePosition;
      } else if (sliceAxis === "xz") {
        // Constant ROS Y = Three -Z
        plane.position.z = -slicePosition;
      } else if (sliceAxis === "yz") {
        // Constant ROS X = Three X
        plane.rotation.y = Math.PI / 2;
        plane.position.x = slicePosition;
      }
      sLayer.add(plane);
    }

    clickableTargetsRef.current = clickTargets;
  }, [task, showObstacles, sliceAxis, slicePosition, vizMode, selectedObstacleId]);

  // 4b. Render Pinned Must-Reach 3D Waypoints
  useEffect(() => {
    const wpLayer = waypointLayerRef.current;
    if (!wpLayer) return;
    while (wpLayer.children.length) {
      const c = wpLayer.children[0];
      wpLayer.remove(c);
      disposeObject3D(c);
    }
    for (const wp of waypoints) {
      const color = wp.feasible ? "#10b981" : wp.reachable ? "#f59e0b" : "#ef4444";
      const p3 = rosToThreeVec(wp.position);
      const marker = new THREE.Mesh(
        new THREE.OctahedronGeometry(0.026, 0),
        new THREE.MeshStandardMaterial({
          color,
          emissive: color,
          emissiveIntensity: 0.75,
        })
      );
      marker.position.copy(p3);
      wpLayer.add(marker);

      const halo = new THREE.Mesh(
        new THREE.RingGeometry(0.032, 0.04, 24),
        new THREE.MeshBasicMaterial({
          color,
          side: THREE.DoubleSide,
          transparent: true,
          opacity: 0.7,
        })
      );
      halo.position.copy(p3);
      halo.rotation.x = -Math.PI / 2;
      wpLayer.add(halo);
    }
  }, [waypoints]);

  // 5. Update 3D Solved Workspace Bubbles / Point Cloud / Voxels / Target Grid
  useEffect(() => {
    const wLayer = workspaceLayerRef.current;
    if (!wLayer) return;

    while (wLayer.children.length) {
      const c = wLayer.children[0];
      wLayer.remove(c);
      disposeObject3D(c);
    }

    if (!analysis) return;

    const inSlice = (p: Vec3): boolean => {
      if (sliceAxis === "none") return true;
      const coord = sliceAxis === "xy" ? p[2] : sliceAxis === "xz" ? p[1] : p[0];
      return Math.abs(coord - slicePosition) <= sliceThickness * 0.5;
    };

    // ==================== SOLVED 3D WORKSPACE BUBBLES MODE ====================
    if (vizMode === "bubbles" && solvedVolume) {
      const active = solvedVolume.shapes[bubbleShape];
      const reachColor = (pct: number): THREE.Color => {
        if (pct >= 90) return new THREE.Color("#10b981"); // emerald core (90-100%)
        if (pct >= 70) return new THREE.Color("#06b6d4"); // cyan (70-89%)
        if (pct >= 45) return new THREE.Color("#3b82f6"); // blue (45-69%)
        return new THREE.Color("#f59e0b"); // amber (<45%)
      };

      // Faint context cloud of the full reachable space
      const ctxFiltered = analysis.samples.filter((s) => inSlice(s.position));
      if (ctxFiltered.length > 0) {
        const pos = new Float32Array(ctxFiltered.length * 3);
        const col = new Float32Array(ctxFiltered.length * 3);
        ctxFiltered.forEach((s, i) => {
          const p3 = rosToThreeVec(s.position);
          pos[i * 3] = p3.x;
          pos[i * 3 + 1] = p3.y;
          pos[i * 3 + 2] = p3.z;
          const c = s.useful ? new THREE.Color("#34d399") : new THREE.Color("#475569");
          col[i * 3] = c.r;
          col[i * 3 + 1] = c.g;
          col[i * 3 + 2] = c.b;
        });
        const pGeo = new THREE.BufferGeometry();
        pGeo.setAttribute("position", new THREE.BufferAttribute(pos, 3));
        pGeo.setAttribute("color", new THREE.BufferAttribute(col, 3));
        const pts = new THREE.Points(
          pGeo,
          new THREE.PointsMaterial({
            size: 0.014,
            vertexColors: true,
            transparent: true,
            opacity: bubbleShape === "organic" ? 0.22 : 0.36,
            sizeAttenuation: true,
            depthWrite: false,
          })
        );
        wLayer.add(pts);
        clickableTargetsRef.current = [...clickableTargetsRef.current, pts];
      }

      if (bubbleShape === "organic") {
        // Freeform 3D Iso-Surface Bubble: smooth continuous arbitrary-shape contour (NOT spheres!)
        const isoMesh = buildFreeformIsoSurface(
          analysis.samples,
          solvedVolume.thresholdPct,
          { smoothingPasses: 3 }
        );
        if (isoMesh.indices.length > 0 && isoMesh.positions.length > 0) {
          const nVerts = isoMesh.positions.length / 3;
          const posThree = new Float32Array(isoMesh.positions.length);
          const colVerts = new Float32Array(isoMesh.positions.length);

          for (let i = 0; i < nVerts; i++) {
            const pRos: Vec3 = [
              isoMesh.positions[i * 3],
              isoMesh.positions[i * 3 + 1],
              isoMesh.positions[i * 3 + 2],
            ];
            const p3 = rosToThreeVec(pRos);
            posThree[i * 3] = p3.x;
            posThree[i * 3 + 1] = p3.y;
            posThree[i * 3 + 2] = p3.z;

            const c = reachColor(Math.max(solvedVolume.thresholdPct, isoMesh.values[i]));
            colVerts[i * 3] = c.r;
            colVerts[i * 3 + 1] = c.g;
            colVerts[i * 3 + 2] = c.b;
          }

          const geo = new THREE.BufferGeometry();
          geo.setAttribute("position", new THREE.BufferAttribute(posThree, 3));
          geo.setAttribute("color", new THREE.BufferAttribute(colVerts, 3));
          geo.setIndex(new THREE.BufferAttribute(isoMesh.indices, 1));
          geo.computeVertexNormals();

          // Optional Three.js clipping plane when cross-section slicer is active
          const clipPlanes: THREE.Plane[] = [];
          if (sliceAxis === "xy") {
            clipPlanes.push(
              new THREE.Plane(new THREE.Vector3(0, -1, 0), slicePosition + sliceThickness * 0.5),
              new THREE.Plane(new THREE.Vector3(0, 1, 0), -(slicePosition - sliceThickness * 0.5))
            );
          } else if (sliceAxis === "xz") {
            clipPlanes.push(
              new THREE.Plane(new THREE.Vector3(0, 0, 1), slicePosition + sliceThickness * 0.5),
              new THREE.Plane(new THREE.Vector3(0, 0, -1), -(slicePosition - sliceThickness * 0.5))
            );
          } else if (sliceAxis === "yz") {
            clipPlanes.push(
              new THREE.Plane(new THREE.Vector3(-1, 0, 0), slicePosition + sliceThickness * 0.5),
              new THREE.Plane(new THREE.Vector3(1, 0, 0), -(slicePosition - sliceThickness * 0.5))
            );
          }
          if (rendererRef.current) {
            rendererRef.current.localClippingEnabled = clipPlanes.length > 0;
          }

          const surfMat = new THREE.MeshPhysicalMaterial({
            vertexColors: true,
            transparent: true,
            opacity: 0.34,
            roughness: 0.16,
            metalness: 0.05,
            clearcoat: 0.9,
            clearcoatRoughness: 0.12,
            side: THREE.DoubleSide,
            depthWrite: false,
            clippingPlanes: clipPlanes,
          });
          const surfMesh = new THREE.Mesh(geo, surfMat);

          // Crisp subtle surface contour wireframe so 3D curvature reads clearly against dark background
          const contourMat = new THREE.MeshBasicMaterial({
            color: reachColor(solvedVolume.thresholdPct),
            transparent: true,
            opacity: 0.14,
            wireframe: true,
            depthWrite: false,
            clippingPlanes: clipPlanes,
          });
          const contourMesh = new THREE.Mesh(geo, contourMat);

          const isoGroup = new THREE.Group();
          isoGroup.add(surfMesh, contourMesh);
          wLayer.add(isoGroup);
          clickableTargetsRef.current = [...clickableTargetsRef.current, surfMesh];
        }
      } else if (active && active.volumeLiters > 0) {
        const bCol = reachColor(Math.max(solvedVolume.thresholdPct, active.achievedReachabilityPct));
        const bCenter = rosToThreeVec(active.center);
        const bubbleMat = new THREE.MeshPhysicalMaterial({
          color: bCol,
          emissive: bCol,
          emissiveIntensity: 0.22,
          transparent: true,
          opacity: 0.26,
          roughness: 0.15,
          metalness: 0.05,
          clearcoat: 0.8,
          side: THREE.DoubleSide,
          depthWrite: false,
        });
        const wireMat = new THREE.MeshBasicMaterial({
          color: bCol,
          transparent: true,
          opacity: 0.2,
          wireframe: true,
        });

        let bubbleObj: THREE.Object3D | null = null;

        if (bubbleShape === "sphere" && active.radius) {
          const geo = new THREE.SphereGeometry(active.radius, 36, 24);
          const g = new THREE.Group();
          g.position.copy(bCenter);
          g.add(new THREE.Mesh(geo, bubbleMat));
          g.add(new THREE.Mesh(new THREE.SphereGeometry(active.radius, 20, 14), wireMat));
          bubbleObj = g;
        } else if (bubbleShape === "ellipsoid" && active.radii && active.axes) {
          const g = new THREE.Group();
          g.position.copy(bCenter);
          const ax0 = rosToThreeVec(active.axes[0]).normalize();
          const ax1 = rosToThreeVec(active.axes[1]).normalize();
          const ax2 = new THREE.Vector3().crossVectors(ax0, ax1).normalize();
          const rotMat = new THREE.Matrix4().makeBasis(ax0, ax1, ax2);
          g.quaternion.setFromRotationMatrix(rotMat);
          g.scale.set(active.radii[0], active.radii[1], active.radii[2]);
          g.add(new THREE.Mesh(new THREE.SphereGeometry(1, 36, 24), bubbleMat));
          g.add(new THREE.Mesh(new THREE.SphereGeometry(1, 18, 14), wireMat));
          bubbleObj = g;
        } else if (bubbleShape === "cylinder" && active.radius && active.height) {
          const geo = new THREE.CylinderGeometry(active.radius, active.radius, active.height, 36, 1, false);
          const g = new THREE.Group();
          g.position.copy(bCenter);
          g.add(new THREE.Mesh(geo, bubbleMat));
          g.add(
            new THREE.LineSegments(
              new THREE.EdgesGeometry(geo),
              new THREE.LineBasicMaterial({ color: bCol, transparent: true, opacity: 0.85 })
            )
          );
          bubbleObj = g;
        } else if (bubbleShape === "cuboid" && active.size) {
          const geo = new THREE.BoxGeometry(active.size[0], active.size[2], active.size[1]);
          const g = new THREE.Group();
          g.position.copy(bCenter);
          g.add(new THREE.Mesh(geo, bubbleMat));
          g.add(
            new THREE.LineSegments(
              new THREE.EdgesGeometry(geo),
              new THREE.LineBasicMaterial({ color: bCol, transparent: true, opacity: 0.9 })
            )
          );
          bubbleObj = g;
        }

        if (bubbleObj) {
          wLayer.add(bubbleObj);
          clickableTargetsRef.current = [...clickableTargetsRef.current, bubbleObj];
        }
      }
      return;
    }

    // Render target zone IK grid spheres for non-bubble modes
    if (analysis.targetGrid.length > 0) {
      const sphereGeo = new THREE.SphereGeometry(vizMode === "target-grid" ? 0.017 : 0.011, 10, 8);
      const gridGroup = new THREE.Group();
      for (const g of analysis.targetGrid) {
        if (!inSlice(g.position) && vizMode !== "target-grid") continue;
        const color = g.useful
          ? "#10b981"
          : g.reachable
          ? "#f59e0b"
          : "#ef4444";
        const m = new THREE.Mesh(
          sphereGeo,
          new THREE.MeshStandardMaterial({
            color,
            emissive: color,
            emissiveIntensity: g.useful ? 0.55 : 0.35,
            transparent: true,
            opacity: vizMode === "target-grid" ? 0.95 : 0.8,
          })
        );
        m.position.copy(rosToThreeVec(g.position));
        gridGroup.add(m);
      }
      wLayer.add(gridGroup);
      clickableTargetsRef.current = [...clickableTargetsRef.current, gridGroup];
    }

    if (vizMode === "target-grid") return;

    const filtered = analysis.samples.filter((s) => inSlice(s.position));
    if (filtered.length === 0) return;

    if (vizMode === "voxels") {
      // Quantize useful + reachable samples into a crisp InstancedMesh voxel cloud
      const voxSize = Math.max(0.038, Math.min(0.075, robot.maxReachM * 0.068));
      const voxMap = new Map<string, { pos: Vec3; useful: boolean; manip: number }>();
      for (const s of filtered) {
        const kx = Math.round(s.position[0] / voxSize);
        const ky = Math.round(s.position[1] / voxSize);
        const kz = Math.round(s.position[2] / voxSize);
        const key = `${kx},${ky},${kz}`;
        const prev = voxMap.get(key);
        if (!prev || (s.useful && !prev.useful) || s.manipulabilityNorm > prev.manip) {
          voxMap.set(key, {
            pos: [kx * voxSize, ky * voxSize, kz * voxSize],
            useful: s.useful,
            manip: s.manipulabilityNorm,
          });
        }
      }
      const entries = Array.from(voxMap.values());
      const boxGeo = new THREE.BoxGeometry(voxSize * 0.86, voxSize * 0.86, voxSize * 0.86);
      const boxMat = new THREE.MeshStandardMaterial({
        transparent: true,
        opacity: 0.42,
        roughness: 0.35,
        metalness: 0.1,
        depthWrite: false,
      });
      const inst = new THREE.InstancedMesh(boxGeo, boxMat, entries.length);
      const dummy = new THREE.Object3D();

      entries.forEach((entry, i) => {
        dummy.position.copy(rosToThreeVec(entry.pos));
        dummy.updateMatrix();
        inst.setMatrixAt(i, dummy.matrix);
        const col = entry.useful
          ? heatColor(0.45 + entry.manip * 0.55)
          : new THREE.Color("#334155");
        inst.setColorAt(i, col);
      });
      inst.instanceMatrix.needsUpdate = true;
      if (inst.instanceColor) inst.instanceColor.needsUpdate = true;
      wLayer.add(inst);
      return;
    }

    // Point cloud rendering (useful / manipulability / torque / velocity / roll)
    const positions = new Float32Array(filtered.length * 3);
    const colors = new Float32Array(filtered.length * 3);
    const maxVRef =
      vizMode === "velocity"
        ? Math.max(0.2, ...filtered.map((s) => s.maxLinearSpeedMs))
        : 1;

    filtered.forEach((s, i) => {
      const p3 = rosToThreeVec(s.position);
      positions[i * 3] = p3.x;
      positions[i * 3 + 1] = p3.y;
      positions[i * 3 + 2] = p3.z;

      let c: THREE.Color;
      if (vizMode === "useful") {
        c = s.useful
          ? new THREE.Color("#10b981")
          : s.collisionFree && s.torqueFeasible
          ? new THREE.Color("#3b82f6")
          : new THREE.Color("#334155");
      } else if (vizMode === "roll") {
        const req = Math.max(180, task.requiredEeRollDeg || 180);
        if (!s.collisionFree || !s.torqueFeasible || !s.meetsApproach) {
          c = new THREE.Color("#272b34");
        } else if (s.achievableRollDeg >= req - 1) {
          c = new THREE.Color("#10b981");
        } else if (s.achievableRollDeg >= 180) {
          c = new THREE.Color("#38bdf8");
        } else if (s.achievableRollDeg >= 90) {
          c = new THREE.Color("#f59e0b");
        } else {
          c = new THREE.Color("#ef4444");
        }
      } else if (vizMode === "velocity") {
        if (!s.collisionFree) {
          c = new THREE.Color("#272b34");
        } else if (!s.velocityFeasible) {
          c = new THREE.Color("#ef4444");
        } else {
          c = heatColor(Math.min(1, s.maxLinearSpeedMs / maxVRef));
        }
      } else if (vizMode === "manipulability") {
        c = heatColor(s.manipulabilityNorm);
      } else {
        // torque mode
        c =
          s.torqueRatio <= 0.65
            ? new THREE.Color("#10b981")
            : s.torqueRatio <= 1.0
            ? new THREE.Color("#f59e0b")
            : new THREE.Color("#ef4444");
      }
      colors[i * 3] = c.r;
      colors[i * 3 + 1] = c.g;
      colors[i * 3 + 2] = c.b;
    });

    const pGeo = new THREE.BufferGeometry();
    pGeo.setAttribute("position", new THREE.BufferAttribute(positions, 3));
    pGeo.setAttribute("color", new THREE.BufferAttribute(colors, 3));

    const pMat = new THREE.PointsMaterial({
      size: sliceAxis === "none" ? 0.022 : 0.032,
      vertexColors: true,
      transparent: true,
      opacity: sliceAxis === "none" ? 0.72 : 0.92,
      sizeAttenuation: true,
      depthWrite: false,
    });

    const points = new THREE.Points(pGeo, pMat);
    wLayer.add(points);
    clickableTargetsRef.current = [...clickableTargetsRef.current, points];
  }, [analysis, solvedVolume, bubbleShape, vizMode, sliceAxis, slicePosition, sliceThickness, robot.maxReachM, task.requiredEeRollDeg]);

  return (
    <div
      ref={containerRef}
      className={`relative h-full w-full select-none ${
        clickToIkEnabled ? "cursor-crosshair" : "cursor-grab active:cursor-grabbing"
      }`}
    />
  );
}
