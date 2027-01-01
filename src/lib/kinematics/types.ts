export type Vec3 = [number, number, number];

/** Row-major 4x4 homogeneous transformation matrix (length 16). */
export type Mat4 = [
  number, number, number, number,
  number, number, number, number,
  number, number, number, number,
  number, number, number, number
];

export type RobotCategory = "industrial" | "medical" | "hobbyist" | "custom";

export type JointType = "revolute" | "continuous" | "prismatic" | "fixed";

export interface UrdfOrigin {
  xyz: Vec3;
  rpy: Vec3;
}

export interface UrdfGeometry {
  type: "box" | "cylinder" | "sphere" | "mesh";
  size?: Vec3; // box: [x, y, z]
  radius?: number; // cylinder / sphere
  length?: number; // cylinder
  filename?: string; // mesh path
  scale?: Vec3; // mesh scale
}

export interface UrdfVisual {
  origin: UrdfOrigin;
  geometry: UrdfGeometry;
  color?: string; // hex color like "#38bdf8"
}

export interface UrdfInertial {
  origin: UrdfOrigin;
  mass: number; // kg
}

export interface UrdfLink {
  name: string;
  visuals: UrdfVisual[];
  inertial?: UrdfInertial;
}

export interface UrdfJointLimit {
  lower: number;
  upper: number;
  effort: number; // N*m (or N for prismatic)
  velocity: number; // rad/s (or m/s)
}

export interface UrdfJoint {
  name: string;
  type: JointType;
  parent: string;
  child: string;
  origin: UrdfOrigin;
  axis: Vec3;
  limit: UrdfJointLimit;
}

export interface RobotModel {
  id: string;
  name: string;
  manufacturer: string;
  category: RobotCategory;
  dof: number;
  maxReachM: number;
  payloadKg: number;
  weightKg: number;
  repeatabilityMm: number;
  description: string;
  tags: string[];
  accentColor: string;
  baseLink: string;
  tipLink: string;
  links: Record<string, UrdfLink>;
  joints: UrdfJoint[];
  /** Ordered chain of joints from baseLink to tipLink (includes fixed joints in chain). */
  chainJoints: UrdfJoint[];
  /** Ordered actuated (non-fixed) joints along the primary kinematic chain. */
  activeJoints: UrdfJoint[];
  /** Home / neutral joint angles (radians / meters) for each active joint. */
  homeAngles: number[];
  /** Valid URDF XML representation of this robot. */
  urdfXml: string;
  /** Optional map of mesh filenames -> ArrayBuffer/Uint8Array (from .zip uploads). */
  meshBuffers?: Record<string, Uint8Array>;
}

export type MountType = "tabletop" | "pedestal" | "ceiling" | "wall" | "tilted";

export interface MountConfig {
  type: MountType;
  label: string;
  /** Base mount position in world Z-up coordinates (meters). */
  basePosition: Vec3;
  /** Base mount orientation [roll, pitch, yaw] in radians. */
  baseRpy: Vec3;
  /** Tool Center Point (TCP) offset in tip-link local frame (meters). */
  tcpOffset: Vec3;
  /** Tool Center Point (TCP) orientation offset [roll, pitch, yaw] in radians. */
  tcpRpy: Vec3;
}

export type ApproachMode =
  | "any"
  | "top-down"
  | "horizontal-x"
  | "horizontal-neg-x"
  | "horizontal-y"
  | "horizontal-neg-y"
  | "bottom-up"
  | "custom";

export interface ApproachConstraint {
  mode: ApproachMode;
  /** Desired unit vector of TCP Z-axis in world frame (used when mode === 'custom' or derived). */
  axis: Vec3;
  /** Allowed angular deviation from desired approach axis in degrees (0-180). */
  maxTiltDeg: number;
}

export interface TargetZone {
  label: string;
  shape: "none" | "box" | "surface" | "cylinder";
  /** Center in world Z-up meters. */
  center: Vec3;
  /** Full extents [dx, dy, dz] in meters (for cylinder: dx=diameter, dy=diameter, dz=height). */
  size: Vec3;
  /** Orientation [roll, pitch, yaw] in radians. */
  rpy?: Vec3;
}

export interface ObstacleBox {
  id: string;
  label: string;
  kind: "table" | "wall" | "ceiling" | "fixture" | "keepout";
  center: Vec3;
  size: Vec3;
}

export type BubbleShape = "organic" | "sphere" | "ellipsoid" | "cylinder" | "cuboid";

export interface TaskConstraintSpec {
  id: string;
  summary: string;
  targetZone: TargetZone;
  approach: ApproachConstraint;
  obstacles: ObstacleBox[];
  payloadKg: number;
  /** Minimum normalized manipulability (0..1) to count as dexterous. */
  minManipulability: number;
  /** Minimum joint margin (0..0.4) away from hard stops. */
  minJointMargin: number;
  /** Minimum signed Coal obstacle clearance margin (meters). 0 disables extra buffer. */
  minClearanceM?: number;
  /** Torque safety factor (e.g. 1.2 means stay under 83% of rated joint torque). */
  torqueSafetyFactor: number;
  /**
   * Required continuous end-effector roll half-range around the TCP +Z tool axis (±deg).
   * Example: 270 requires a continuous 540° uninterrupted roll sweep [-270°, +270°]
   * without hitting joint limits or colliding. 0 disables the roll constraint.
   */
  requiredEeRollDeg?: number;
  /**
   * Minimum fraction (0..100%) of points inside the solved useful workspace bubble
   * that must pass all constraints. Sliding 0 -> 100 shrinks the solved bubble and volume.
   */
  minReachabilityPct?: number;
  /** Geometry shape used by the useful workspace volume solver and 3D bubble visualizer. */
  bubbleShape?: BubbleShape;
  /**
   * When true, solves a strictly single-branch (aspect-connected) continuous workspace
   * via warm-started 6-connected BFS flood-fill from one seed configuration — guaranteeing
   * adjacent points never require elbow-up/elbow-down flips or velocity spikes.
   */
  enforceSingleBranch?: boolean;
  /** Required guaranteed translational TCP speed in every direction (m/s). 0 disables linear speed check. */
  maxCartesianSpeedMs?: number;
  /** Required guaranteed rotational TCP speed in every direction (deg/s). 0 disables angular speed check. */
  maxAngularSpeedDegS?: number;
}

export interface LinkPose {
  name: string;
  matrix: Mat4;
  position: Vec3;
}

export interface JointPose {
  name: string;
  position: Vec3;
  axisWorld: Vec3;
  type: JointType;
  angle: number;
}

export interface ForwardKinematicsResult {
  linkPoses: Record<string, LinkPose>;
  chainPositions: Vec3[];
  jointPoses: JointPose[];
  tcpMatrix: Mat4;
  tcpPosition: Vec3;
  /** Unit vector of TCP local +Z axis in world frame (tool pointing direction). */
  toolAxis: Vec3;
}

export interface ManipulabilityEllipsoid {
  /** Principal axes (3 unit vectors in world frame). */
  axes: [Vec3, Vec3, Vec3];
  /** Semi-axis lengths (singular values of translational Jacobian). */
  radii: Vec3;
  /** Yoshikawa translational manipulability sqrt(det(Jv * Jv^T)). */
  yoshikawa: number;
  /** Inverse condition number (sigma_min / sigma_max) in [0, 1]. */
  isotropy: number;
}

export interface IKSolution {
  success: boolean;
  jointAngles: number[];
  positionErrorM: number;
  orientationErrorDeg: number;
  iterations: number;
  fk: ForwardKinematicsResult;
  ellipsoid: ManipulabilityEllipsoid;
  torquesNm: number[];
  maxTorqueRatio: number;
  collisionFree: boolean;
  collidingObstacle?: string;
  /** Achievable continuous symmetric roll half-range (±deg) around TCP +Z axis from this pose. */
  achievableRollDeg?: number;
  /** Total continuous uninterrupted roll sweep span (deg) around TCP +Z axis. */
  rollSpanDeg?: number;
  /** Guaranteed worst-case linear TCP speed (m/s) within URDF joint velocity limits. */
  maxLinearSpeedMs?: number;
  /** Guaranteed worst-case angular TCP speed (deg/s) within URDF joint velocity limits. */
  maxAngularSpeedDegS?: number;
}

export interface WorkspaceSample {
  position: Vec3;
  toolAxis: Vec3;
  jointAngles: number[];
  manipulability: number;
  manipulabilityNorm: number;
  isotropy: number;
  torqueRatio: number;
  jointMargin: number;
  achievableRollDeg: number;
  maxLinearSpeedMs: number;
  maxAngularSpeedDegS: number;
  inTargetZone: boolean;
  meetsApproach: boolean;
  meetsRoll: boolean;
  velocityFeasible: boolean;
  collisionFree: boolean;
  torqueFeasible: boolean;
  dexterous: boolean;
  useful: boolean;
}

export interface TargetGridPoint {
  position: Vec3;
  reachable: boolean;
  useful: boolean;
  meetsApproach: boolean;
  meetsRoll: boolean;
  velocityFeasible: boolean;
  collisionFree: boolean;
  torqueFeasible: boolean;
  dexterous: boolean;
  manipulability: number;
  manipulabilityNorm: number;
  isotropy: number;
  torqueRatio: number;
  achievableRollDeg: number;
  rollSpanDeg: number;
  maxLinearSpeedMs: number;
  maxAngularSpeedDegS: number;
  jointAngles?: number[];
  failureReason?: string;
}

export interface JointUtilizationStat {
  name: string;
  lowerDeg: number;
  upperDeg: number;
  usedMinDeg: number;
  usedMaxDeg: number;
  utilizationPct: number;
  peakTorqueNm: number;
  effortLimitNm: number;
  torquePct: number;
}

export interface WorkspaceMetrics {
  totalReachableVolumeLiters: number;
  usefulVolumeLiters: number;
  usefulFractionPct: number;
  targetCoveragePct: number;
  targetReachOnlyPct: number;
  meanManipulability: number;
  meanManipulabilityNorm: number;
  meanIsotropy: number;
  maxReachRadiusM: number;
  minReachRadiusM: number;
  boundingBox: { min: Vec3; max: Vec3 };
  torqueFeasiblePct: number;
  maxTorqueUtilizationPct: number;
  collisionFreePct: number;
  approachPassPct: number;
  rollPassPct: number;
  meanAchievableRollDeg: number;
  maxAchievableRollDeg: number;
  velocityFeasiblePct: number;
  meanMaxLinearSpeedMs: number;
  meanMaxAngularSpeedDegS: number;
  singleBranchContinuous: boolean;
  blockedByVelocityCount?: number;
  blockedByBranchFlipCount?: number;
  meanClearanceM?: number;
  minClearanceM?: number;
  meanScaledManipulability?: number;
  meanReachScore?: number;
  jointUtilization: JointUtilizationStat[];
  manipulabilityHistogram: Array<{ bin: string; count: number }>;
  bottlenecks: string[];
  verdict: "optimal" | "viable" | "marginal" | "infeasible";
}

export interface WorkspaceVoxelCell {
  center: Vec3;
  size: number;
  totalCount: number;
  usefulCount: number;
  /** Smoothed local reachability percentage (0..100) in this 3D neighborhood. */
  reachabilityPct: number;
  meanRollDeg: number;
  meanManip: number;
}

export interface SolvedShapeBubble {
  shape: BubbleShape;
  label: string;
  /** Center of the solved useful bubble in ROS Z-up world meters. */
  center: Vec3;
  /** Analytical or voxel volume in Liters (1 L = 0.001 m^3). */
  volumeLiters: number;
  /** Actual achieved fraction (0..100%) of sampled points inside this bubble that pass all constraints. */
  achievedReachabilityPct: number;
  /** Number of sampled points inside the solved bubble. */
  sampleCount: number;
  /** Human-readable dimensions string (e.g. "Ø 52 cm" or "44 × 32 × 28 cm"). */
  dimensionsLabel: string;
  /** Shape-specific geometry parameters in ROS Z-up meters. */
  radius?: number; // sphere, cylinder
  height?: number; // cylinder
  radii?: Vec3; // ellipsoid semi-axes [rx, ry, rz]
  axes?: [Vec3, Vec3, Vec3]; // ellipsoid principal axes (world Z-up unit vectors)
  size?: Vec3; // cuboid extents [dx, dy, dz]
}

export interface SolvedWorkspaceVolume {
  thresholdPct: number;
  activeShape: BubbleShape;
  active: SolvedShapeBubble;
  shapes: Record<BubbleShape, SolvedShapeBubble>;
  /** All spatial voxels with reachabilityPct >= thresholdPct (used for Organic Bubble rendering). */
  qualifyingVoxels: WorkspaceVoxelCell[];
  /** All occupied reachable voxels (for concentric outer shell comparison). */
  allVoxels: WorkspaceVoxelCell[];
  /** Volume-vs-Reachability curve sampled at [0, 20, 40, 60, 80, 90, 100]%. */
  volumeCurve: Array<{ thresholdPct: number; volumeLiters: number }>;
  /** Suggested 3D point inside the solved workspace to pose the robot arm. */
  recommendedPoseTarget: Vec3 | null;
}

export interface WorkspaceAnalysisResult {
  robotId: string;
  robotName: string;
  mount: MountConfig;
  task: TaskConstraintSpec;
  samples: WorkspaceSample[];
  targetGrid: TargetGridPoint[];
  metrics: WorkspaceMetrics;
  solvedVolume: SolvedWorkspaceVolume;
  maxRawManipulability: number;
  computeTimeMs: number;
}

export interface ConfigCandidate {
  id: string;
  title: string;
  subtitle: string;
  rationale: string;
  robotId: string;
  robotName: string;
  category: RobotCategory;
  mount: MountConfig;
  score: number;
  targetCoveragePct: number;
  deltaCoveragePct: number;
  meanManipulabilityNorm: number;
  meanIsotropy: number;
  maxTorqueUtilizationPct: number;
  usefulVolumeLiters: number;
  isCurrentArm: boolean;
  verdict: "optimal" | "viable" | "marginal" | "infeasible";
  bottlenecks: string[];
}

export const DEFAULT_MOUNT: MountConfig = {
  type: "tabletop",
  label: "Standard Tabletop (Origin)",
  basePosition: [0, 0, 0],
  baseRpy: [0, 0, 0],
  tcpOffset: [0, 0, 0.08],
  tcpRpy: [0, 0, 0],
};

export const DEFAULT_TASK: TaskConstraintSpec = {
  id: "default-pick-place",
  summary: "Tabletop pick-and-place over a 42×34 cm worktray with top-down approach and 1.2 kg payload",
  targetZone: {
    label: "Worktray Zone",
    shape: "box",
    center: [0.46, 0.0, 0.22],
    size: [0.42, 0.34, 0.16],
  },
  approach: {
    mode: "top-down",
    axis: [0, 0, -1],
    maxTiltDeg: 35,
  },
  obstacles: [
    {
      id: "worktable",
      label: "Workbench Surface",
      kind: "table",
      center: [0.25, 0, -0.025],
      size: [1.4, 1.2, 0.05],
    },
  ],
  payloadKg: 1.2,
  minManipulability: 0.12,
  minJointMargin: 0.03,
  torqueSafetyFactor: 1.15,
  requiredEeRollDeg: 0,
  minReachabilityPct: 80,
  bubbleShape: "organic",
  enforceSingleBranch: false,
  maxCartesianSpeedMs: 0,
  maxAngularSpeedDegS: 0,
};
