import type {
  ApproachMode,
  BubbleShape,
  ConfigCandidate,
  IKSolution,
  MountConfig,
  MountType,
  RobotCategory,
  RobotModel,
  SolvedShapeBubble,
  SolvedWorkspaceVolume,
  TaskConstraintSpec,
  Vec3,
  WorkspaceAnalysisResult,
} from "@/lib/kinematics";
import type {
  RosConfigCandidate,
  RosMountConfig,
  RosRobotInfo,
  RosSolveIkResponse,
  RosSolvedBubble,
  RosTaskConstraints,
  RosWorkspaceState,
} from "./client";

function toVec3(a: number[] | Float64Array | undefined, fb: Vec3 = [0, 0, 0]): Vec3 {
  if (!a || a.length < 3) return fb;
  return [Number(a[0]), Number(a[1]), Number(a[2])];
}

export function rosRobotToUiModel(r: RosRobotInfo): RobotModel {
  const dof = r.dof || r.joint_names.length;
  const activeJoints = Array.from({ length: dof }, (_, i) => ({
    name: r.joint_names[i] ?? `joint_${i + 1}`,
    type: "revolute" as const,
    parent: i === 0 ? r.base_link : `link_${i}`,
    child: `link_${i + 1}`,
    origin: { xyz: [0, 0, 0] as Vec3, rpy: [0, 0, 0] as Vec3 },
    axis: [0, 0, 1] as Vec3,
    limit: {
      lower: Number(r.joint_lower_rad?.[i] ?? -Math.PI),
      upper: Number(r.joint_upper_rad?.[i] ?? Math.PI),
      effort: Number(r.joint_effort_nm?.[i] ?? 50),
      velocity: Number(r.joint_velocity_rad_s?.[i] ?? 2),
    },
  }));
  return {
    id: r.id,
    name: r.name,
    manufacturer: r.manufacturer,
    category: (r.category as RobotCategory) || "industrial",
    dof,
    maxReachM: r.max_reach_m,
    payloadKg: r.payload_kg,
    weightKg: r.weight_kg,
    repeatabilityMm: r.repeatability_mm,
    description: r.description,
    tags: [],
    accentColor: r.accent_color || "#38bdf8",
    baseLink: r.base_link,
    tipLink: r.tip_link,
    links: {},
    joints: activeJoints,
    chainJoints: activeJoints,
    activeJoints,
    homeAngles: Array.from(r.home_angles_rad ?? [], Number),
    urdfXml: "",
  };
}

export function uiMountToRos(m: MountConfig): RosMountConfig {
  return {
    mount_type: m.type,
    label: m.label,
    base_position: [...m.basePosition],
    base_rpy: [...m.baseRpy],
    tcp_offset: [...m.tcpOffset],
    tcp_rpy: [...m.tcpRpy],
  };
}

export function rosMountToUi(m: RosMountConfig): MountConfig {
  return {
    type: (m.mount_type as MountType) || "tabletop",
    label: m.label || m.mount_type,
    basePosition: toVec3(m.base_position),
    baseRpy: toVec3(m.base_rpy),
    tcpOffset: toVec3(m.tcp_offset, [0, 0, 0.08]),
    tcpRpy: toVec3(m.tcp_rpy),
  };
}

export function uiTaskToRos(
  t: TaskConstraintSpec,
  minReachabilityPct: number,
  bubbleShape: BubbleShape
): RosTaskConstraints {
  return {
    approach_mode: t.approach.mode,
    approach_axis: [...t.approach.axis],
    max_tilt_deg: t.approach.maxTiltDeg,
    required_tool_z_spin_deg: t.requiredEeRollDeg ?? 0,
    payload_kg: t.payloadKg,
    min_manipulability: t.minManipulability,
    min_joint_margin: t.minJointMargin,
    torque_safety_factor: t.torqueSafetyFactor,
    min_reachability_pct: minReachabilityPct,
    bubble_shape: bubbleShape,
    enforce_single_branch: Boolean(t.enforceSingleBranch),
    max_linear_speed_ms: t.maxCartesianSpeedMs ?? 0,
    max_angular_speed_deg_s: t.maxAngularSpeedDegS ?? 0,
    target_center: [...t.targetZone.center],
    target_size: [...t.targetZone.size],
    target_rpy: [...(t.targetZone.rpy ?? [0, 0, 0])],
    target_shape: t.targetZone.shape,
    obstacles: t.obstacles.map((o) => ({
      id: o.id,
      label: o.label,
      kind: o.kind,
      center: [...o.center],
      size: [...o.size],
    })),
    min_clearance_m: t.minClearanceM ?? 0,
  };
}

function rosBubbleToUi(b: RosSolvedBubble): SolvedShapeBubble {
  return {
    shape: (b.shape as BubbleShape) || "organic",
    label: b.label,
    center: toVec3(b.center),
    volumeLiters: Number(b.volume_liters.toFixed(1)),
    achievedReachabilityPct: Number(b.achieved_reachability_pct.toFixed(1)),
    sampleCount: b.sample_count,
    dimensionsLabel: b.dimensions_label,
    radius: b.radius,
    height: b.height,
    radii: toVec3(b.radii),
    size: toVec3(b.size),
  };
}

export function rosStateToUiAnalysis(st: RosWorkspaceState): {
  analysis: WorkspaceAnalysisResult;
  solvedVolume: SolvedWorkspaceVolume;
  mount: MountConfig;
  task: TaskConstraintSpec;
} {
  const mount = rosMountToUi(st.mount);
  const task: TaskConstraintSpec = {
    id: "ros-task",
    summary: st.brief_headline,
    targetZone: {
      label: "Target Zone",
      shape: (st.task.target_shape as "none" | "box" | "surface" | "cylinder") || "none",
      center: toVec3(st.task.target_center, [0.46, 0, 0.22]),
      size: toVec3(st.task.target_size, [0.42, 0.34, 0.16]),
      rpy: toVec3(st.task.target_rpy, [0, 0, 0]),
    },
    approach: {
      mode: (st.task.approach_mode as ApproachMode) || "any",
      axis: toVec3(st.task.approach_axis, [0, 0, -1]),
      maxTiltDeg: st.task.max_tilt_deg,
    },
    obstacles: (st.task.obstacles ?? []).map((o) => ({
      id: o.id,
      label: o.label,
      kind: (o.kind as "table" | "wall" | "ceiling" | "fixture" | "keepout") || "fixture",
      center: toVec3(o.center),
      size: toVec3(o.size, [0.2, 0.2, 0.2]),
    })),
    payloadKg: st.task.payload_kg,
    minManipulability: st.task.min_manipulability,
    minJointMargin: st.task.min_joint_margin,
    minClearanceM: st.task.min_clearance_m ?? 0,
    torqueSafetyFactor: st.task.torque_safety_factor,
    requiredEeRollDeg: st.task.required_tool_z_spin_deg,
    minReachabilityPct: st.task.min_reachability_pct,
    bubbleShape: (st.task.bubble_shape as BubbleShape) || "organic",
    enforceSingleBranch: st.task.enforce_single_branch,
    maxCartesianSpeedMs: st.task.max_linear_speed_ms,
    maxAngularSpeedDegS: st.task.max_angular_speed_deg_s,
  };

  const emptyBubble = (shape: BubbleShape): SolvedShapeBubble => ({
    shape,
    label: shape,
    center: [0, 0, 0],
    volumeLiters: 0,
    achievedReachabilityPct: 0,
    sampleCount: 0,
    dimensionsLabel: "No feasible core",
  });

  const shapes: Record<BubbleShape, SolvedShapeBubble> = {
    organic: emptyBubble("organic"),
    sphere: emptyBubble("sphere"),
    ellipsoid: emptyBubble("ellipsoid"),
    cylinder: emptyBubble("cylinder"),
    cuboid: emptyBubble("cuboid"),
  };
  for (const sb of st.shape_bubbles ?? []) {
    const mapped = rosBubbleToUi(sb);
    shapes[mapped.shape] = mapped;
  }
  const activeShape = (st.active_bubble?.shape as BubbleShape) || "organic";
  const active = st.active_bubble ? rosBubbleToUi(st.active_bubble) : shapes[activeShape];

  const volumeCurve: Array<{ thresholdPct: number; volumeLiters: number }> = [];
  const thrArr = Array.from(st.curve_thresholds ?? [], Number);
  const volArr = Array.from(st.curve_volumes_liters ?? [], Number);
  for (let i = 0; i < Math.min(thrArr.length, volArr.length); i++) {
    volumeCurve.push({
      thresholdPct: Math.round(thrArr[i]),
      volumeLiters: Number(volArr[i].toFixed(1)),
    });
  }

  const solvedVolume: SolvedWorkspaceVolume = {
    thresholdPct: Math.round(st.task.min_reachability_pct),
    activeShape,
    active,
    shapes,
    qualifyingVoxels: [],
    allVoxels: [],
    volumeCurve,
    recommendedPoseTarget: null,
  };

  const m = st.metrics;
  const analysis: WorkspaceAnalysisResult = {
    robotId: st.active_robot.id,
    robotName: st.active_robot.name,
    mount,
    task,
    samples: [],
    targetGrid: [],
    solvedVolume,
    maxRawManipulability: 1,
    computeTimeMs: m.compute_time_ms,
    metrics: {
      totalReachableVolumeLiters: Number(m.total_reachable_volume_liters.toFixed(1)),
      usefulVolumeLiters: Number(m.useful_volume_liters.toFixed(1)),
      usefulFractionPct: Number(m.useful_fraction_pct.toFixed(1)),
      targetCoveragePct: Number(m.target_coverage_pct.toFixed(1)),
      targetReachOnlyPct: Number(m.target_reach_only_pct.toFixed(1)),
      meanManipulability: Number(m.mean_manipulability.toFixed(4)),
      meanManipulabilityNorm: Number(m.mean_manipulability_norm.toFixed(3)),
      meanIsotropy: Number(m.mean_isotropy.toFixed(3)),
      maxReachRadiusM: Number(m.max_reach_radius_m.toFixed(3)),
      minReachRadiusM: 0,
      boundingBox: { min: [-1, -1, 0], max: [1, 1, 1] },
      torqueFeasiblePct: Number(m.torque_feasible_pct.toFixed(1)),
      maxTorqueUtilizationPct: Number(m.max_torque_utilization_pct.toFixed(1)),
      collisionFreePct: Number(m.collision_free_pct.toFixed(1)),
      approachPassPct: Number(m.approach_pass_pct.toFixed(1)),
      rollPassPct: Number(m.roll_pass_pct.toFixed(1)),
      meanAchievableRollDeg: Number(m.mean_achievable_roll_deg.toFixed(1)),
      maxAchievableRollDeg: Number(m.max_achievable_roll_deg.toFixed(1)),
      velocityFeasiblePct: Number(m.velocity_feasible_pct.toFixed(1)),
      meanMaxLinearSpeedMs: Number(m.mean_max_linear_speed_ms.toFixed(2)),
      meanMaxAngularSpeedDegS: Math.round(m.mean_max_angular_speed_deg_s),
      meanClearanceM: Number((m.mean_clearance_m ?? 0).toFixed(3)),
      minClearanceM: Number((m.min_clearance_m ?? 0).toFixed(3)),
      meanScaledManipulability: Number((m.mean_scaled_manipulability ?? 0).toFixed(4)),
      meanReachScore: Number((m.mean_reach_score ?? 0).toFixed(3)),
      singleBranchContinuous: m.single_branch_continuous,
      blockedByVelocityCount: m.blocked_by_velocity_count,
      blockedByBranchFlipCount: m.blocked_by_branch_flip_count,
      jointUtilization: (m.joint_utilization ?? []).map((ju) => ({
        name: ju.name,
        lowerDeg: Number(ju.lower_deg.toFixed(1)),
        upperDeg: Number(ju.upper_deg.toFixed(1)),
        usedMinDeg: Number(ju.used_min_deg.toFixed(1)),
        usedMaxDeg: Number(ju.used_max_deg.toFixed(1)),
        utilizationPct: Number(ju.utilization_pct.toFixed(1)),
        peakTorqueNm: Number(ju.peak_torque_nm.toFixed(2)),
        effortLimitNm: Number(ju.effort_limit_nm.toFixed(1)),
        torquePct: Number(ju.torque_pct.toFixed(1)),
      })),
      manipulabilityHistogram: [
        { bin: "0–20%", count: 0 },
        { bin: "20–40%", count: 0 },
        { bin: "40–60%", count: 0 },
        { bin: "60–80%", count: 0 },
        { bin: "80–100%", count: 0 },
      ],
      bottlenecks: [...(m.bottlenecks ?? [])],
      verdict: (m.verdict as "optimal" | "viable" | "marginal" | "infeasible") || "infeasible",
    },
  };

  return { analysis, solvedVolume, mount, task };
}

export function rosIkToUi(resp: RosSolveIkResponse): IKSolution {
  return {
    success: resp.success,
    jointAngles: Array.from(resp.joint_positions ?? [], Number),
    positionErrorM: resp.position_error_m,
    orientationErrorDeg: resp.orientation_error_deg,
    iterations: 1,
    fk: {
      linkPoses: {},
      chainPositions: [],
      jointPoses: [],
      tcpMatrix: [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1],
      tcpPosition: [0, 0, 0],
      toolAxis: [0, 0, 1],
    },
    ellipsoid: {
      axes: [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
      radii: [0.1, 0.1, 0.1],
      yoshikawa: resp.manipulability,
      isotropy: resp.isotropy,
    },
    torquesNm: Array.from(resp.joint_torques_nm ?? [], Number),
    maxTorqueRatio: resp.max_torque_ratio,
    collisionFree: resp.collision_free,
    collidingObstacle: resp.colliding_object || undefined,
    achievableRollDeg: resp.achievable_spin_deg,
    maxLinearSpeedMs: resp.max_linear_speed_ms,
    maxAngularSpeedDegS: resp.max_angular_speed_deg_s,
  };
}

export function rosCandidateToUi(c: RosConfigCandidate): ConfigCandidate {
  return {
    id: c.id,
    title: c.title,
    subtitle: c.subtitle,
    rationale: c.rationale,
    robotId: c.robot_id,
    robotName: c.robot_name,
    category: (c.category as RobotCategory) || "industrial",
    mount: rosMountToUi(c.mount),
    score: c.score,
    targetCoveragePct: Number(c.target_coverage_pct.toFixed(1)),
    deltaCoveragePct: Number(c.delta_coverage_pct.toFixed(1)),
    meanManipulabilityNorm: c.mean_manipulability_norm,
    meanIsotropy: c.mean_isotropy,
    maxTorqueUtilizationPct: Number(c.max_torque_utilization_pct.toFixed(1)),
    usefulVolumeLiters: Number(c.useful_volume_liters.toFixed(1)),
    isCurrentArm: c.is_current_arm,
    verdict: (c.verdict as "optimal" | "viable" | "marginal" | "infeasible") || "infeasible",
    bottlenecks: [],
  };
}
