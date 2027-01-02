import { Session } from "zenoh-ros-web/zenoh";
import { createNode, QoS, type Node } from "zenoh-ros-web/ros";
import { registerMagicReachInterfaces } from "./definitions";

export interface RosRobotInfo {
  id: string;
  name: string;
  manufacturer: string;
  category: string;
  dof: number;
  max_reach_m: number;
  payload_kg: number;
  weight_kg: number;
  repeatability_mm: number;
  description: string;
  accent_color: string;
  base_link: string;
  tip_link: string;
  joint_names: string[];
  joint_lower_rad: number[] | Float64Array;
  joint_upper_rad: number[] | Float64Array;
  joint_velocity_rad_s: number[] | Float64Array;
  joint_effort_nm: number[] | Float64Array;
  home_angles_rad: number[] | Float64Array;
}

export interface RosMountConfig {
  mount_type: string;
  label: string;
  base_position: number[] | Float64Array;
  base_rpy: number[] | Float64Array;
  tcp_offset: number[] | Float64Array;
  tcp_rpy: number[] | Float64Array;
}

export interface RosObstacleBox {
  id: string;
  label: string;
  kind: string;
  center: number[] | Float64Array;
  size: number[] | Float64Array;
}

export interface RosTaskConstraints {
  approach_mode: string;
  approach_axis: number[] | Float64Array;
  max_tilt_deg: number;
  required_tool_z_spin_deg: number;
  payload_kg: number;
  min_manipulability: number;
  min_joint_margin: number;
  torque_safety_factor: number;
  min_reachability_pct: number;
  bubble_shape: string;
  enforce_single_branch: boolean;
  max_linear_speed_ms: number;
  max_angular_speed_deg_s: number;
  target_center: number[] | Float64Array;
  target_size: number[] | Float64Array;
  target_rpy: number[] | Float64Array;
  target_shape: string;
  obstacles: RosObstacleBox[];
  min_clearance_m: number;
}

export interface RosSolvedBubble {
  shape: string;
  label: string;
  center: number[] | Float64Array;
  volume_liters: number;
  achieved_reachability_pct: number;
  sample_count: number;
  dimensions_label: string;
  radius: number;
  height: number;
  radii: number[] | Float64Array;
  size: number[] | Float64Array;
}

export interface RosJointUtilization {
  name: string;
  lower_deg: number;
  upper_deg: number;
  used_min_deg: number;
  used_max_deg: number;
  utilization_pct: number;
  peak_torque_nm: number;
  effort_limit_nm: number;
  torque_pct: number;
}

export interface RosWorkspaceMetrics {
  verdict: string;
  total_reachable_volume_liters: number;
  useful_volume_liters: number;
  useful_fraction_pct: number;
  target_coverage_pct: number;
  target_reach_only_pct: number;
  mean_manipulability: number;
  mean_manipulability_norm: number;
  mean_isotropy: number;
  max_reach_radius_m: number;
  torque_feasible_pct: number;
  max_torque_utilization_pct: number;
  collision_free_pct: number;
  approach_pass_pct: number;
  roll_pass_pct: number;
  mean_achievable_roll_deg: number;
  max_achievable_roll_deg: number;
  velocity_feasible_pct: number;
  mean_max_linear_speed_ms: number;
  mean_max_angular_speed_deg_s: number;
  single_branch_continuous: boolean;
  blocked_by_velocity_count: number;
  blocked_by_branch_flip_count: number;
  compute_time_ms: number;
  bottlenecks: string[];
  joint_utilization: RosJointUtilization[];
  mean_clearance_m: number;
  min_clearance_m: number;
  mean_scaled_manipulability: number;
  mean_reach_score: number;
}

export interface RosVolumeTourInfo {
  volume_id: number;
  label: string;
  total_samples: number;
  tour_points: number;
  estimated_volume_liters: number;
  centroid: number[] | Float64Array;
}

export interface RosSolveProgress {
  active: boolean;
  done: boolean;
  progress_pct: number;
  phase: string;
  samples_done: number;
  samples_total: number;
  elapsed_ms: number;
  feasible_volume_liters: number;
}

export interface RosReplayStatus {
  playing: boolean;
  active_volume_index: number;
  total_volumes: number;
  volume_label: string;
  current_point: number;
  total_points: number;
}

export interface RosWorkpieceResult {
  success: boolean;
  message: string;
  name: string;
  vertex_count: number;
  triangle_count: number;
  target_count: number;
  reachable_count: number;
  feasible_count: number;
  coverage_pct: number;
  mean_reach_score: number;
  mean_clearance_m: number;
  compute_time_ms: number;
  note: string;
}

export interface RosWorkpieceStatus {
  active: boolean;
  name: string;
  preset_id: string;
  position: [number, number, number];
  rpy: [number, number, number];
  scale: number;
  vertex_count: number;
  triangle_count: number;
  target_count: number;
  reachable_count: number;
  feasible_count: number;
  coverage_pct: number;
  mean_reach_score: number;
  mean_clearance_m: number;
  compute_time_ms: number;
  note: string;
}

export interface RosBasePlacementResult {
  success: boolean;
  message: string;
  best_position: number[] | Float64Array;
  best_yaw_rad: number;
  best_coverage_pct: number;
  best_score: number;
  current_coverage_pct: number;
  gain_pct: number;
  cell_size_m: number;
  valid_cells: number;
  total_cells: number;
  compute_time_ms: number;
}

export interface RosExportMapResult {
  success: boolean;
  message: string;
  filename: string;
  mime_type: string;
  content: string;
}

export interface RosWorkspaceState {
  active_robot: RosRobotInfo;
  mount: RosMountConfig;
  task: RosTaskConstraints;
  metrics: RosWorkspaceMetrics;
  active_bubble: RosSolvedBubble;
  shape_bubbles: RosSolvedBubble[];
  curve_thresholds: number[] | Float64Array;
  curve_volumes_liters: number[] | Float64Array;
  volume_tours: RosVolumeTourInfo[];
  workspace_solved: boolean;
  live_collision_free: boolean;
  live_colliding_object: string;
  brief_decision: string;
  brief_headline: string;
  brief_diagnosis: string;
  brief_top_action: string;
}

export interface RosSolveIkResponse {
  success: boolean;
  collision_free: boolean;
  colliding_object: string;
  position_error_m: number;
  orientation_error_deg: number;
  manipulability: number;
  isotropy: number;
  max_torque_ratio: number;
  max_linear_speed_ms: number;
  max_angular_speed_deg_s: number;
  achievable_spin_deg: number;
  joint_positions: number[] | Float64Array;
  joint_torques_nm: number[] | Float64Array;
}

export interface RosConfigCandidate {
  id: string;
  title: string;
  subtitle: string;
  rationale: string;
  robot_id: string;
  robot_name: string;
  category: string;
  mount: RosMountConfig;
  score: number;
  target_coverage_pct: number;
  delta_coverage_pct: number;
  mean_manipulability_norm: number;
  mean_isotropy: number;
  max_torque_utilization_pct: number;
  useful_volume_liters: number;
  is_current_arm: boolean;
  verdict: string;
}

export type RosConnectionState = "connecting" | "open" | "reconnecting" | "closed";

export interface RosWaypointMarkerInput {
  id: string;
  label: string;
  position: [number, number, number];
  reachable: boolean;
  feasible: boolean;
}

/**
 * First-class ROS 2 client over zenoh-ros-web communicating directly with
 * magicreach_workspace_node via rmw_zenohd (WebSocket CDR — zero HTTP bridge).
 */
export class MagicReachRosClient {
  private session: Session;
  private node: Node;
  private waypointPub: ReturnType<Node["createPublisher"]>;

  private constructor(session: Session, node: Node) {
    this.session = session;
    this.node = node;
    this.waypointPub = node.createPublisher(
      "/magicreach/waypoints",
      "visualization_msgs/msg/MarkerArray",
      { qos: QoS.transientLocal }
    );
  }

  static async connect(
    wsUrl: string,
    onState?: (s: RosConnectionState) => void
  ): Promise<MagicReachRosClient> {
    onState?.("connecting");
    const session = await Session.open(wsUrl);
    session.onState(({ state }) => {
      onState?.(state as RosConnectionState);
    });
    const node = createNode(session, { name: "magicreach_studio", namespace: "/ui" });
    registerMagicReachInterfaces(node);
    onState?.("open");
    return new MagicReachRosClient(session, node);
  }

  subscribeState(cb: (state: RosWorkspaceState) => void) {
    return this.node.createSubscription<RosWorkspaceState>(
      "/magicreach/state",
      "magicreach_interfaces/msg/WorkspaceState",
      (msg) => cb(msg),
      { qos: QoS.transientLocal }
    );
  }

  subscribeJointStates(cb: (js: { name: string[]; position: Float64Array; effort: Float64Array }) => void) {
    return this.node.createSubscription(
      "/joint_states",
      "sensor_msgs/msg/JointState",
      (msg) => {
        cb({
          name: [...msg.name],
          position: new Float64Array(msg.position),
          effort: new Float64Array(msg.effort),
        });
      }
    );
  }

  subscribeProgress(cb: (p: RosSolveProgress) => void) {
    return this.node.createSubscription<RosSolveProgress>(
      "/magicreach/solve_progress",
      "magicreach_interfaces/msg/SolveProgress",
      (msg) => cb(msg)
    );
  }

  subscribeReplayStatus(cb: (st: RosReplayStatus) => void) {
    return this.node.createSubscription<RosReplayStatus>(
      "/magicreach/replay_status",
      "magicreach_interfaces/msg/ReplayStatus",
      (msg) => cb(msg),
      { qos: QoS.transientLocal }
    );
  }

  subscribeWorkpieceStatus(cb: (st: RosWorkpieceStatus) => void) {
    return this.node.createSubscription<{ data: string }>(
      "/magicreach/workpiece_status",
      "std_msgs/msg/String",
      (msg) => {
        try {
          const parsed = JSON.parse(msg.data) as RosWorkpieceStatus;
          cb(parsed);
        } catch {
          // ignore malformed status payload
        }
      },
      { qos: QoS.transientLocal }
    );
  }

  async listRobots(): Promise<RosRobotInfo[]> {
    const client = this.node.createClient<Record<string, never>, { robots: RosRobotInfo[] }>(
      "/magicreach/list_robots",
      "magicreach_interfaces/srv/ListRobots"
    );
    try {
      await client.waitForService(5000);
      const res = await client.call({}, { timeoutMs: 5000 });
      return res.robots;
    } finally {
      client.close();
    }
  }

  async selectRobot(robotId: string, urdfXml = "", customName = "") {
    const client = this.node.createClient<
      { robot_id: string; urdf_xml: string; custom_name: string },
      { ok: boolean; message: string; robot: RosRobotInfo }
    >("/magicreach/select_robot", "magicreach_interfaces/srv/SelectRobot");
    try {
      await client.waitForService(5000);
      return await client.call(
        { robot_id: robotId, urdf_xml: urdfXml, custom_name: customName },
        { timeoutMs: 15000 }
      );
    } finally {
      client.close();
    }
  }

  async analyzeWorkspace(
    mount: RosMountConfig,
    task: RosTaskConstraints,
    sampleCount = 1400,
    previewOnly = false
  ) {
    const client = this.node.createClient<
      { mount: RosMountConfig; task: RosTaskConstraints; sample_count: number; preview_only: boolean },
      { ok: boolean; message: string; state: RosWorkspaceState }
    >("/magicreach/analyze_workspace", "magicreach_interfaces/srv/AnalyzeWorkspace");
    try {
      await client.waitForService(5000);
      return await client.call(
        { mount, task, sample_count: sampleCount, preview_only: previewOnly },
        { timeoutMs: previewOnly ? 5000 : 35000 }
      );
    } finally {
      client.close();
    }
  }

  async controlReplay(start: boolean, volumeIndex = -1, speed = 1.0) {
    const client = this.node.createClient<
      { start: boolean; volume_index: number; speed: number },
      { playing: boolean; volume_count: number; message: string }
    >("/magicreach/control_replay", "magicreach_interfaces/srv/ControlReplay");
    try {
      await client.waitForService(5000);
      return await client.call(
        { start, volume_index: volumeIndex, speed },
        { timeoutMs: 5000 }
      );
    } finally {
      client.close();
    }
  }

  async setSlice(axis: "none" | "xy" | "xz" | "yz", position: number) {
    const client = this.node.createClient<
      { axis: string; position: number },
      { ok: boolean }
    >("/magicreach/set_slice", "magicreach_interfaces/srv/SetSlice");
    try {
      await client.waitForService(5000);
      return await client.call({ axis, position }, { timeoutMs: 5000 });
    } finally {
      client.close();
    }
  }

  async analyzeWorkpiece(params: {
    preset_id?: string;
    custom_mesh_bytes?: string;
    filename?: string;
    position?: [number, number, number];
    rpy?: [number, number, number];
    scale?: number;
    target_count?: number;
    clear?: boolean;
  }): Promise<RosWorkpieceResult> {
    const client = this.node.createClient<
      {
        preset_id: string;
        custom_mesh_bytes: string;
        filename: string;
        position: [number, number, number];
        rpy: [number, number, number];
        scale: number;
        target_count: number;
        clear: boolean;
      },
      RosWorkpieceResult
    >("/magicreach/analyze_workpiece", "magicreach_interfaces/srv/AnalyzeWorkpiece");
    try {
      await client.waitForService(5000);
      return await client.call(
        {
          preset_id: params.preset_id ?? "curved-panel",
          custom_mesh_bytes: params.custom_mesh_bytes ?? "",
          filename: params.filename ?? "",
          position: params.position ?? [0.48, 0.0, 0.26],
          rpy: params.rpy ?? [0.0, 0.0, 0.0],
          scale: params.scale ?? 1.0,
          target_count: params.target_count ?? 140,
          clear: params.clear ?? false,
        },
        { timeoutMs: 30000 }
      );
    } finally {
      client.close();
    }
  }

  async computeBasePlacement(params: {
    grid_extent_m?: number;
    cell_size_m?: number;
    use_active_workpiece?: boolean;
    clear?: boolean;
  } = {}): Promise<RosBasePlacementResult> {
    const client = this.node.createClient<
      {
        grid_extent_m: number;
        cell_size_m: number;
        use_active_workpiece: boolean;
        clear: boolean;
      },
      RosBasePlacementResult
    >("/magicreach/compute_base_placement", "magicreach_interfaces/srv/ComputeBasePlacement");
    try {
      await client.waitForService(5000);
      return await client.call(
        {
          grid_extent_m: params.grid_extent_m ?? 0.0,
          cell_size_m: params.cell_size_m ?? 0.0,
          use_active_workpiece: params.use_active_workpiece ?? false,
          clear: params.clear ?? false,
        },
        { timeoutMs: 30000 }
      );
    } finally {
      client.close();
    }
  }

  async exportMap(format: "pcd" | "csv" | "ply" | "workpiece_ply"): Promise<RosExportMapResult> {
    const client = this.node.createClient<
      { format: string },
      RosExportMapResult
    >("/magicreach/export_map", "magicreach_interfaces/srv/ExportMap");
    try {
      await client.waitForService(5000);
      return await client.call({ format }, { timeoutMs: 15000 });
    } finally {
      client.close();
    }
  }

  async solveIk(
    target: [number, number, number],
    useCurrentSeed = true,
    applyToRobot = true
  ): Promise<RosSolveIkResponse> {
    const client = this.node.createClient<
      {
        target: { x: number; y: number; z: number };
        use_current_seed: boolean;
        apply_to_robot: boolean;
      },
      RosSolveIkResponse
    >("/magicreach/solve_ik", "magicreach_interfaces/srv/SolveIK");
    try {
      await client.waitForService(5000);
      return await client.call(
        {
          target: { x: target[0], y: target[1], z: target[2] },
          use_current_seed: useCurrentSeed,
          apply_to_robot: applyToRobot,
        },
        { timeoutMs: 10000 }
      );
    } finally {
      client.close();
    }
  }

  async optimizeConfig(includeOtherArms = true): Promise<RosConfigCandidate[]> {
    const client = this.node.createClient<
      { include_other_arms: boolean },
      { candidates: RosConfigCandidate[] }
    >("/magicreach/optimize_config", "magicreach_interfaces/srv/OptimizeConfig");
    try {
      await client.waitForService(5000);
      const res = await client.call({ include_other_arms: includeOtherArms }, { timeoutMs: 30000 });
      return res.candidates;
    } finally {
      client.close();
    }
  }

  async setJointState(positions: number[], resetHome = false) {
    const client = this.node.createClient<
      { positions: number[]; reset_home: boolean },
      { collision_free: boolean; colliding_object: string }
    >("/magicreach/set_joint_state", "magicreach_interfaces/srv/SetJointState");
    try {
      await client.waitForService(5000);
      return await client.call(
        { positions, reset_home: resetHome },
        { timeoutMs: 5000 }
      );
    } finally {
      client.close();
    }
  }

  publishWaypointMarkers(
    waypoints: RosWaypointMarkerInput[],
    datumPos: [number, number, number],
    datumLabel: string
  ) {
    const stamp = { sec: 0, nanosec: 0 };
    const header = { stamp, frame_id: "world" };
    const zeroRot = { x: 0, y: 0, z: 0, w: 1 };
    const zeroDur = { sec: 0, nanosec: 0 };
    const markers: Array<Record<string, unknown>> = [
      {
        header,
        ns: "waypoints",
        id: 0,
        type: 0,
        action: 3, // DELETEALL
        pose: { position: { x: 0, y: 0, z: 0 }, orientation: zeroRot },
        scale: { x: 1, y: 1, z: 1 },
        color: { r: 1, g: 1, b: 1, a: 1 },
        lifetime: zeroDur,
        frame_locked: false,
        points: [],
        colors: [],
        text: "",
        mesh_resource: "",
        mesh_use_embedded_materials: false,
      },
    ];

    if (waypoints.length > 0) {
      // Small cyan datum marker at Robot Base / World Origin + floating datum label
      markers.push({
        header,
        ns: "waypoint_datum",
        id: 1,
        type: 1, // CUBE
        action: 0, // ADD
        pose: {
          position: { x: datumPos[0], y: datumPos[1], z: datumPos[2] },
          orientation: zeroRot,
        },
        scale: { x: 0.036, y: 0.036, z: 0.036 },
        color: { r: 0.13, g: 0.83, b: 0.93, a: 0.95 },
        lifetime: zeroDur,
        frame_locked: false,
        points: [],
        colors: [],
        text: "",
        mesh_resource: "",
        mesh_use_embedded_materials: false,
      });

      markers.push({
        header,
        ns: "waypoint_datum_label",
        id: 2,
        type: 9, // TEXT_VIEW_FACING
        action: 0,
        pose: {
          position: { x: datumPos[0] - 0.16, y: datumPos[1], z: datumPos[2] + 0.05 },
          orientation: zeroRot,
        },
        scale: { x: 0.038, y: 0.038, z: 0.038 },
        color: { r: 0.40, g: 0.92, b: 0.98, a: 0.98 },
        lifetime: zeroDur,
        frame_locked: false,
        points: [],
        colors: [],
        text: datumLabel === "Base" ? "BASE DATUM (0,0,0)" : "WORLD ORIGIN (0,0,0)",
        mesh_resource: "",
        mesh_use_embedded_materials: false,
      });

      const fmtSign = (v: number) => `${v >= 0 ? "+" : ""}${v.toFixed(2)}`;

      waypoints.forEach((wp, idx) => {
        const dx = wp.position[0] - datumPos[0];
        const dy = wp.position[1] - datumPos[1];
        const dz = wp.position[2] - datumPos[2];
        const dist = Math.hypot(dx, dy, dz);

        // Distinct vibrant colors: Magenta/Fuchsia (feasible), Amber (constraint fail), Crimson (unreachable)
        const col = wp.feasible
          ? { r: 0.91, g: 0.47, b: 0.98, a: 0.98 }
          : wp.reachable
          ? { r: 0.98, g: 0.62, b: 0.04, a: 0.98 }
          : { r: 0.96, g: 0.25, b: 0.35, a: 0.98 };

        // 1. Distinct glowing waypoint sphere
        markers.push({
          header,
          ns: "waypoint_spheres",
          id: 10 + idx,
          type: 2, // SPHERE
          action: 0,
          pose: {
            position: { x: wp.position[0], y: wp.position[1], z: wp.position[2] },
            orientation: zeroRot,
          },
          scale: { x: 0.048, y: 0.048, z: 0.048 },
          color: col,
          lifetime: zeroDur,
          frame_locked: false,
          points: [],
          colors: [],
          text: "",
          mesh_resource: "",
          mesh_use_embedded_materials: false,
        });

        // 2. Direct vector + X/Y/Z orthogonal measurement legs from Datum -> Waypoint
        const p0 = { x: datumPos[0], y: datumPos[1], z: datumPos[2] };
        const px = { x: wp.position[0], y: datumPos[1], z: datumPos[2] };
        const pxy = { x: wp.position[0], y: wp.position[1], z: datumPos[2] };
        const pxyz = { x: wp.position[0], y: wp.position[1], z: wp.position[2] };
        markers.push({
          header,
          ns: "waypoint_datum_lines",
          id: 100 + idx,
          type: 5, // LINE_LIST
          action: 0,
          pose: { position: { x: 0, y: 0, z: 0 }, orientation: zeroRot },
          scale: { x: 0.005, y: 0.005, z: 0.005 },
          color: { r: 1, g: 1, b: 1, a: 0.85 },
          lifetime: zeroDur,
          frame_locked: false,
          points: [
            p0, pxyz,  // direct Euclidean vector (magenta/status color)
            p0, px,    // ΔX leg (red)
            px, pxy,   // ΔY leg (green)
            pxy, pxyz, // ΔZ leg (blue)
          ],
          colors: [
            col, col,
            { r: 0.94, g: 0.27, b: 0.27, a: 0.78 }, { r: 0.94, g: 0.27, b: 0.27, a: 0.78 },
            { r: 0.13, g: 0.77, b: 0.37, a: 0.78 }, { r: 0.13, g: 0.77, b: 0.37, a: 0.78 },
            { r: 0.23, g: 0.51, b: 0.96, a: 0.78 }, { r: 0.23, g: 0.51, b: 0.96, a: 0.78 },
          ],
          text: "",
          mesh_resource: "",
          mesh_use_embedded_materials: false,
        });

        // 3. 3D floating label showing exact Δ(x, y, z) & Euclidean distance from Datum
        markers.push({
          header,
          ns: "waypoint_labels",
          id: 200 + idx,
          type: 9, // TEXT_VIEW_FACING
          action: 0,
          pose: {
            position: { x: wp.position[0], y: wp.position[1], z: wp.position[2] + 0.095 },
            orientation: zeroRot,
          },
          scale: { x: 0.044, y: 0.044, z: 0.044 },
          color: { r: 0.98, g: 0.98, b: 1.0, a: 0.98 },
          lifetime: zeroDur,
          frame_locked: false,
          points: [],
          colors: [],
          text: `${wp.label} [${datumLabel}] Δ(${fmtSign(dx)}, ${fmtSign(dy)}, ${fmtSign(dz)})m | ${dist.toFixed(2)}m`,
          mesh_resource: "",
          mesh_use_embedded_materials: false,
        });
      });
    }

    this.waypointPub.publish({ markers } as never);
  }

  close() {
    this.waypointPub.close();
    this.node.close();
    this.session.close();
  }
}
