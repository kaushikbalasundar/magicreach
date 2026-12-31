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
  target_shape: string;
  obstacles: RosObstacleBox[];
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

/**
 * First-class ROS 2 client over zenoh-ros-web communicating directly with
 * magicreach_workspace_node via rmw_zenohd (WebSocket CDR — zero HTTP bridge).
 */
export class MagicReachRosClient {
  private session: Session;
  private node: Node;

  private constructor(session: Session, node: Node) {
    this.session = session;
    this.node = node;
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
    sampleCount = 1400
  ) {
    const client = this.node.createClient<
      { mount: RosMountConfig; task: RosTaskConstraints; sample_count: number },
      { ok: boolean; message: string; state: RosWorkspaceState }
    >("/magicreach/analyze_workspace", "magicreach_interfaces/srv/AnalyzeWorkspace");
    try {
      await client.waitForService(5000);
      return await client.call(
        { mount, task, sample_count: sampleCount },
        { timeoutMs: 25000 }
      );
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

  close() {
    this.node.close();
    this.session.close();
  }
}
