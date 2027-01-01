# Pixi & ROS 2 Lyrical Integration Guide

MagicReach runs natively on **ROS 2 Lyrical** (`robostack-lyrical`) over **`rmw_zenoh_cpp`** via Pixi—no Docker, no system apt installs, and 100% compatible with RViz2 and downstream ROS 2 pipelines.

---

## 1. Quickstart

```bash
pixi install             # Provisions ROS 2 Lyrical, Pinocchio, TRAC-IK, Coal, CMake & Node.js 22
pixi run web-install     # Installs Next.js 15 & zenoh-ros-web
pixi run build-cpp       # Builds C++20 libmagicreach_core & magicreach_cli
pixi run build-ros       # Builds magicreach_interfaces & magicreach_ros with colcon
pixi run dev             # Starts rmw_zenohd + magicreach_ros + 3D Web Studio
```

Or run each process in its own terminal:

```bash
pixi run router          # Stock rmw_zenohd (TCP 7491 + browser WS 7492)
pixi run ros-node        # C++20 magicreach_ros node + robot_state_publisher
pixi run web-start       # Next.js 3D Web Studio (after pixi run web-build)
```

For desktop RViz2 visualization alongside an already running `pixi run dev` session (zero duplicate nodes):

```bash
pixi run -e desktop rviz
```

Or launch `magicreach_ros` + `robot_state_publisher` + RViz2 standalone without the browser:

```bash
pixi run -e desktop ros-rviz
```

`pixi run build-ros` automatically installs `public/meshes/` and registers `magicreach_meshes` in the ament index (`share/ament_index/resource_index/packages/magicreach_meshes`), so native RViz2 `resource_retriever` resolves `package://magicreach_meshes/...` CAD meshes for all 12 built-in arms without needing a separate mesh package.

---

## 2. Pixi Environments (`pixi.toml`)

| Environment | Flag | ROS 2 Distro | Included Packages |
| --- | --- | --- | --- |
| **`default`** | *(default)* | **ROS 2 Lyrical** (`robostack-lyrical`) | `ros-base`, `rmw-zenoh-cpp`, `pinocchio`, `trac-ik-lib`, `coal`, `kdl-parser`, `interactive-markers`, `robot-state-publisher`, `tf2-ros`, `colcon`, `nodejs 22` |
| **`desktop`** | `-e desktop` | **ROS 2 Lyrical** | Everything in `default` + `ros-lyrical-rviz2` |

Activation environment variables set automatically by Pixi:
- `MAGICREACH_ROOT=$PIXI_PROJECT_ROOT`
- `RMW_IMPLEMENTATION=rmw_zenoh_cpp`
- `ZENOH_ROUTER_PORT=7491`, `ZENOH_ROUTER_WS_PORT=7492`
- `ZENOH_CONFIG_OVERRIDE='connect/endpoints=["tcp/127.0.0.1:7491"]'`

---

## 3. ROS 2 Services & Topics (`magicreach_interfaces` + `magicreach_ros`)

### Services (11)

| Service | Type | Purpose |
| --- | --- | --- |
| `/magicreach/list_robots` | `magicreach_interfaces/srv/ListRobots` | Returns metadata for all 12 built-in arms (plus any uploaded custom URDFs) |
| `/magicreach/select_robot` | `magicreach_interfaces/srv/SelectRobot` | Switches active arm by `robot_id` or loads custom `urdf_xml` |
| `/magicreach/analyze_workspace` | `magicreach_interfaces/srv/AnalyzeWorkspace` | Runs fast preview (`preview_only=true`) or full workspace solve (`sample_count`) |
| `/magicreach/solve_ik` | `magicreach_interfaces/srv/SolveIK` | Single-pose TRAC-IK + Coal collision + Pinocchio torque + velocity + Tool-Z spin |
| `/magicreach/set_joint_state` | `magicreach_interfaces/srv/SetJointState` | Sets live joint angles (or resets home) and returns collision status |
| `/magicreach/optimize_config` | `magicreach_interfaces/srv/OptimizeConfig` | Ranks mount archetypes and optional cross-arm alternatives |
| `/magicreach/control_replay` | `magicreach_interfaces/srv/ControlReplay` | Starts/stops 30 Hz Solution Replay inside active continuous volume(s) |
| `/magicreach/set_slice` | `magicreach_interfaces/srv/SetSlice` | Updates `none`, `xy`, `xz`, or `yz` cross-section cutaway plane |
| `/magicreach/analyze_workpiece` | `magicreach_interfaces/srv/AnalyzeWorkpiece` | Runs STL/OBJ/preset surface normal reach study and publishes vertex heatmap |
| `/magicreach/compute_base_placement` | `magicreach_interfaces/srv/ComputeBasePlacement` | Computes RM4D-inspired Inverse Reachability Map (IRM) floor heatmap |
| `/magicreach/export_map` | `magicreach_interfaces/srv/ExportMap` | Returns serialized `.pcd`, `.csv`, `.ply`, or colored `workpiece_ply` content |

### Published Topics (12)

| Topic | Message Type | QoS | Description |
| --- | --- | --- | --- |
| `/robot_description` | `std_msgs/msg/String` | `TRANSIENT_LOCAL` | Active arm URDF XML (republished only on robot change) |
| `/joint_states` | `sensor_msgs/msg/JointState` | Default | Live joint positions and static gravity torques |
| `/tf` | `tf2_msgs/msg/TFMessage` | Default | Full link transform tree in `world` frame |
| `/magicreach/state` | `magicreach_interfaces/msg/WorkspaceState` | `TRANSIENT_LOCAL` | Full analysis metrics, solved `SO(3)` shape bubbles, volume curve & tours |
| `/magicreach/solve_progress` | `magicreach_interfaces/msg/SolveProgress` | Default | Real-time percentage, phase label, and sample progress |
| `/magicreach/replay_status` | `magicreach_interfaces/msg/ReplayStatus` | `TRANSIENT_LOCAL` | Live Solution Replay playback state |
| `/magicreach/workspace_markers` | `visualization_msgs/msg/MarkerArray` | `TRANSIENT_LOCAL` | `iso_surface`, `inscribed_shape` (rotated `SO(3)`), `reach_envelope`, `singularities`, `slice_plane`, `target_grid` |
| `/magicreach/live_gizmos` | `visualization_msgs/msg/MarkerArray` | `TRANSIENT_LOCAL` | `approach_cone`, `spin_spiral`, `ellipsoid`, `obstacles`, `target_zone_box` |
| `/magicreach/workspace_cloud` | `sensor_msgs/msg/PointCloud2` | `TRANSIENT_LOCAL` | Fixed `6,000`-point cloud (`44`-byte step) with `feasible`, `manipulability`, `torque`, `speed`, `spin`, `clearance_m`, `reach_score` |
| `/magicreach/replay_markers` | `visualization_msgs/msg/MarkerArray` | `TRANSIENT_LOCAL` | Active replay target dots & path lines |
| `/magicreach/workpiece_heatmap` | `visualization_msgs/msg/MarkerArray` | `TRANSIENT_LOCAL` | Per-vertex colored workpiece `TRIANGLE_LIST` + normal `LINE_LIST` ticks |
| `/magicreach/base_placement_map` | `visualization_msgs/msg/MarkerArray` | `TRANSIENT_LOCAL` | Floor `CUBE_LIST` IRM heatmap tiles + cyan `Optimal Base` ring/label |

---

## 4. All Pixi Tasks

| Task | Description |
| --- | --- |
| `pixi run build-cpp` | Configure & build C++20 `libmagicreach_core`, `magicreach_cli`, and GoogleTests |
| `pixi run test-cpp` | Run all **24 C++20 GoogleTests** |
| `pixi run cli <cmd>` | Run native C++20 headless CLI (`schema`, `analyze`, `compare-arms`, etc.) |
| `pixi run build-ros` | Compile `magicreach_interfaces` and `magicreach_ros` with `colcon` |
| `pixi run test-ros` | Run all **3 ROS 2 Lyrical tests** |
| `pixi run router` | Start stock `rmw_zenohd` (TCP 7491 + WS 7492) |
| `pixi run ros-node` | Launch `magicreach_ros` node + `robot_state_publisher` |
| `pixi run -e desktop rviz` | Attach RViz2 (with pre-configured `magicreach.rviz`) to a running session |
| `pixi run -e desktop ros-rviz` | Launch `magicreach_ros` with RViz2 standalone |
| `pixi run web-install` | Install Node.js frontend dependencies |
| `pixi run web-build` | Type-check, lint & build production Next.js bundle |
| `pixi run dev` | Run router + ROS 2 node + Web Studio together |
| `pixi run test` | Run C++20, ROS 2, and Web test suites together |
