# Pixi & ROS 2 Integration Guide

> **30-Second Pixi + ROS 2 Quickstart**
>
> Run MagicReach natively with **ROS 2 Jazzy (default)** or **ROS 2 Kilted** on Linux, macOS, or Windows — zero Docker, zero system apt installs:
> ```bash
> pixi install             # Provisions RoboStack ROS 2 + Node.js 22 + Python 3.12 + colcon
> pixi run web-install     # Installs web studio npm packages
> pixi run build-ros       # Compiles ros2_ws/src/magicreach_ros with colcon
> pixi run ros-brief       # Runs ROS 2 workspace_node once & prints 30-Second Decision Brief
> pixi run dev             # Launches ROS 2 node + robot_state_publisher + 3D Web Studio together
> ```
> Want RViz2 or ROS 2 Kilted? Use `pixi run -e desktop ros-rviz` or `pixi run -e kilted ros-brief`.

---

## 1. Pixi Environments (`pixi.toml`)

| Environment | Flag | ROS 2 Distro | Included Extras |
| --- | --- | --- | --- |
| **`default`** | *(default)* | ROS 2 **Jazzy** (`robostack-jazzy`) | `ros-base`, `robot_state_publisher`, `joint_state_publisher`, `tf2_ros`, `xacro`, `colcon`, `nodejs 22`, `pytest` |
| **`desktop`** | `-e desktop` | ROS 2 **Jazzy** | Everything in `default` + `ros-jazzy-rviz2` |
| **`kilted`** | `-e kilted` | ROS 2 **Kilted** (`robostack-kilted`) | Full ROS 2 Kilted `ros-base` + `robot_state_publisher` + `tf2_ros` + `xacro` |

---

## 2. ROS 2 Package Graph (`magicreach_ros`)

```mermaid
flowchart LR
    EXT[External ROS 2 Node / RViz2] -->|/magicreach/target_pose<br/>PoseStamped| NODE[magicreach_workspace_node]
    EXT -->|/magicreach/task_json<br/>String| NODE
    EXT <-->|/magicreach/reanalyze<br/>std_srvs/Trigger| NODE
    NODE -->|engine_bridge.py| CORE[Shared MagicReach<br/>Kinematics Core]
    NODE -->|/magicreach/brief<br/>String| BRIEF[30-Second Decision Brief]
    NODE -->|/magicreach/analysis_json<br/>String| JSON[Metrics + Envisioned Configs]
    NODE -->|/magicreach/workspace_markers<br/>MarkerArray| RVIZ[RViz2]
    NODE -->|/joint_states<br/>JointState| RSP[robot_state_publisher]
    RSP -->|/tf & /robot_description| RVIZ
```

---

## 3. ROS 2 Topics, Services & Parameters

### Published Topics
| Topic | Message Type | QoS | Description |
| --- | --- | --- | --- |
| `/magicreach/brief` | `std_msgs/msg/String` | `TRANSIENT_LOCAL` | 4-line **30-Second Decision Brief** (`GO`/`CONDITIONAL`/`NO-GO`, diagnosis, top fix, 4 health checks) |
| `/magicreach/analysis_json` | `std_msgs/msg/String` | `TRANSIENT_LOCAL` | Complete JSON payload containing `analysis`, `optimization`, and `summary30s` |
| `/magicreach/workspace_markers` | `visualization_msgs/msg/MarkerArray` | `TRANSIENT_LOCAL` | Target volume box, approach cone arrow, obstacle boxes, and floating verdict text for RViz2 |
| `/magicreach/ik_result` | `std_msgs/msg/String` | Default | Live IK result JSON emitted whenever `/magicreach/target_pose` receives a pose |
| `/joint_states` | `sensor_msgs/msg/JointState` | Default (10 Hz) | Active joint configuration driving `robot_state_publisher` and TF |

### Subscribed Topics & Services
| Interface | Type | Description |
| --- | --- | --- |
| `/magicreach/target_pose` | `geometry_msgs/msg/PoseStamped` | Solves damped-least-squares IK in real time, updates `/joint_states`, and publishes `/magicreach/ik_result` |
| `/magicreach/task_json` | `std_msgs/msg/String` | Replaces the active `TaskConstraintSpec` JSON and immediately re-runs workspace analysis + markers |
| `/magicreach/reanalyze` | `std_srvs/srv/Trigger` | Re-runs analysis & configuration optimizer and returns the 30-second brief in `response.message` |

### Launch Arguments (`magicreach.launch.py`)
```bash
# Launch with KUKA LBR Med 7 medical arm and 3.5 kg payload
pixi run bash -c "source ros2_ws/install/setup.bash && ros2 launch magicreach_ros magicreach.launch.py arm_id:=kuka-lbr-med-7 payload_kg:=3.5"

# Launch with Seeed reBot Arm B601 + RViz2
pixi run -e desktop bash -c "source ros2_ws/install/setup.bash && ros2 launch magicreach_ros magicreach.launch.py arm_id:=seeed-rebot-b601 payload_kg:=0.8 launch_rviz:=true"

# Launch with your own custom URDF file
pixi run bash -c "source ros2_ws/install/setup.bash && ros2 launch magicreach_ros magicreach.launch.py urdf_path:=/abs/path/to/my_arm.urdf"

# Export any built-in arm's URDF for MoveIt 2 or Gazebo
pixi run bash -c "source ros2_ws/install/setup.bash && ros2 run magicreach_ros export_urdf --arm seeed-rebot-b601 --out ./rebot.urdf"
```

---

## 4. All Pixi Tasks

| Command | Action |
| --- | --- |
| `pixi run web-install` | Install Node.js frontend dependencies |
| `pixi run build-ros` | Compile `ros2_ws/src/magicreach_ros` with `colcon build --symlink-install` |
| `pixi run ros-brief` | Run one-shot ROS 2 analysis node and print the 30-second brief |
| `pixi run ros-node` | Launch `magicreach_workspace_node` + `robot_state_publisher` |
| `pixi run -e desktop ros-rviz` | Launch ROS 2 nodes + preconfigured RViz2 viewport |
| `pixi run web-dev` | Run the 3D Next.js Web Studio at `http://localhost:3000` |
| `pixi run dev` | Run BOTH ROS 2 nodes and the 3D Web Studio together |
| `pixi run test` | Run BOTH Vitest (`npm test`) and ROS 2 `pytest` suites |
| `pixi run brief` | Run quick CLI 30-second decision brief demo |
