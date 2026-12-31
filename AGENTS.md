# AGENTS.md — Kinematic Reach Analysis & Robot Decision Playbook for MagicReach

This repository (**MagicReach**) provides both an interactive 3D web studio and a **headless, deterministic kinematic analysis CLI** designed so AI agents can evaluate robotic arms, validate URDFs, check pose feasibility, and decide optimal mounting/arm configurations before generating motion plans or hardware layouts.

---

## 1. Coordinate & Unit Conventions

Always follow standard ROS / URDF conventions when calling MagicReach:
- **World Frame**: Right-handed **Z-up** (`+X` forward toward workspace, `+Y` left, `+Z` up).
- **Length**: Meters (`m`).
- **Angles**: Radians (`rad`) for URDF/joint/RPY fields; degrees (`deg`) where explicitly suffixed (`maxTiltDeg`, `lowerDeg`).
- **Mass / Torque**: Kilograms (`kg`) and Newton-meters (`N·m`).
- **Tool Axis**: End-effector pointing axis is the local **`+Z`** axis of `tool0` after applying `mount.tcpOffset` and `mount.tcpRpy`.

---

## 2. Headless CLI Commands for Agents

Run commands directly via `npm run cli -- <command> [flags]`. Every command outputs **strict JSON** to `stdout`.

### A. Discover Available Prebuilt Arms
```bash
npm run cli -- list-arms
```
Returns all 12 curated arms across three categories:
- **Industrial**: `ur5e`, `ur10e`, `franka-panda`, `abb-irb120`, `fanuc-lrmate-200id`
- **Medical / Certified 7-DOF**: `kuka-lbr-med-7`, `kuka-lbr-med-14`
- **Hobbyist / Embodied AI**: `seeed-rebot-b601`, `lerobot-so101`, `widowx-250-6dof`, `ufactory-xarm6`, `openmanipulator-x`

### B. Validate a Custom URDF or ZIP Bundle
```bash
npm run cli -- validate-urdf --urdf ./path/to/robot.urdf
npm run cli -- validate-urdf --urdf ./path/to/robot_with_meshes.zip
```
Use this first whenever a user supplies an unknown URDF to inspect DOF, joint limits, effort ratings, and estimated reach.

### C. Analyze Useful Workspace for a Task
```bash
npm run cli -- analyze \
  --arm seeed-rebot-b601 \
  --center 0.35,0,0.12 \
  --size 0.35,0.30,0.14 \
  --approach top-down \
  --max-tilt 30 \
  --payload 0.8
```
Or pass full JSON specifications for obstacles, custom approach vectors, and mounting:
```bash
npm run cli -- analyze --arm kuka-lbr-med-7 --task ./task.json --mount ./mount.json
```

### D. Envision Optimal Configurations (Mounting, TCP & Arm Comparison)
```bash
npm run cli -- optimize-config --arm ur5e --task ./task.json
```
Evaluates tabletop-optimized, elevated pedestal, overhead/ceiling inverted, 35° forward-tilted pedestal, rear wall mount, and angled 45° wrist/TCP bracket — plus benchmarks alternative arms from the catalog.

### E. Compare All Arms for a Task
```bash
npm run cli -- compare-arms --category all --center 0.45,0,0.20 --size 0.5,0.4,0.2 --payload 3.5 --approach top-down
```

### F. Check a Single 3D Target Pose (IK + Manipulability + Torque + Collision)
```bash
npm run cli -- check-pose --arm franka-panda --target 0.50,0.15,0.25 --approach top-down --payload 1.5
```

---

## 3. Agent Decision Rules for Robot Selection & Workspace Strategy

When an AI agent uses MagicReach to decide **how to use a robot** for a given task, apply the following decision tree in order:

1. **Always Check Coverage Verdict First (`metrics.verdict`)**
   - `optimal` (`targetCoveragePct >= 88%`): Proceed directly to trajectory/motion planning using the chosen mount.
   - `viable` (`65% <= targetCoveragePct < 88%`): Run `optimize-config` before accepting; a simple pedestal riser or inverted mount often lifts coverage above 95%.
   - `marginal` (`30% <= targetCoveragePct < 65%`) or `infeasible` (`< 30%`): **Do not attempt to force motion planning with the current mount.** Inspect `metrics.bottlenecks` and execute the remediation below.

2. **Diagnose Bottlenecks & Choose the Right Remediation**
   - **Out of kinematic reach**:
     - Keep target centroid near **50–65% of `maxReachM`** (the dexterity sweet spot). Never place critical task points beyond 88% of `maxReachM` (wrist/elbow singularity boundary).
     - If the target zone spans > 75% of `maxReachM`, switch to a longer-reach arm via `compare-arms`.
   - **Approach orientation failures (e.g., top-down pick failing on 4-DOF or 5-DOF hobbyist arms)**:
     - Prefer **overhead / ceiling inverted mounting** (`baseRpy: [3.1416, 0, 0]`) for top-down tray/bin picking.
     - Or add an **angled TCP bracket** (`tcpRpy: [0, 0.785, 0]`) to align the tool axis without exhausting wrist pitch limits.
     - If 6-DOF arbitrary orientation is required across the full volume, avoid 4-DOF (`openmanipulator-x`) and 5-DOF (`lerobot-so101`) arms; upgrade to 6-DOF (`seeed-rebot-b601`, `ur5e`) or 7-DOF (`franka-panda`, `kuka-lbr-med-7`).
   - **Obstacle collisions (table, walls, bin rims)**:
     - Elevate the robot on a **pedestal** (`basePosition[2] += 0.16..0.40 m`) to clear tabletop fixtures.
     - For cluttered shelves or vertical planes, test **rear wall mounting** (`baseRpy: [0, 1.5708, 0]`).
     - For tight cluttered environments requiring elbow re-configuration, prefer **7-DOF redundant arms** (`franka-panda`, `kuka-lbr-med-7`, `kuka-lbr-med-14`).
   - **Static torque violations (`maxTorqueUtilizationPct > 85%`)**:
     - Move the base closer horizontally to shorten the gravity lever arm (`r = ||p_tcp - p_shoulder||`).
     - Never deploy a configuration with `maxTorqueUtilizationPct > 100%` (static overload) or `> 85%` if dynamic accelerations are expected.
   - **Low manipulability / near-singularity (`isotropy < 0.15` or `meanManipulabilityNorm < 0.15`)**:
     - Avoid placing targets directly along the base `Z` axis (overhead shoulder singularity) or at full elbow extension.
     - Use a **35° tilted pedestal** to rotate the singular cone completely away from the task zone.

3. **Category Selection Heuristics**
   - **Medical / Surgical / Human-Adjacent Clinical Tasks**: Prefer `kuka-lbr-med-7` (≤7 kg) or `kuka-lbr-med-14` (≤14 kg) for 7-DOF redundancy and certified torque-sensing safety.
   - **Embodied AI / Imitation Learning / Low-Cost Desktop**: Start with `seeed-rebot-b601` (6-DOF, 2 kg, 620 mm) or `lerobot-so101` (5-DOF, 0.5 kg, 390 mm) or `widowx-250-6dof` (ALOHA tasks).
   - **Industrial Automation / High Payload / Sub-0.1mm Precision**: Use `abb-irb120` (compact high speed), `fanuc-lrmate-200id` (7 kg), `ur5e` (5 kg cobot), or `ur10e` (12.5 kg, 1300 mm).

---

## 4. Programmatic TypeScript API (For Code Integration)

Agents modifying or extending this repo can import the engine directly without spawning a subprocess:

```ts
import {
  analyzeWorkspace,
  envisionConfigurations,
  solveInverseKinematics,
  parseUrdf,
  DEFAULT_MOUNT,
  DEFAULT_TASK,
} from "./src/lib/kinematics";
import { getRobotById, getRobotCatalog } from "./src/lib/robots/catalog";
```

---

## 5. Pixi & ROS 2 Runtime Integration

MagicReach ships as a **Pixi + ROS 2** workspace (`pixi.toml` + `ros2_ws/src/magicreach_ros`). Agents operating in a live ROS 2 graph can also interact directly over ROS 2 interfaces:

- **One-shot ROS 2 30-second brief:** `pixi run ros-brief`
- **Topics:** subscribe to `/magicreach/brief` (`std_msgs/String`) or `/magicreach/analysis_json` (`std_msgs/String`); publish a `geometry_msgs/PoseStamped` to `/magicreach/target_pose` to solve live IK and update `/joint_states`; publish `TaskConstraintSpec` JSON to `/magicreach/task_json` to re-analyze dynamically.
- **Service:** call `/magicreach/reanalyze` (`std_srvs/Trigger`) to re-evaluate and get the updated 30-second brief in `response.message`.
- **URDF export for MoveIt 2 / Gazebo:** `pixi run cli export-urdf --arm <id>`

## 6. Development & Verification Commands

- `pixi run build-ros` — Build `magicreach_ros` with `colcon`
- `pixi run dev` — Start ROS 2 `magicreach_ros` + 3D Web Studio at `http://localhost:3000`
- `pixi run test` — Run both Vitest (TypeScript) and Pytest (ROS 2 bridge) test suites
- `pixi run web-build` — Type-check and build production Next.js bundle
- `pixi run cli help` — Print CLI reference
