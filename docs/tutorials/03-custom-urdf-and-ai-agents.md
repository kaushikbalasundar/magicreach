# Tutorial 3: Custom URDF Uploads, Headless CLI & AI Agents

**Time:** ~6 minutes  
**What you'll learn:** How to load your own custom `.urdf` or `.zip` (with STL/OBJ/DAE meshes), validate it cleanly, query live IK over **ROS 2 topics**, and let an autonomous AI coding/robotics agent use `AGENTS.md` to make reliable robot placement decisions.

---

## Part 1: Upload and Validate a Custom Robot Arm (`.urdf` or `.zip`)

Suppose your lab built a custom 3-DOF or 6-DOF manipulator that isn't in MagicReach's 12-arm library.

### Step 1: Prepare Your File
- **Quick kinematics check (single `.urdf`):** Any valid XML URDF with `<link>` and `<joint>` tags works immediately. Even if `<visual>` references local mesh files you don't have handy, MagicReach automatically draws clean procedural link cylinders and joint spheres so you can inspect reach and dexterity right away.
- **Full CAD visual check (`.zip` bundle):** Zip your `.urdf` together with its `.stl`, `.obj`, or `.dae` mesh files:
  ```text
  my_custom_arm.zip
  ├── urdf/my_arm.urdf
  └── meshes/
      ├── base.stl
      ├── upper_arm.stl
      └── forearm.dae
  ```
  MagicReach automatically strips `package://<pkg>/` prefixes and matches mesh files by path or filename.

### Step 2: Validate from the Terminal (Optional but Recommended)
Before uploading or running batch checks, verify how MagicReach parses your kinematic chain:
```bash
pixi run cli validate-urdf --urdf ./my_custom_arm.zip
```
MagicReach prints the detected `dof`, `baseLink`, `tipLink`, `estimatedMaxReachM`, and every active joint's limits and effort rating in JSON.

### Step 3: Drag & Drop into the 3D Studio
1. Open **[http://localhost:3000](http://localhost:3000)** and go to the **Arms & URDF** tab.
2. Click the dashed **Upload Custom `.URDF` or `.ZIP`** dropzone and select your file.
3. Your robot immediately appears at the top of the catalog, renders in 3D, and runs the full workspace & configuration envisioner!

![Upload Custom URDF or ZIP dropzone alongside live Target Grid and Joint Jogger in MagicReach](../assets/t3-urdf-upload-and-joints.png)

---

## Part 2: Automate Decisions with AI Agents (`AGENTS.md`)

MagicReach ships with a dedicated **[`AGENTS.md`](../../AGENTS.md)** playbook so AI agents (Claude Code, Gemini CLI, Codex, Antigravity, or custom ROS agents) can reason about robot reachability *before* writing motion-planning code or hardware CAD scripts.

### A 2-Step Autonomous Agent Loop
When an agent is asked *"Can our UR5e or reBot B601 reach every bin on this workbench, and how should we mount it?"*, it runs:

1. **Get a machine-readable Go/No-Go verdict + top mount fix:**
   ```bash
   pixi run cli optimize-config \
     --arm ur5e \
     --center 0.50,0,0.20 \
     --size 0.45,0.40,0.18 \
     --approach top-down \
     --payload 2.0
   ```
   The JSON output opens with `summary30s` (`decision`: `"GO"` / `"CONDITIONAL"` / `"NO-GO"`, `diagnosis`, `topAction`, `checks`) followed by ranked `candidates` (exact `basePosition`, `baseRpy`, `tcpOffset`, `tcpRpy`).
2. **Verify critical pick/place waypoints before sending trajectories:**
   ```bash
   pixi run cli check-pose \
     --arm ur5e \
     --target 0.50,0.15,0.20 \
     --approach top-down \
     --payload 2.0
   ```
   The agent checks `reachable === true`, `collisionFree === true`, `isotropy >= 0.15`, and `maxTorqueUtilizationPct <= 85`.

![Envision Configuration Optimizer ranking mount upgrades with coverage, dexterity, and torque scores](../assets/03-envision-configs.png)

---

## Part 3: Drive Live IK & Re-Analysis Over ROS 2 Topics

If you have a live ROS 2 stack running inside Pixi, external nodes or agents can interact with `magicreach_workspace_node` without spawning any CLI subprocess:

```bash
# Terminal 1: Launch MagicReach ROS 2 node + robot_state_publisher
pixi run ros-node
```

```bash
# Terminal 2: Read the latched Decision Brief
pixi run bash -c "source ros2_ws/install/setup.bash && ros2 topic echo /magicreach/brief --once"

# Solve live IK for a new 3D target point (moves the arm in RViz2 & publishes /magicreach/ik_result)
pixi run bash -c "source ros2_ws/install/setup.bash && ros2 topic pub --once /magicreach/target_pose geometry_msgs/msg/PoseStamped '{header: {frame_id: base_link}, pose: {position: {x: 0.45, y: 0.12, z: 0.28}}}'"

# Trigger a fresh workspace analysis + get the updated 30s brief via ROS 2 service
pixi run bash -c "source ros2_ws/install/setup.bash && ros2 service call /magicreach/reanalyze std_srvs/srv/Trigger '{}'"
```

---

## Where to Go Next

- Browse all 12 built-in robot specs in the **[12-Arm Catalog Guide](../robot-catalog-and-urdf.md)**.
- Read every equation behind Yoshikawa manipulability, DLS IK, and static torque in the **[Kinematics Math Reference](../kinematics-math.md)**.
- Explore all Pixi environments (`default` Jazzy, `desktop` RViz2, `kilted`) in the **[Pixi & ROS 2 Guide](../pixi-and-ros2.md)**.
