# Tutorial 2: Medical 7-DOF Cell with KUKA LBR Med 7 & ROS 2

In this tutorial you will evaluate the redundant 7-DOF **KUKA LBR Med 7 R800** (800 mm reach, 7.0 kg rated payload) for a clinical ultrasound probe task requiring `-Z ±30°` tilt, continuous `±90°` Tool-Z axial spin (`Δθz`), and a `2.5 kg` probe—solved at **`Fine`** granularity (`~3,000` target points).

---

## Step 1: Launch Directly via Shareable Permalink

Open this URL in your browser to hydrate the arm, constraints, `Fine` sampling granularity, and auto-solve immediately:

```text
http://localhost:3005/?arm=kuka-lbr-med-7&app=top-down&tilt=30&spin=90&pay=2.5&pts=3000&solve=1
```

![KUKA LBR Med 7 R800 solved at Fine granularity with 1365.7 L feasible workspace](../assets/t2-kuka-lbr-med-7-solved.png)

Observed results:
- **Sampling Granularity:** **`Fine`** (`2,031` evaluated IK capability points, solved in `1.47s`)
- **Feasible Workspace (`ρ ≥ 80%`):** **`1365.7 L`** (`156 × 163 × 115 cm span`)
- **Max Reach Envelope:** **`2408.7 L`**
- Because KUKA's distal joint `lbr_A7` spans `[-175°, +175°]`, a `±90°` spin works cleanly across the dome, whereas asking for `±360°` exceeds `lbr_A7` limits and sharply reduces feasible volume.

---

## Step 2: Check Single Target Poses Programmatically

Query the exact Pinocchio gravity torque, 6-DOF SVD isotropy, velocity capability, and achievable Tool-Z spin at any 3D clinical target:

```bash
pixi run cli check-pose --arm kuka-lbr-med-7 --target 0.45,0,0.35 --approach top-down --payload 2.0
```

Verified output:
```json
{
  "reachable": true,
  "positionErrorM": 0.00058,
  "orientationErrorDeg": 0.13,
  "collisionFree": true,
  "isotropy": 0.278,
  "maxTorqueUtilizationPct": 20.7,
  "maxLinearSpeedMs": 0.65,
  "maxAngularSpeedDegS": 122.8,
  "achievableToolZSpinDeg": 180.0
}
```

---

## Step 3: Inspect the Exact Same Data in RViz2

Because MagicReach publishes standard ROS 2 Lyrical messages over `rmw_zenoh_cpp` (with `TRANSIENT_LOCAL` QoS for latched markers), RViz2 renders the exact same robot CAD meshes, feasible workspace, live gizmos, replay motion, workpiece heatmap, and RM4D base placement tiles in real time.

- **Attach to your running `pixi run dev` session** (recommended when the Web Studio is already open—zero duplicate nodes):

```bash
pixi run -e desktop rviz
```

- **Launch RViz2 standalone without the browser** (starts `magicreach_ros` + `robot_state_publisher` + RViz2 together):

```bash
pixi run -e desktop ros-rviz
```

![RViz2 rendering real UR5e CAD meshes, green feasible workspace iso-surface, singularities, approach cone, and RM4D base placement floor heatmap over rmw_zenoh_cpp](../assets/10-rviz2-live-sync.png)

### Pre-Configured RViz2 Displays (`magicreach_ros/rviz/magicreach.rviz`)

| Display | Topic | Default | What It Shows |
| --- | --- | --- | --- |
| **`RobotModel`** | `/robot_description` | On | Native URDF CAD meshes resolved automatically via `package://magicreach_meshes/...` |
| **`MagicReach Workspace`** | `/magicreach/workspace_markers` | On | Feasible iso-surface, rotated `SO(3)` inscribed shape, max reach & singularities |
| **`MagicReach Live Gizmos`** | `/magicreach/live_gizmos` | On | Approach cone, Tool-Z spin spiral, ellipsoid & target zone box |
| **`MagicReach Workpiece Heatmap`** | `/magicreach/workpiece_heatmap` | On | Per-vertex colored STL/OBJ/preset workpiece mesh & surface normal ticks |
| **`MagicReach Base Placement IRM`** | `/magicreach/base_placement_map` | On | Floor heatmap tiles & cyan **`Optimal Base`** ring |
| **`MagicReach Replay`** | `/magicreach/replay_markers` | On | Active Solution Replay path lines & target pose indicators |
| **`MagicReach Samples`** | `/magicreach/workspace_cloud` | Off | Toggle on for the `6,000`-point `PointCloud2` (`Reach Score`, `Clearance`, etc.) |
| **`MagicReach Obstacles`** | `/magicreach/obstacles/update` | On | Interactive 3D obstacle markers |
| **`TF`** | `/tf` | Off | Toggle on to inspect every link coordinate frame in `world` |

> **Tip:** `pixi run build-ros` automatically registers `magicreach_meshes` in the ament index so every built-in robot arm loads its real STL/DAE CAD meshes directly inside RViz2. Whenever you switch arms, adjust constraints, or click **`Replay Robot Solutions`** in the Web Studio (or call CLI/ROS 2 services), RViz2 updates live over `rmw_zenoh_cpp`.

---

## Step 4: Share a Spec Brief with Your Team

- Click **`Copy MD`** in the header to paste a formatted workspace specification table into GitHub PRs, Notion, or Slack.
- Click **`PNG`** in the top-right viewport controls to download a watermarked CAD spec-card snapshot.

Next: **[Tutorial 3: Custom URDFs, Permalinks & AI Agents](./03-custom-urdf-and-ai-agents.md)**.
