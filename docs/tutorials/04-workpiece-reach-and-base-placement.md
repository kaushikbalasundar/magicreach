# Tutorial 4: Workpiece Reach Study, Clearance & Base Placement (IRM)

In this tutorial you will use four production-grade capabilities inspired by **`ros-industrial/reach_ros2`**, **`mrudorfer/rm4d` (`reuleaux`)**, and **`DLR-MO/reachability_map`**:

1. Score a curved CAD workpiece along its outward surface normals (`Curved Panel`, `L-Bracket`, `Scan Dome`, or custom `.stl`/`.obj`).
2. Enforce a signed **`coal::distance` Clearance Margin** around obstacles and visualize the **`Reach Score`** and **`Clearance`** `PointCloud2` heatmaps.
3. Compute an RM4D-inspired **Inverse Reachability Map (IRM)** on the floor plane and jump to the optimal base position in one click.
4. Export open-standard **`.pcd`**, **`.csv`**, and colored **`.ply`** files for Open3D, PCL, Blender, or CI reports.

---

## Step 1: Run a Workpiece Surface Reach Study (`UR5e`)

1. Open **Step 1 (`Arm & Motion`)** and select **Universal Robots UR5e**.
2. Switch to **Step 2 (`Scene`)**.
3. Under **Workpiece Reach Study**, select **`Curved Panel`** (or click **`Upload STL/OBJ`** to load your own Binary STL, ASCII STL, or Wavefront OBJ mesh—millimeter meshes are auto-scaled to ROS meters).
4. Click **`Run Reach Study`**.

MagicReach samples 140 area-weighted target points with outward unit normals, solves parallel TRAC-IK with tool `+Z` opposing each outward normal, evaluates Coal clearance, Pinocchio gravity torque, joint margins, and manipulability, and projects scores onto every mesh vertex via inverse-distance weighting (`k=6`).

![Workpiece Reach Study on Universal Robots UR5e showing Curved Panel vertex heatmap and green surface normal ticks](../assets/07-workpiece-reach-study.png)

Run the identical study headlessly from the CLI and export the colored heatmap mesh as `.ply`:

```bash
pixi run cli reach-study --arm ur5e --preset curved-panel --pos 0.48,0,0.26 --payload 1.5 --export-ply panel.ply
```

Verified output (`20 ms`):
```json
{
  "computeTimeMs": 20,
  "coveragePct": 99.28571428571429,
  "feasibleCount": 139,
  "meanClearanceM": 1.0,
  "meanReachScore": 0.6157496129006429,
  "name": "Curved Panel",
  "reachableCount": 139,
  "targetCount": 140,
  "triangleCount": 392,
  "vertexCount": 225
}
```

Click **`Clear`** in the Workpiece Reach Study card before moving to Step 2.

---

## Step 2: Enforce Signed `coal::distance` Clearance & Inspect `Reach Score`

1. Switch to **KUKA LBR Med 7 R800** in **Step 1 (`Arm & Motion`)**.
2. Open **Step 2 (`Scene`)**, click **`+ Rear Wall`**, and drag **`Clearance Margin`** to **`60 mm`**.
3. Click **Step 3 (`Workspace`)** to solve. Signed `coal::distance` rejects any pose whose link capsules come within `60 mm` of the wall surface (reducing feasible volume cleanly to **`1460.5 L`**).
4. Click **`Samples`** in the top viewport bar, then switch between **`Reach Score`** (composite manipulability, isotropy, joint penalty, clearance, and torque score in `[0, 1]`) and **`Clearance`** (`0 mm` to `≥250 mm`).

![KUKA LBR Med 7 R800 with Rear Wall obstacle, 60 mm signed Coal clearance margin, and Reach Score point cloud](../assets/09-clearance-and-reach-score.png)

Return to **`Envelope`** view and remove the `1 Obstacle ×` chip (and reset `Clearance Margin` to `0 mm`) when you want to inspect the unobstructed floor heatmap.

---

## Step 3: Compute the RM4D Base Placement Heatmap (IRM)

1. In **Step 3 (`Workspace`)**, scroll to **`Base Placement Map (IRM)`**.
2. Click **`Compute Base Heatmap`**.

MagicReach exploits J1 revolute symmetry to build a fast `(r, dz)` capability lookup slice, scores a 2D floor grid while rejecting base-obstacle collisions, and runs exact TRAC-IK + Coal + Pinocchio verification over the top 6 candidate cells plus your current mount.

![KUKA LBR Med 7 R800 with RM4D-inspired IRM floor heatmap tiles and cyan Optimal Base 100% ring](../assets/08-base-placement-irm.png)

Click **`Move Base Here`** to relocate the robot base to the optimal `(X, Y)` pose and re-solve automatically—or run the exact same computation from the CLI:

```bash
pixi run cli base-placement --arm kuka-lbr-med-7 --target-center 0.55,0,0.30 --target-size 0.35,0.35,0.20 --payload 1.5
```

Verified output (`32 ms`):
```json
{
  "bestCoveragePct": 100.0,
  "bestPosition": [0.3967, 0.6133, 0.0],
  "bestScore": 94.28,
  "bestYawRad": -1.3258,
  "cellSizeM": 0.1533,
  "computeTimeMs": 32,
  "currentCoveragePct": 100.0,
  "gainPct": 0.0,
  "totalCells": 169,
  "validCells": 157
}
```

### Inspect Workpiece & IRM Maps Live in RViz2

Both `/magicreach/workpiece_heatmap` and `/magicreach/base_placement_map` are published with `TRANSIENT_LOCAL` QoS and pre-enabled in `magicreach_ros/rviz/magicreach.rviz`. With your MagicReach session running, attach RViz2 directly over `rmw_zenoh_cpp`:

```bash
pixi run -e desktop rviz
```

You will see the identical robot CAD meshes, green feasible iso-surface, singularities, workpiece vertex heatmap, and cyan **`Optimal Base`** ring—see the live capture in [RViz2 live sync screenshot](../assets/10-rviz2-live-sync.png) and the full display table in **[Tutorial 2, Step 3](./02-medical-ultrasound-kuka-lbr-med.md#step-3-inspect-the-exact-same-data-in-rviz2)**.

---

## Step 4: Export Open-Standard Maps (`.pcd`, `.csv`, `.ply`)

From the Web Studio:
- Click **`Report`** in the header to view **`Mean Reach Score`**, **`Scaled Manipulability`**, and **`Min Obstacle Clearance`**, then click **`.PCD`** (PCL v0.7 ASCII, ready for Open3D / PCL) or **`.CSV`**.
- After any Workpiece Reach Study, click **`Export .PLY`** to download the vertex-colored surface mesh.

From the CLI:
```bash
pixi run cli analyze --arm ur5e --min-clearance 0.05 \
  --export-pcd ur5e.pcd \
  --export-csv ur5e.csv \
  --export-ply ur5e-iso.ply
```

See **[CONTRIBUTING.md](../../CONTRIBUTING.md)** if you want to add your own workpiece presets, evaluators, or custom robot arms.
