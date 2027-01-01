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

Because MagicReach publishes standard ROS 2 Lyrical messages over `rmw_zenoh_cpp`, you can open RViz2 right alongside the browser studio and inspect the identical `/robot_description`, `/tf`, `/magicreach/workspace_markers`, and `/magicreach/workspace_cloud`:

```bash
pixi run -e desktop ros-rviz
```

---

## Step 4: Share a Spec Brief with Your Team

- Click **`Copy MD`** in the header to paste a formatted workspace specification table into GitHub PRs, Notion, or Slack.
- Click **`PNG`** in the top-right viewport controls to download a watermarked CAD spec-card snapshot.

Next: **[Tutorial 3: Custom URDFs, Permalinks & AI Agents](./03-custom-urdf-and-ai-agents.md)**.
