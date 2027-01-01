# Getting Started with MagicReach

This guide takes you from a fresh checkout to your first 3D workspace solve, arbitrarily oriented `SO(3)` inscribed shape extraction, Solution Replay, and shareable spec export.

---

## 1. Install & Launch with Pixi

MagicReach is managed end-to-end by **[Pixi](https://pixi.sh)**, which provisions **ROS 2 Lyrical** (via RoboStack), **Pinocchio 4.1**, **TRAC-IK 2.2**, **Coal 3.0**, CMake/Ninja, and Node.js 22 natively—no Docker required.

```bash
git clone git@github.com:kaushikbalasundar/magicreach.git
cd magicreach

pixi install             # Provisions ROS 2 Lyrical + C++20 robotics libraries + Node.js 22
pixi run web-install     # Installs Next.js 15 + upstream zenoh-ros-web
pixi run build-cpp       # Builds C++20 libmagicreach_core, magicreach_cli & tests
pixi run build-ros       # Compiles magicreach_interfaces & magicreach_ros with colcon
pixi run dev             # Starts rmw_zenohd + magicreach_ros + 3D Web Studio
```

Open **`http://localhost:3005`** (or `http://localhost:3000` when running `pixi run web-dev` directly). Wait for the green **`ROS 2 · Zenoh`** status badge in the top bar.

---

## 2. Visual Tour of the 3-Step Studio

MagicReach organizes cell evaluation into three progressive stages:

```mermaid
flowchart TB
    TOP["① Command Bar — Active Arm • Feasible / Max Reach • Share • Copy MD • Report • .URDF"]
    subgraph MAIN["Interactive 3D Studio (zenoh-ros-web)"]
      direction LR
      LEFT["② 3-Step Workflow Inspector<br/>1. Arm & SE(3) Motion<br/>2. Scene & Mount<br/>3. Solve, Shapes, Replay & Optimize"]
      VIEW["③ Live 3D WebGL Viewport<br/>Envelope + Max Reach • Optional Samples<br/>IK Probe • Singularities • Slice • PNG"]
    end
    TOP --> MAIN
```

### Step 1 — Arm & SE(3) Motion

Select any of the **12 built-in robot arms** (or drop a custom `.urdf` / `.zip` bundle), then set your task's tool orientation constraints:
- **Approach Axis (`ẑ_TCP`):** Choose `Any`, `-Z`, `+Z`, `+X`, `-X`, `+Y`, `-Y`, or `Custom` (azimuth/elevation) plus a cone half-angle slider (`±5°..±80°`).
- **Continuous Tool-Z Spin (`Δθz`):** Enforce uninterrupted axial rotation about `tool0 +Z` (`Off`, `±90°`, `±180°`, `±360°`, or custom).
- **End-Effector Tool:** Set payload mass (auto-checked against manufacturer rated max payload) and axial tool length.
- **TCP Speed Limits & Branch Continuity:** Independently enforce guaranteed isotropic linear/angular TCP speeds and `1-Branch` continuity (prevents elbow/wrist/redundant-joint flips between adjacent points).

![MagicReach Step 1 with Universal Robots UR5e, amber approach cone, and cyan Tool-Z spin gizmo](./assets/01-studio-overview.png)

### Step 2 — Scene & Mount

Configure the physical workcell before solving:
- **Target Grid (Optional):** Leave `OFF` to discover the full feasible workspace, or toggle `ON` to evaluate a `3D Box`, `2D Surface`, or `Cylinder` with custom position and Roll/Pitch/Yaw.
- **Workpiece Reach Study (STL / OBJ):** Score curved CAD surfaces (`Curved Panel`, `L-Bracket`, `Scan Dome`, or custom `.stl`/`.obj` uploads) along outward surface normals, render a per-vertex reachability heatmap in 3D, and export colored `.ply`.
- **Scene Obstacles & Clearance Margin:** Add `Workbench`, `Rear Wall`, `Side Guard`, or `Overhead Hood` boxes, drag them directly in 3D via ROS 2 `InteractiveMarkers`, and enforce a signed **`coal::distance` Clearance Margin** (`0–150 mm`).
- **Robot Base Mount:** Switch between `Table`, `Pedestal`, `Ceiling`, `Wall`, and `Tilted` (35°), or fine-tune `Base X / Y / Z`.

![MagicReach Step 2 showing draggable Workbench Surface InteractiveMarker and Robot Base Mount presets](./assets/02-scene-and-obstacles.png)

![Workpiece Reach Study on Universal Robots UR5e showing Curved Panel vertex heatmap and surface normal ticks](./assets/07-workpiece-reach-study.png)

### Step 3 — Solve Workspace, Inscribed `SO(3)` Shapes & Replay

Click **3 Workspace** to run the multi-threaded C++20 3D Task-Space IK Capability Map (with live progress bar):
- **Sampling Granularity:** Choose `Coarse` (~500 pts), `Standard` (~1,400 pts), `Fine` (~3,000 pts), or `Ultra` (~5,000 pts).
- **Removable Active Constraint Chips (`×`):** Click `×` on any active chip (`-Z ±35°`, `Rz ±90°`, `2.0 kg`, `1-Branch`, obstacles) to relax it and watch the workspace expand live without switching tabs.
- **Reliability Threshold (`ρ(p)`):** Slide from `0%` (outer rim) to `100%` (guaranteed interior core); the sparkline shows volume vs. reliability.
- **Max Reach vs. Feasible Envelope:** Toggle the amber-gold **Max Reach** outer surface independently, or enable **`Samples`** to view the raw colored `PointCloud2` (`Feasible`, **`Reach Score`**, **`Clearance`**, `Dexterity`, `Torque`, `Speed`).
- **Base Placement Map (IRM):** Click **`Compute Base Heatmap`** to run an RM4D-inspired symmetry-reduced Inverse Reachability Map on the floor plane, highlighting the optimal base pose and 1-click **`Move Base Here`**.
- **Open-Standard Map Exports:** Open **`Report`** to inspect `Mean Reach Score`, `Scaled Manipulability`, and `Min Obstacle Clearance`, and download **`.PCD`** (PCL v0.7 / Open3D), **`.CSV`**, **HTML**, **MD**, or **JSON**.

![MagicReach Step 3 showing solved Feasible Iso-Surface, amber-gold Max Reach surface, Sampling Granularity, and removable chips](./assets/03-solved-iso-and-max-reach.png)

| Base Placement Map (IRM) Floor Heatmap | Signed Clearance (`60 mm`) + `Reach Score` Cloud |
| :---: | :---: |
| ![IRM Base Placement floor heatmap with Optimal Base 100% ring](./assets/08-base-placement-irm.png) | ![KUKA Rear Wall with 60 mm Clearance Margin and Reach Score point cloud](./assets/09-clearance-and-reach-score.png) |
| *RM4D symmetry lookup + exact top-6 verification finds `Best (0.54, 0.61) m`.* | *Signed `coal::distance` carves out the wall + `60 mm` safety buffer.* |

#### Arbitrary `SO(3)` Inscribed Shapes & Live Solution Replay

Select `Sphere`, `Ellips.`, `Cyl.`, or `Cuboid` to extract the **largest volume shape in any 3D orientation (`SO(3)`)** that fits strictly inside the feasible iso-surface:

| Rotated `SO(3)` Inscribed Cuboid | Rotated `SO(3)` Inscribed Cylinder + Live Replay | Rotated `SO(3)` Inscribed Ellipsoid |
| :---: | :---: | :---: |
| ![Tilted SO(3) Inscribed Cuboid inside UR5e feasible envelope](./assets/04-so3-inscribed-cuboid.png) | ![Tilted SO(3) Inscribed Cylinder with live UR5e Solution Replay inside it](./assets/04-so3-inscribed-cylinder.png) | ![Tilted SO(3) Inscribed Ellipsoid inside UR5e feasible envelope](./assets/04-so3-inscribed-ellipsoid.png) |
| *345.9 L (43 × 88 × 92 cm) rotated cleanly inside the dome.* | *370.8 L (Ø 112 × 37 cm) with arm replaying poses strictly inside.* | *240.3 L (78 × 77 × 77 cm) aligned to principal axes.* |

Click **Replay Robot Solutions** to animate the real arm visiting collision-free sampled poses inside the active green volume.

#### Cross-Section Slice & 6-DOF SVD Singularities

Use the bottom-left **Slice** bar (`3D`, `XY`, `XZ`, `YZ`) to cut through the workspace and inspect interior dead zones and crimson 6-DOF SVD singularity markers:

![MagicReach XZ cross-section slice cutaway revealing interior workspace and SVD singularities](./assets/05-slice-and-singularities.png)

---

## 3. Sharing, Snapshots & Keyboard Shortcuts

- **`Share` (Top Header):** Copies a permalink URL encoding the exact arm, mount, constraints, granularity, and shape (add `&solve=1` to auto-solve on open).
- **`Copy MD` (Top Header):** Copies a GitHub/Notion/Slack-ready Markdown workspace brief table with all volumes, constraints, and permalink.
- **`PNG` (Top-Right Viewport):** Exports a crisp CAD spec-card PNG snapshot with robot specs, volumes, and constraints stamped at the bottom-left.
- **Camera Presets:** `Iso`, `Top`, `Front`, `Side` buttons in the bottom-left bar.

| Key | Action |
| --- | --- |
| `1` / `2` / `3` | Switch to Step 1, Step 2, or Step 3 (Solve) |
| `Space` | Start / Stop Solution Replay (Step 3) |
| `R` / `T` / `F` / `V` | Camera: Isometric / Top / Front / Side |
| `M` | Toggle amber-gold Max Reach surface |
| `S` | Save CAD Spec-Card PNG snapshot |
| `?` | Toggle Keyboard Shortcuts overlay |
| `Esc` | Close open overlays |

---

## 4. Troubleshooting & Next Steps

- **Header says ROS 2 router offline:** Make sure `pixi run router` and `pixi run ros-node` are running (or launch all three together with `pixi run dev`).
- **Payload overload (`0 L` feasible):** If requested payload exceeds the arm's datasheet rating (e.g., `1.5 kg` on `widowx-250-6dof`), MagicReach accurately reports `0 L` with a red overload warning—drop the payload or pick a higher-rated arm.
- **Next:** Follow **[Tutorial 1: Desktop Pick-and-Place with Seeed reBot Arm B601](./tutorials/01-desktop-pick-and-place-rebot.md)** or automate analysis with **[Headless CLI & AI Agent Guide](./cli-and-agents.md)**.
