# Getting Started with MagicReach

This guide walks you from a fresh checkout to your first 3D workspace analysis, mount optimization, and exported kinematic report in under 5 minutes.

---

## 1. Install & Launch with Pixi

MagicReach is managed end-to-end by **[Pixi](https://pixi.sh)**, which automatically provisions ROS 2 Lyrical (via RoboStack), Node.js 22, Python 3.14, and `colcon` on Linux, macOS, and Windows—no manual system setup or Docker needed.

```bash
git clone git@github.com:kaushikbalasundar/magicreach.git
cd magicreach

pixi install             # Installs ROS 2 Lyrical + Node.js 22 + Python 3.14 + colcon
pixi run web-install     # Installs 3D web studio packages
pixi run build-ros       # Compiles the ROS 2 magicreach_ros package
pixi run web-dev         # Opens the 3D Studio at http://localhost:3000
```

*(Want both the ROS 2 node and the 3D Studio running together? Use `pixi run dev`.)*

Open **[http://localhost:3000](http://localhost:3000)** in your browser. No API keys or accounts are needed—MagicReach ships with a built-in robotics NLP engine and local browser Web Worker kinematics solver.

---

## 2. Visual Tour of the 3D Studio

MagicReach is organized into **three visual zones** so you can go from a plain-English task to a verified robot mount in under a minute:

```mermaid
flowchart TB
    TOP["① Top Command Bar — Active Arm • Live Verdict Badge • Envision (+XX%) • Kinematic Report • .URDF • AI Settings"]
    subgraph MAIN["Interactive Studio"]
      direction LR
      LEFT["② Left Control Studio<br/>• Task AI (NL Chat + Clarifying Chips)<br/>• Arms & URDF (12 Arms + .URDF/.ZIP)<br/>• Envision (Mounts + 3D Ghost Overlay)"]
      VIEW["③ Live 3D WebGL Viewport<br/>• 5 Heatmap/Voxel Modes<br/>• Click-to-IK + 3D Ellipsoid<br/>• XY/XZ/YZ Cross-Section Slicer"]
    end
    TOP --> MAIN
```

---

### ① Studio Overview & Natural-Language Task AI

Describe your worktray, payload, approach direction, or surrounding walls in plain English. MagicReach highlights the extracted constraints as green badges, resizes the cyan 3D target volume immediately, and shows live reachability probes inside the box.

![MagicReach 3D Studio Overview with UR5e, Task AI, and Useful Workspace Cloud](./assets/01-studio-overview.png)

| What You're Seeing | How to Use It |
| --- | --- |
| **Top Header Bar** | Shows your loaded robot (`UR5e • 6-DOF • 850mm • 5kg`), live verdict badge, and a purple **`Envision Configs +73%`** badge whenever MagicReach spots a better mount. |
| **Left Panel — Task AI** | Chat in everyday English or open **Active Task Constraints** at the bottom to tweak distance, size, tilt cone, payload, and obstacles with sliders. |
| **3D Scene — Cyan Target Box** | Colored IK probe spheres show which exact spots pass (**green**), fail orientation/dexterity (**amber**), or fall out of reach (**red**), with a yellow arrow indicating your desired tool approach. |
| **3D Manipulability Ellipsoid** | The wireframe egg at the gripper tip visualizes dexterity in real time — notice the flat red disc above when the arm stands near its overhead shoulder singularity! |

---

### ② 12-Arm Catalog, Custom URDF/ZIP Upload & Cross-Section Slicer

Switch between **12 built-in Industrial, Medical (KUKA LBR Med), and Hobbyist/Embodied-AI arms** (like the **Seeed reBot Arm B601** and **LeRobot SO-101**) or drop in your own `.urdf` / `.zip` bundle. Toggle **Dexterity**, **Torque**, or **Voxels**, and slice through the interior of the workspace with the **Cross-Section Slicer**.

![MagicReach Arms & URDF Catalog with Seeed reBot Arm B601, Dexterity Heatmap, and XZ Cross-Section Slicer](./assets/02-arms-and-dexterity.png)

| Visual Tool | What It Reveals |
| --- | --- |
| **Upload `.URDF` or `.ZIP`** | Drop any URDF file (rendered cleanly with procedural links) or `.zip` bundle with `.stl`/`.obj`/`.dae` meshes. |
| **5 Viewport Modes (Top-Left)** | Switch instantaneously between `Useful`, `Dexterity` (Yoshikawa heatmap), `Torque` (motor load safety), `Voxels` (3D shell in Liters), and `Target Grid`. |
| **Cross-Section Slicer (Bottom-Left)** | Click `XY`, `XZ`, or `YZ` and drag the plane slider (`Y=0.15m`) to inspect interior dead zones and high-dexterity sweet spots like an MRI scan. |
| **Click-to-IK + Ellipsoid (Top-Right)** | Click any point in 3D to pose the arm live — here the reBot B601 shows a balanced **green** manipulability ellipsoid right above the worktray. |

---

### ③ Envision Configurations & 3D Ghost Comparison

When your default tabletop placement leaves dead zones, open **Envision** to see ranked mountings (*Optimized Tabletop*, *Elevated Pedestal*, *35° Forward-Tilted Pedestal*, *Overhead Ceiling Inverted*, *Rear Wall*, *45° Angled Wrist TCP*) plus alternative arms from the catalog.

![MagicReach Envision Tab ranking mount upgrades with +28% coverage gain](./assets/03-envision-configs.png)

- **Scan the gain badges:** Immediately spot upgrades like **`#1 35° Forward-Tilted Pedestal — 92.6% (+28%)`** or **`#2 Rear Wall Horizontal Mount — 92.6% (+28%)`** alongside Dexterity, Torque %, and composite Score.
- **Click `Ghost`:** Pins a glowing translucent purple 3D ghost of that candidate mount directly in the viewport so you can compare physical clearance visually before committing.
- **Click `Apply`:** Adopts the mount (or alternative arm) in one click and re-runs the full workspace analysis.

---

### ④ Interactive Kinematic Report & Decision Brief

Click **Kinematic Report** in the top header bar to open the slide-over engineering report — giving you an instant Go/No-Go verdict, root-cause diagnosis, one-click fix, and standalone **HTML**, **Markdown**, or **JSON** exports.

![MagicReach Interactive Kinematic Analysis Report showing the Decision Brief](./assets/04-kinematic-report-30s.png)

## 3. How to Read the Decision Brief

Right at the top of the report drawer (and via `pixi run cli ... --brief`):

1. **Decision Badge (`GO` / `CONDITIONAL` / `NO-GO`):**
   - **`GO` (≥ 88% useful coverage):** Your current arm and mount cleanly cover the task—you are ready for motion planning or physical build.
   - **`CONDITIONAL` (65%–87%):** Mostly works, and a small mount tweak (pedestal riser, tilted base, or angled tool bracket) will usually push it to 95–100%.
   - **`NO-GO` (< 65%):** Don't build this layout yet—read the `Why` and `Next Step` lines first.
2. **Why:** Explains in one sentence *which* constraint blocked the failing points (out of reach, approach angle too strict, obstacle collision, torque overload, or near-singularity).
3. **Next Step (with one-click `Apply Top Fix`):** Tells you the single best mount or arm change and the exact coverage gain (for example, `+25.9%`).
4. **4-Glance Health Strip:** Four `PASS` / `WARN` / `FAIL` tiles covering **Task Coverage**, **Dexterity**, **Torque Safety**, and **Obstacle Clearance**.

---

## 4. Common Troubleshooting

- **My custom `.urdf` shows simple cylinders instead of detailed CAD meshes:** Single `.urdf` uploads don't contain binary mesh files, so MagicReach automatically renders clean procedural link geometry while keeping kinematics 100% accurate. To render your real CAD meshes, zip your `.urdf` together with its `.stl`/`.obj`/`.dae` files and upload the `.zip`.
- **The AI Assistant says "Built-in AI" instead of Gemini / OpenAI / Claude:** MagicReach defaults to its zero-key built-in robotics NLP engine until you add an API key in `.env.local` (copied from `.env.example`) or paste a session key in the **Settings** modal.
- **Want a plain-English refresher on Jacobians, singularities, manipulability ellipsoids, and torque?** Read **[Robotics Reach & Manipulability Fundamentals](./robotics-fundamentals.md)**.
- **Where should I go next?** Jump right into **[Tutorial 1: Setting Up a Seeed reBot Arm B601 for Desktop Pick-and-Place](./tutorials/01-desktop-pick-and-place-rebot.md)** for a complete hands-on walkthrough!
