# Getting Started with MagicReach

This guide walks you from a fresh checkout to your first 3D workspace analysis, mount optimization, and exported kinematic report in under 5 minutes.

---

## 1. Install & Launch

MagicReach runs as a unified **Pixi + ROS 2** workspace (recommended), or as a standalone Node.js web app if you only want the browser studio.

### Option A: Pixi + ROS 2 (Recommended — Works on Linux, macOS & Windows)
If you have [Pixi](https://pixi.sh) installed:
```bash
git clone https://github.com/kaushikbalasundar/magicreach.git
cd magicreach

pixi install             # Installs ROS 2 Jazzy + Node.js 22 + Python 3.12 + colcon
pixi run web-install     # Installs web UI packages
pixi run build-ros       # Compiles the ROS 2 magicreach_ros package
pixi run web-dev         # Opens the 3D Studio at http://localhost:3000
```
*(Want both the ROS 2 node and the 3D Studio running together? Use `pixi run dev`.)*

### Option B: Web Studio Only (Node.js 22+)
```bash
npm install
npm run dev
```

Open **[http://localhost:3000](http://localhost:3000)** in your browser. No API keys or accounts are needed—MagicReach ships with a built-in robotics NLP engine and local browser Web Worker kinematics solver.

---

## 2. A 60-Second Guided Tour of the 3D Studio

When MagicReach opens, you will see three main areas:

### A. Top Header Bar
- **Active Arm Pill:** Shows which robot is loaded (default: *Universal Robots UR5e*), its degrees of freedom (DOF), reach, and rated payload.
- **Live Verdict Badge:** Shows at a glance whether your current setup is `OPTIMAL` (green), `VIABLE` (blue), `MARGINAL` (amber), or `INFEASIBLE` (red), along with the exact target coverage percentage.
- **Action Buttons:**
  - **Envision Configs** — Jumps straight to mount & alternative-arm suggestions (and shows a green `+XX%` badge whenever MagicReach spots an easy coverage boost!).
  - **Kinematic Report** — Opens the interactive engineering report drawer with the 30-Second Decision Brief and HTML/Markdown/JSON export buttons.
  - **.URDF** — Downloads the currently loaded robot as a valid ROS 2 / MoveIt 2 `.urdf` file.
  - **AI Settings** — Optional modal to connect Google Gemini, OpenAI, or Anthropic Claude (or keep the zero-key Built-in Engine).

### B. Left Control Studio (3 Tabs)
1. **Task AI:** Type what you want the robot to do in everyday English (e.g., *"Pick 1.5 kg parts from a 45×35 cm tray from above"*). MagicReach updates the 3D scene immediately and asks **clickable clarifying questions** for anything you left out (such as payload weight, approach tilt angle, or surrounding walls). You can also open the **Active Task Constraints** drawer at the bottom of the chat to tweak sliders directly.
2. **Arms & URDF:** Switch between **12 built-in arms** across *Industrial*, *Medical* (KUKA LBR Med 7 & 14), and *Hobbyist / Embodied AI* (Seeed reBot B601, LeRobot SO-101, WidowX 250, xArm 6, OpenManipulator-X), or drag-and-drop your own `.urdf` or `.zip` (URDF + STL/OBJ/DAE meshes). Includes quick mount presets (*Tabletop*, *Pedestal*, *Ceiling*, *Wall*, *Tilted*) and base/TCP offset sliders.
3. **Envision:** Shows ranked physical mountings and alternative arms that increase useful workspace for your exact task. **Hover or click `Ghost`** on any card to overlay a glowing purple 3D ghost of that configuration right beside your current arm, then click **`Apply`** to adopt it.

### C. Interactive 3D Viewport
- **Orbit / Pan / Zoom:** Left-drag to rotate, right-drag to pan, scroll to zoom.
- **5 Visualization Modes (Top-Left):**
  - `Useful` — Green points pass *every* constraint; blue points are reachable geometrically but fail approach/dexterity; dark slate points are blocked or overloaded.
  - `Dexterity` — Color heatmap from deep blue (near singularity) to emerald/gold (peak Yoshikawa manipulability).
  - `Torque` — Green (<65% motor load), amber (65–100%), red (static torque overload).
  - `Voxels` — Semi-transparent 3D volumetric cubes showing the shape and volume (in Liters) of the useful envelope.
  - `Target Grid` — Focuses purely on the IK probe spheres inside your target box so you can see exactly which corners pass or fail.
- **Click-to-IK + 3D Ellipsoid (Top-Right):** With `Click-to-IK Active` on, click any spot on the cyan target box or workspace cloud. The arm solves Inverse Kinematics immediately, moves to that pose, and displays its **3D Manipulability Ellipsoid** at the gripper tip alongside live position error, tilt error, isotropy, torque %, and collision status.
- **Cross-Section Slicer (Bottom-Left):** Switch from `3D` to `XY` (horizontal), `XZ` (side), or `YZ` (front) and drag the slider to slice cleanly through the interior of the workspace like an MRI scan.
- **Joint Jogger (Bottom-Right `Joints` button):** Manually move any joint slider within its URDF limits or reset to the neutral `Home` pose.

---

## 3. How to Read the 30-Second Decision Brief

Click **Kinematic Report** in the top bar (or pass `--brief` to the CLI) to read the **30-Second Decision Brief** at the top of the report:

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
- **Where should I go next?** Jump right into **[Tutorial 1: Setting Up a Seeed reBot Arm B601 for Desktop Pick-and-Place](./tutorials/01-desktop-pick-and-place-rebot.md)** for a complete hands-on walkthrough!
