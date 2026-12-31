# MagicReach

**AI-powered 3D Robotic Workspace Analysis Studio, Configuration Optimizer, and Agent-Ready Kinematic Engine.**

Upload any custom `.urdf` (or `.zip` bundle with STL/OBJ/DAE meshes) or pick from **12 curated industrial, medical, and hobbyist/embodied-AI arms**, describe your task constraints in plain English, answer clarifying questions, visualize the **useful 3D workspace**, envision optimal mounting & arm configurations with live 3D ghost overlays, and export interactive kinematic reports.

---

## Key Features

- **12 Curated Robot Arms + Custom URDF / ZIP Upload**
  - **Industrial (5):** Universal Robots UR5e, Universal Robots UR10e, Franka Emika Panda (7-DOF), ABB IRB 120, FANUC LR Mate 200iD
  - **Medical / Surgical-Grade (2):** KUKA LBR Med 7 R800 (7-DOF), KUKA LBR Med 14 R820 (7-DOF)
  - **Hobbyist & Embodied AI (5):** Seeed reBot Arm B601 (6-DOF), LeRobot SO-101 (5-DOF), Interbotix WidowX 250 6DOF, uFactory xArm 6, ROBOTIS OpenManipulator-X (4-DOF)
  - Drag-and-drop single `.urdf` files (procedural fallback rendering) or `.zip` bundles with STL/OBJ/DAE meshes, plus one-click `.urdf` export for any built-in arm.

- **Natural Language Task Constraints + Clarifying Questions**
  - Describe target volumes, distances, approach orientations (top-down, horizontal insertion, custom tilt cone), payload weight, and obstacle keep-outs (workbenches, walls, bin rims, overhead enclosures).
  - Automatically asks clickable clarifying questions for unspecified constraints.
  - Works **out of the box with zero API keys** via the built-in robotics NLP engine, and optionally connects to **Google Gemini**, **OpenAI**, or **Anthropic** (via `.env.local` or in-app BYOK Settings).

- **Interactive 3D Workspace Studio (Three.js + Web Worker Kinematics)**
  - **5 Visualization Modes:** Useful Workspace Envelope, Yoshikawa Manipulability Heatmap, Static Torque Safety Map, 3D Volumetric Voxel Shell, and Target IK Grid.
  - **Live Cross-Section Slicer:** Slice through `XY`, `XZ`, or `YZ` planes to inspect interior singularities and dead zones.
  - **Click-to-IK Live Arm Posing:** Click anywhere on the target zone or workspace cloud to solve damped-least-squares IK in real time and display the **3D Manipulability Ellipsoid** at the TCP.

- **Configuration Envisioner (Mounting + Tooling + Cross-Arm Benchmark)**
  - Automatically evaluates tabletop-optimized, elevated pedestal, overhead ceiling inverted, 35° forward-tilted pedestal, rear-wall mount, and 45° angled TCP wrist brackets — plus benchmarks alternative arms from the catalog.
  - Hover or pin **Ghost** to preview any candidate as a holographic 3D overlay right beside your current arm.

- **Interactive Kinematic Analysis Report**
  - KPI dashboard, bottleneck diagnostics, target-zone constraint breakdown, Yoshikawa manipulability histogram, joint-limit utilization & static gravity-torque safety matrix, and one-click export to **Standalone HTML**, **Markdown**, and **JSON**.

- **Agent-Ready Headless CLI + [`AGENTS.md`](./AGENTS.md)**
  - AI agents can run `analyze`, `optimize-config`, `compare-arms`, `check-pose`, `list-arms`, and `validate-urdf` with strict JSON outputs and follow the decision tree in `AGENTS.md`.

---

## Quick Start

```bash
npm install
npm run dev
```

Open [http://localhost:3000](http://localhost:3000).

### Optional: Configure an LLM Provider
Copy `.env.example` to `.env.local` and add a key (or enter one in the in-app Settings modal):
```bash
cp .env.example .env.local
```

### Run Headless CLI (for Agents & Automation)
```bash
# List all 12 built-in industrial, medical, and hobbyist arms
npm run cli -- list-arms

# Analyze Seeed reBot Arm B601 on a tabletop pick-and-place zone
npm run cli -- analyze --arm seeed-rebot-b601 --center 0.35,0,0.12 --size 0.35,0.3,0.14 --approach top-down --payload 0.8

# Envision best mounts + alternative arms for a medical task
npm run cli -- optimize-config --arm kuka-lbr-med-7 --center 0.45,0,0.22 --size 0.36,0.32,0.20 --approach top-down --payload 3.5

# Solve IK + manipulability + torque for a single 3D pose
npm run cli -- check-pose --arm ur5e --target 0.48,0.1,0.22 --approach top-down --payload 2.0
```

### Run Tests & Production Build
```bash
npm test
npm run build
```

---

## Architecture

- `src/lib/kinematics/` — Pure TypeScript ROS-Z-up kinematics engine (`urdf-parser.ts`, `math.ts`, `fk-ik.ts`, `workspace.ts`, `optimizer.ts`) shared across Browser Web Workers, Next.js UI, Node CLI, and Vitest.
- `src/lib/robots/` — Parametric URDF generator & 12-arm catalog (Industrial, Medical, Hobbyist).
- `src/lib/assistant/` — Natural-language constraint parser, clarifying-question engine, and multi-provider LLM client.
- `src/workers/kinematics.worker.ts` — Off-main-thread workspace & optimizer compute worker.
- `bin/magicreach.ts` & `AGENTS.md` — Headless agent CLI & kinematic decision playbook.
