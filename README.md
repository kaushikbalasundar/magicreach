# MagicReach

> **Understand MagicReach in 30 Seconds**
>
> **What it is:** A 3D robotic workspace studio and headless kinematic CLI that answers one engineering question fast: *"Can this robot arm actually perform my task—and what mount or arm maximizes its useful workspace?"*
>
> **How it works in 3 steps:**
> 1. **Pick or Upload an Arm:** Choose from **12 built-in arms** (Industrial, Medical KUKA LBR Med, Hobbyist/Embodied-AI incl. Seeed reBot B601 & LeRobot SO-101) or drop a custom `.urdf` / `.zip` (with STL/OBJ/DAE meshes).
> 2. **Describe Constraints in Plain English:** Type your task (zone size, payload, approach angle, obstacles). MagicReach asks clickable clarifying questions and maps the **3D useful workspace** in real time.
> 3. **Envision & Decide in 30 Seconds:** Preview optimal mounts (tabletop, pedestal, overhead ceiling, rear-wall, 35° tilted, angled wrist TCP) and alternative arms as live **3D holographic ghosts**, read the **30-Second Decision Brief** (`GO` / `CONDITIONAL` / `NO-GO`), and export HTML/Markdown/JSON reports.

```text
$ npm run cli -- optimize-config --arm seeed-rebot-b601 --center 0.35,0,0.14 --size 0.32,0.26,0.12 --approach top-down --payload 0.8 --brief

[CONDITIONAL] Partially viable: Seeed reBot Arm B601 covers 66.7% — a mount adjustment can optimize it.
Why:    33% of target points collide with Workbench Surface — elevate base on a pedestal or invert mount above workspace.
Action: Switch Seeed reBot Arm B601 to "Elevated Pedestal Mount" to lift coverage from 66.7% → 100% (+33.3%).
Checks: Task Coverage=66.7% (WARN) | Dexterity=54% (PASS) | Torque Safety=38.4% (PASS) | Obstacle Clearance=67% (FAIL)
```

---

## Documentation Hub

Every guide opens with a **30-second executive summary** followed by full technical details:

| Guide | What You'll Learn | Audience |
| --- | --- | --- |
| **[Architecture & Coordinate Frames](./docs/architecture.md)** | System topology, Web Worker pipeline, ROS Z-up ↔ Three.js Y-up basis math, file map | Engineers & Contributors |
| **[Kinematics, Workspace & Scoring Math](./docs/kinematics-math.md)** | URDF transforms, 6×N Jacobian, Yoshikawa manipulability ellipsoids, DLS IK, static gravity torque, Go/No-Go thresholds | Robotics Engineers |
| **[12-Arm Catalog & Custom URDF/ZIP Guide](./docs/robot-catalog-and-urdf.md)** | Full specs for all 12 Industrial, Medical, and Hobbyist arms + uploading `.urdf` / `.zip` mesh bundles | Hardware & Sim Users |
| **[AI Task Assistant & Configuration Envisioner](./docs/ai-assistant-and-optimizer.md)** | Natural-language constraint extraction, clarifying questions, BYOK Gemini/OpenAI/Anthropic setup, 6 mount archetypes | End Users & Product Teams |
| **[Headless CLI & AI Agent Integration](./docs/cli-and-agents.md)** | All 6 CLI commands, `--brief` 30-second output, JSON schemas, CI/CD usage | AI Agents & Automation |
| **[AGENTS.md](./AGENTS.md)** | Direct decision playbook for autonomous coding/robotics agents choosing mounts and arms | Autonomous AI Agents |

---

## High-Level System Map

```mermaid
flowchart LR
    U[User / AI Agent] -->|Plain English or CLI flags| NL[Task AI Assistant<br/>Gemini / OpenAI / Claude / Local NLP]
    U -->|Pick 1 of 12 arms<br/>or Upload .URDF / .ZIP| URDF[URDF & Mesh Parser<br/>ROS Z-up Chain]
    NL -->|Clarifying Questions &<br/>TaskConstraintSpec| WK[Kinematics Engine<br/>Web Worker / Node CLI]
    URDF --> WK
    WK -->|FK, DLS IK, Jacobian,<br/>Torque & Collisions| VIZ[3D Workspace Studio<br/>Three.js WebGL]
    WK -->|6 Mount Archetypes +<br/>12-Arm Benchmark| OPT[Configuration Envisioner<br/>Live 3D Ghost Overlay]
    WK --> BRIEF[30-Second Decision Brief<br/>UI Report / HTML / MD / JSON / CLI]
```

---

## Quick Start

### 1. Run the Interactive 3D Web Studio
```bash
npm install
npm run dev
```
Open [http://localhost:3000](http://localhost:3000). Everything works immediately with **zero API keys required**.

### 2. Optional: Enable Gemini, OpenAI, or Anthropic for Richer NL Chat
Copy `.env.example` to `.env.local` and set any provider key (or paste a session key in the in-app **Settings** modal):
```bash
cp .env.example .env.local
```

### 3. Run the Headless CLI (30-Second Brief or Full JSON)
```bash
# Instant 30-second decision brief for Seeed reBot Arm B601
npm run cli -- optimize-config --arm seeed-rebot-b601 --center 0.35,0,0.14 --size 0.32,0.26,0.12 --approach top-down --payload 0.8 --brief

# Full structured JSON workspace analysis for KUKA LBR Med 7
npm run cli -- analyze --arm kuka-lbr-med-7 --center 0.45,0,0.22 --size 0.36,0.32,0.20 --approach top-down --payload 3.5

# List all 12 curated arms
npm run cli -- list-arms

# Validate a custom URDF or ZIP mesh bundle
npm run cli -- validate-urdf --urdf ./my_robot.urdf
```

---

## Feature Summary

- **12 Curated Arms Across 3 Domains:**
  - **Industrial (5):** UR5e, UR10e, Franka Emika Panda (7-DOF), ABB IRB 120, FANUC LR Mate 200iD
  - **Medical / Certified 7-DOF (2):** KUKA LBR Med 7 R800, KUKA LBR Med 14 R820
  - **Hobbyist & Embodied AI (5):** Seeed reBot Arm B601, LeRobot SO-101, Interbotix WidowX 250 6DOF, uFactory xArm 6, ROBOTIS OpenManipulator-X
- **Interactive 3D Studio:** 5 visualization modes (`Useful`, `Dexterity`, `Torque`, `Voxels`, `Target Grid`), `XY`/`XZ`/`YZ` cross-section slicer, Click-to-IK posing with 3D Yoshikawa manipulability ellipsoid, live joint jogger, and translucent 3D Ghost mount/arm comparison.
- **30-Second Executive Brief Everywhere:** Instant `GO` / `CONDITIONAL` / `NO-GO` verdict, 1-sentence root cause, #1 highest-leverage fix (with one-click **Apply Top Fix**), and a 4-metric health strip (`Task Coverage`, `Dexterity`, `Torque Safety`, `Obstacle Clearance`) across the UI, exported HTML/Markdown/JSON reports, and CLI `--brief` output.

---

## Development & Verification Commands

| Command | Purpose |
| --- | --- |
| `npm run dev` | Start Next.js 15 dev server at `http://localhost:3000` |
| `npm test` | Run Vitest unit suite (`tests/kinematics.test.ts`) |
| `npm run build` | Type-check, lint, and build production bundle |
| `npm run cli -- help` | Display full headless CLI reference |
