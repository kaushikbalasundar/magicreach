# MagicReach

![MagicReach 3D Robotic Workspace Studio Walkthrough](./docs/assets/magicreach-demo.gif)

*[Download full 1280×800 walkthrough video (.mp4)](./docs/assets/magicreach-demo.mp4)*

## Overview

**MagicReach** is a 3D robotic workspace studio and headless kinematic CLI that answers one engineering question fast: *"Can this robot arm actually perform my task—and what mount or arm maximizes its useful workspace?"*

### How It Works in 3 Steps
1. **Pick or Upload an Arm:** Choose from **12 built-in arms** (Industrial, Medical KUKA LBR Med, Hobbyist/Embodied-AI incl. Seeed reBot B601 & LeRobot SO-101) or drop a custom `.urdf` / `.zip` (with STL/OBJ/DAE meshes).
2. **Describe Constraints in Plain English:** Type your task (zone size, payload, approach angle, obstacles) or edit exact dimensions directly in the CAD controls. MagicReach asks clickable clarifying questions and maps the **3D useful workspace** in real time.
3. **Optimize & Decide Fast:** Compare optimal mounts (tabletop, pedestal, overhead ceiling, rear-wall, 35° tilted, angled wrist TCP) and alternative arms with live **3D ghost previews**, read the **Decision Brief** (`GO` / `CONDITIONAL` / `NO-GO`), and export HTML/Markdown/JSON reports.

```text
$ pixi run cli optimize-config --arm seeed-rebot-b601 --center 0.35,0,0.14 --size 0.32,0.26,0.12 --approach top-down --payload 0.8 --brief

[CONDITIONAL] Partially viable: Seeed reBot Arm B601 covers 66.7% — a mount adjustment can optimize it.
Why:    33% of target points collide with Workbench Surface — elevate base on a pedestal or invert mount above workspace.
Action: Switch Seeed reBot Arm B601 to "Elevated Pedestal Mount" to lift coverage from 66.7% → 100% (+33.3%).
Checks: Task Coverage=66.7% (WARN) | Dexterity=54% (PASS) | Torque Safety=38.4% (PASS) | Obstacle Clearance=67% (FAIL)
```

---

## Documentation Hub

New to MagicReach? Start with the **[Documentation Home](./docs/README.md)** (includes a plain-English robotics glossary) or jump straight into a hands-on tutorial:

| Guide | What You'll Learn | Audience |
| --- | --- | --- |
| **[Getting Started Guide](./docs/getting-started.md)** | Install with Pixi, visual tour of the 3D Studio, and how to read the Decision Brief | Everyone *(Start here!)* |
| **[Robotics Reach & Manipulability Fundamentals](./docs/robotics-fundamentals.md)** | Plain-English visual guide to DOF, useful workspace, FK/IK, the Jacobian, singularities, ellipsoids, and torque | Beginners & Engineers |
| **[Step-by-Step Tutorials](./docs/tutorials/README.md)** | 3 real worked examples: [Seeed reBot Pick-and-Place](./docs/tutorials/01-desktop-pick-and-place-rebot.md), [KUKA LBR Med 7 + ROS 2](./docs/tutorials/02-medical-ultrasound-kuka-lbr-med.md), and [Custom URDFs & AI Agents](./docs/tutorials/03-custom-urdf-and-ai-agents.md) | Hands-On Learners |
| **[Pixi & ROS 2 Guide](./docs/pixi-and-ros2.md)** | `pixi.toml` (RoboStack Jazzy / Kilted / RViz2), `magicreach_ros` topics, services, launch files, `colcon` workflow | ROS 2 & Pixi Users |
| **[12-Arm Catalog & Custom URDF/ZIP Guide](./docs/robot-catalog-and-urdf.md)** | Full specs for all 12 Industrial, Medical, and Hobbyist arms + uploading `.urdf` / `.zip` mesh bundles | Hardware & Sim Users |
| **[AI Task Assistant & Configuration Envisioner](./docs/ai-assistant-and-optimizer.md)** | Natural-language constraint extraction, clarifying questions, BYOK Gemini/OpenAI/Anthropic setup, 6 mount archetypes | End Users & Product Teams |
| **[Headless CLI & AI Agent Integration](./docs/cli-and-agents.md)** | All 6 CLI commands, `--brief` output, JSON schemas, CI/CD usage | AI Agents & Automation |
| **[Architecture & Coordinate Frames](./docs/architecture.md)** | System topology, Web Worker pipeline, ROS Z-up ↔ Three.js Y-up basis math, file map | Engineers & Contributors |
| **[Kinematics, Workspace & Scoring Math](./docs/kinematics-math.md)** | URDF transforms, 6×N Jacobian, Yoshikawa manipulability ellipsoids, DLS IK, static gravity torque, Go/No-Go thresholds | Robotics Engineers |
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
    WK --> BRIEF[Decision Brief<br/>UI Report / HTML / MD / JSON / CLI]
```

---

## Quick Start (Pixi + ROS 2)

MagicReach is a unified **Pixi + ROS 2** workspace (`pixi.toml`) using RoboStack ROS 2 Jazzy (default) or Kilted (`-e kilted`) alongside Node.js 22 — zero Docker required.

### 1. Provision Everything with Pixi
```bash
pixi install             # Installs ROS 2 Jazzy + Node.js 22 + Python 3.12 + colcon
pixi run web-install     # Installs 3D web studio packages
pixi run build-ros       # Builds ros2_ws/src/magicreach_ros with colcon
```

### 2. Run the 3D Web Studio + ROS 2 Together
```bash
pixi run dev             # Launches ROS 2 magicreach_ros node + http://localhost:3000
# Or run them individually:
pixi run web-dev         # 3D Web Studio only (works with zero API keys)
pixi run ros-brief       # One-shot ROS 2 node printing the Decision Brief
pixi run -e desktop ros-rviz   # Launch ROS 2 + robot_state_publisher + RViz2
```

### 3. Optional: Enable Gemini, OpenAI, or Anthropic for Richer NL Chat
Copy `.env.example` to `.env.local` and set any provider key (or paste a session key in the in-app **Settings** modal):
```bash
cp .env.example .env.local
```

### 4. Run the Headless CLI (Decision Brief or Full JSON)
```bash
# Instant Go/No-Go decision brief for Seeed reBot Arm B601
pixi run brief

# Full structured JSON workspace analysis for KUKA LBR Med 7
pixi run cli analyze --arm kuka-lbr-med-7 --center 0.45,0,0.22 --size 0.36,0.32,0.20 --approach top-down --payload 3.5

# Export any built-in arm as a ROS 2 / MoveIt 2 URDF
pixi run cli export-urdf --arm seeed-rebot-b601 > rebot.urdf
```

---

## Feature Summary

- **12 Curated Arms Across 3 Domains:**
  - **Industrial (5):** UR5e, UR10e, Franka Emika Panda (7-DOF), ABB IRB 120, FANUC LR Mate 200iD
  - **Medical / Certified 7-DOF (2):** KUKA LBR Med 7 R800, KUKA LBR Med 14 R820
  - **Hobbyist & Embodied AI (5):** Seeed reBot Arm B601, LeRobot SO-101, Interbotix WidowX 250 6DOF, uFactory xArm 6, ROBOTIS OpenManipulator-X
- **Interactive 3D Studio:** 5 visualization modes (`Useful`, `Dexterity`, `Torque`, `Voxels`, `Target Grid`), `XY`/`XZ`/`YZ` cross-section slicer, Click-to-IK posing with 3D Yoshikawa manipulability ellipsoid, live joint jogger, and translucent 3D Ghost mount/arm comparison.
- **At-a-Glance Decision Brief Everywhere:** Instant `GO` / `CONDITIONAL` / `NO-GO` verdict, 1-sentence root cause, #1 highest-leverage fix (with one-click **Apply Top Fix**), and a 4-metric health strip (`Task Coverage`, `Dexterity`, `Torque Safety`, `Obstacle Clearance`) across the UI, exported HTML/Markdown/JSON reports, and CLI `--brief` output.

---

## Development & Verification Commands

| Command | Purpose |
| --- | --- |
| `pixi run dev` | Start both ROS 2 `magicreach_ros` node and Next.js 3D Studio |
| `pixi run build-ros` | Compile `ros2_ws/src/magicreach_ros` via `colcon` |
| `pixi run test` | Run BOTH Vitest (TS) and Pytest (ROS 2) test suites |
| `pixi run web-build` | Type-check, lint, and build production Next.js bundle |
| `pixi run cli help` | Display full headless CLI reference |
