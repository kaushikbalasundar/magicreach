# MagicReach

<p>
  <a href="https://github.com/kaushikbalasundar/magicreach/actions/workflows/ci.yml"><img src="https://github.com/kaushikbalasundar/magicreach/actions/workflows/ci.yml/badge.svg" alt="CI"></a>
  <img src="https://img.shields.io/badge/C%2B%2B-20-00599C" alt="C++20">
  <img src="https://img.shields.io/badge/ROS%202-Lyrical%20%7C%20rmw__zenoh-22314E" alt="ROS 2 Lyrical rmw_zenoh">
  <img src="https://img.shields.io/badge/Pixi-linux--64%20%7C%20osx--arm64-EAB308" alt="Pixi">
  <a href="AGENTS.md"><img src="https://img.shields.io/badge/agent--ready-8A2BE2" alt="Agent-ready"></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/license-Apache--2.0-blue" alt="Apache-2.0"></a>
</p>

![MagicReach 3D Robotic Workspace Studio Walkthrough](./docs/assets/magicreach-demo.gif)

*[Download full 1280×720 live interactive Web Studio + RViz2 demo video (.mp4)](./docs/assets/magicreach-demo.mp4)*

## Overview

**MagicReach** is a C++20 robotic workspace analyzer, ROS 2 Lyrical node, and interactive 3D studio backed by **Pinocchio 4.1**, **TRAC-IK 2.2**, and **Coal 3.0**. It answers one engineering question fast: *"Can this robot arm actually perform my task—and what mount, arm, or usable 3D volume maximizes performance?"*

Use MagicReach to evaluate **12 built-in robot arms** (Industrial, Medical KUKA LBR Med, Hobbyist/Embodied-AI including Seeed reBot B601 & LeRobot SO-101) or custom `.urdf` / `.zip` bundles, enforce real-world constraints (approach cone, continuous Tool-Z spin, rated payload, gravity torque, isotropic TCP speeds, signed `coal::distance` clearance margins, and single-branch continuity), score **STL/OBJ workpiece surfaces**, compute **RM4D base-placement heatmaps (IRM)**, carve out the **largest arbitrarily oriented `SO(3)` Sphere, Ellipsoid, Cylinder, or Cuboid**, and export **`.pcd` / `.csv` / `.ply`**.

```text
$ pixi run cli analyze --arm ur5e --approach top-down --payload 2.0 --brief

[GO] Ready to deploy: Universal Robots UR5e yields 2843.9 L feasible workspace (80.3% of max reach).
Why:    Workspace satisfies reach, approach, collision, gravity torque, velocity, and dexterity constraints.
Action: Proceed with current mount configuration or run Optimize to compare mounts and arms.
Stats:  Useful=2843.9 L | v_max=0.61 m/s | w_max=126 deg/s | Torque=49.1%
```

### How It Works in 3 Steps

1. **Step 1 — Arm & SE(3) Motion:** Pick 1 of 12 arms (or upload `.urdf`/`.zip`), define the approach cone (`-Z`, `+Z`, `±X`, `±Y`, or `Custom`), continuous Tool-Z axial spin (`Δθz`), payload (auto-checked against rated max payload), tool length, TCP speed limits, and `1-Branch` continuity.
2. **Step 2 — Scene, Workpiece & Clearance:** Optionally enable a 3D Target Grid (`Box`, `Surface`, or `Cylinder` with RPY), run a **Workpiece Reach Study** (`Curved Panel`, `L-Bracket`, `Scan Dome`, or custom `.stl`/`.obj` upload) with surface-normal IK & vertex heatmaps, add draggable 3D Coal obstacles with a signed **`Clearance Margin`** (`0–150 mm`), and pick a base mount (`Table`, `Pedestal`, `Ceiling`, `Wall`, or `35° Tilted`).
3. **Step 3 — Solve, Base Heatmap (IRM) & Share:** Solve the multi-threaded 3D Task-Space IK Capability Map at `Coarse`, `Standard`, `Fine`, or `Ultra` granularity; inspect the **Feasible Iso-Surface**, **Max Reach**, **arbitrary `SO(3)` inscribed shapes**, **6-DOF SVD singularities**, **`Reach Score`/`Clearance` point clouds**, and **RM4D Base Placement Map (IRM)** (`Move Base Here`); run **Solution Replay**; relax constraints live via removable chips (`×`); and export **`.PCD`**, **`.CSV`**, **`.PLY`**, **Shareable Permalinks**, **Markdown briefs**, **CAD PNG snapshots**, or **HTML/JSON reports**.

---

## Core Concepts at a Glance

- **Reachable vs. Feasible Workspace:** *Reachable* means the TCP can touch a point; *Feasible* means it reaches that point within your approach cone, Tool-Z spin, Coal collision clearance, Pinocchio gravity-torque limits, velocity polytope, and singularity margin.
- **Arbitrary `SO(3)` Inscribed Shapes:** Sphere, Ellipsoid, Cylinder, and Cuboid are **freely rotated in 3D (`SO(3)`)**—seeded via global/local PCA, radial-tangential frames, and 2-stage rotational polish—to encompass the largest volume strictly inside the feasible iso-surface.
- **Single-Branch Continuity (`1-Branch`):** Optional 6-connected BFS flood-fill guaranteeing smooth neighbor-to-neighbor joint transitions with zero discontinuous flips (shoulder, elbow, wrist, or redundant joints).

New to these concepts? Read the plain-English **[Robotics Reach & Manipulability Fundamentals](./docs/robotics-fundamentals.md)** guide.

---

## System Architecture

```mermaid
flowchart LR
    U["Human Engineer<br/>(Browser / Terminal)"] -->|"URL / Interactive Controls"| WEB["Next.js 15 Web Studio<br/>(zenoh-ros-web)"]
    A["AI Agent / CI"] -->|"JSON CLI + schema"| CLI["magicreach_cli<br/>(C++20)"]
    WEB <-->|"Native CDR over WS"| ZEN["rmw_zenohd Router<br/>(TCP 7491 / WS 7492)"]
    ZEN <-->|"ROS 2 Lyrical Topics & Services"| NODE["magicreach_ros Node<br/>(rclcpp + TF + Markers)"]
    NODE --> CORE["libmagicreach_core<br/>(C++20 Hexagonal Core)"]
    CLI --> CORE
    CORE --> LIBS["Pinocchio 4.1 • TRAC-IK 2.2 • Coal 3.0"]
    ZEN <-->|"Same /tf & MarkerArray"| RVIZ["RViz2 / MoveIt 2"]
```

---

## Quick Start (Pixi + ROS 2 Lyrical)

MagicReach is a unified **Pixi** workspace (`pixi.toml`) running **ROS 2 Lyrical** natively—no Docker required.

```bash
git clone git@github.com:kaushikbalasundar/magicreach.git
cd magicreach

pixi install             # Installs ROS 2 Lyrical, Pinocchio, TRAC-IK, Coal, CMake, Node.js 22
pixi run web-install     # Installs Next.js + upstream zenoh-ros-web
pixi run build-cpp       # Builds C++20 libmagicreach_core, magicreach_cli & tests
pixi run build-ros       # Builds magicreach_interfaces & magicreach_ros via colcon
pixi run dev             # Starts rmw_zenohd + magicreach_ros + 3D Studio
```

Open **`http://localhost:3005`** (or `http://localhost:3000` in `web-dev` mode). Want RViz2 synced live alongside the web studio? Run `pixi run -e desktop rviz` (or `pixi run -e desktop ros-rviz` standalone without the browser).

---

## AI Agent Integration

MagicReach is built to be first-class for autonomous coding and robotics agents:

- **[`AGENTS.md`](./AGENTS.md)** — Authoritative playbook covering when to use (and not use) MagicReach, CLI commands, JSON schemas, decision rules, ROS 2 interfaces, and permalink URL generation.
- **[`llms.txt`](./llms.txt)** — Compact LLM discovery index linking all docs and entry points.
- **`pixi run cli schema`** — Self-describing runtime JSON manifest of every command, flag, unit, threshold, and ROS 2 topic/service.

```bash
pixi run cli schema                                         # Self-describing agent manifest
pixi run cli compare-arms --approach top-down --payload 2.0 # Rank all 12 arms
pixi run cli validate-urdf --urdf ./my_arm.urdf             # Pinocchio + Coal check
pixi run cli check-pose --arm kuka-lbr-med-7 --target 0.45,0,0.35 --approach top-down --payload 2.0
```

---

## Documentation Hub (Chronological Path)

| Stage | Guide | What You'll Learn |
| --- | --- | --- |
| 1. Start | **[Documentation Home](./docs/README.md)** | Guided learning paths & plain-English robotics glossary |
| 2. Concepts | **[Robotics Fundamentals](./docs/robotics-fundamentals.md)** | DOF, useful workspace, FK/IK, Jacobians, singularities, ellipsoids & torque |
| 3. Architecture | **[Architecture & Coordinate Frames](./docs/architecture.md)** | Hexagonal C++20 core, ROS 2 Lyrical (`rmw_zenoh_cpp`), `zenoh-ros-web` & frame math |
| 4. Setup | **[Getting Started Guide](./docs/getting-started.md)** | Pixi setup, visual tour of Steps 1–3, SO(3) shapes, shortcuts, Share/PNG/MD exports |
| 5. Tutorials | **[Step-by-Step Tutorials](./docs/tutorials/README.md)** | [01: Seeed reBot](./docs/tutorials/01-desktop-pick-and-place-rebot.md) · [02: KUKA LBR Med 7](./docs/tutorials/02-medical-ultrasound-kuka-lbr-med.md) · [03: Custom URDFs & Agents](./docs/tutorials/03-custom-urdf-and-ai-agents.md) · [04: Workpiece Reach & IRM](./docs/tutorials/04-workpiece-reach-and-base-placement.md) |
| 6. Reference | **[12-Arm Catalog & Custom URDFs](./docs/robot-catalog-and-urdf.md)** | Full specs for all 12 Industrial, Medical & Hobbyist arms + `.urdf`/`.zip` format |
| 7. Math | **[Kinematics, SO(3) Volume & Math](./docs/kinematics-math.md)** | Pinocchio FK/gravity, TRAC-IK, SVD singularities, velocity polytope, Surface Nets & SO(3) fitting |
| 8. Deploy | **[Pixi & ROS 2 Lyrical Guide](./docs/pixi-and-ros2.md)** | All 11 ROS 2 services, 12 topics, launch files, RViz2 & `colcon` workflow |
| 9. Automate | **[CLI & AI Agent Guide](./docs/cli-and-agents.md)** | All 10 CLI commands, JSON schemas, `.pcd`/`.csv`/`.ply` export & CI/CD gating |
| 10. Contribute | **[Contributing Guide](./CONTRIBUTING.md)** | Architecture rules, adding arms/evaluators, ROS interface sync & PR test bar |

---

## Testing & Verification

| Command | Suite |
| --- | --- |
| `pixi run test-cpp` | **24 C++20 GoogleTests** (Pinocchio/TRAC-IK/Coal `distance`, reach evaluators, workpiece reach study, RM4D IRM base placement, `.pcd`/`.csv`/`.ply` export, 12-arm & `SO(3)` suites) |
| `pixi run test-ros` | **3 ROS 2 Lyrical tests** (`PointCloud2` fixed buffer, `MarkerArray` shapes/gizmos, infeasible zero-volume safety) |
| `pixi run web-build` | Next.js 15 TypeScript check, lint & production bundle |
| `pixi run test` | Run C++20, ROS 2, and Web suites together |

---

## License & Acknowledgements

MagicReach is released under the **[Apache License 2.0](./LICENSE)**.

Built on open-source robotics libraries:
- **[`zenoh-ros-web`](https://github.com/Yadunund/zenoh-ros-web)** by Yadunund Vijay (streams ROS 2 topics, TF, URDF meshes, `PointCloud2`, and interactive markers to the browser over `rmw_zenoh_cpp` without a separate bridge)
- **[Pinocchio](https://github.com/stack-of-tasks/pinocchio)** for rigid-body kinematics, Jacobians, and static gravity torques
- **[TRAC-IK](https://bitbucket.org/traclabs/trac_ik)** for constrained 6-DOF inverse kinematics
- **[Coal](https://github.com/coal-library/coal)** for self/obstacle collision detection and signed surface clearance queries
