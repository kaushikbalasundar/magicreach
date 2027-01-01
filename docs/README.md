# MagicReach Documentation Home

**MagicReach** is a C++20 robotic workspace analyzer (`Pinocchio 4.1` + `TRAC-IK 2.2` + `Coal 3.0`), native **ROS 2 Lyrical** package (`rmw_zenoh_cpp`), and interactive `zenoh-ros-web` 3D studio. Follow the chronological path below from concepts to real-world deployment and AI-agent automation.

---

## Chronological Reading Path

| Stage | Guide | What You'll Learn | Audience |
| --- | --- | --- | --- |
| **1. Fundamentals** | [Robotics Fundamentals](./robotics-fundamentals.md) | Plain-English guide to DOF, useful workspace, FK/IK, Jacobians, singularities, ellipsoids, and torque | Beginners & Engineers |
| **2. Architecture** | [Architecture & System Design](./architecture.md) | Hexagonal C++20 core, ROS 2 Lyrical (`rmw_zenoh_cpp`), upstream `zenoh-ros-web`, and ROS Z-up coordinate conventions | Engineers & Contributors |
| **3. Setup & Tour** | [Getting Started Guide](./getting-started.md) | Install with Pixi, visual tour of Steps 1–3, `SO(3)` shapes, Sampling Granularity, shortcuts & Share/PNG/MD exports | Everyone *(Start here!)* |
| **4. Tutorials** | [Tutorials Hub](./tutorials/README.md) | [01: Seeed reBot Pick-and-Place](./tutorials/01-desktop-pick-and-place-rebot.md) · [02: KUKA LBR Med 7 + ROS 2](./tutorials/02-medical-ultrasound-kuka-lbr-med.md) · [03: Custom URDFs & AI Agents](./tutorials/03-custom-urdf-and-ai-agents.md) | Hands-On Learners |
| **5. Catalog & URDFs** | [12-Arm Catalog & Custom URDF Guide](./robot-catalog-and-urdf.md) | Complete specs for all 12 built-in arms and uploading `.urdf` / `.zip` mesh bundles | Hardware & Sim Users |
| **6. Formal Math** | [Kinematics, SO(3) Volume & Scoring Math](./kinematics-math.md) | Pinocchio FK/gravity, TRAC-IK, 6-DOF SVD singularities, velocity polytope, Surface Nets, and arbitrary `SO(3)` inscribed shapes | Robotics Engineers |
| **7. ROS 2 Deploy** | [Pixi & ROS 2 Lyrical Guide](./pixi-and-ros2.md) | All 8 ROS 2 services, 10 topics, launch files, RViz2, and `colcon` workflow | ROS 2 & Systems Engineers |
| **8. CLI & Agents** | [Headless CLI & AI Agent Guide](./cli-and-agents.md) & [`AGENTS.md`](../AGENTS.md) | `pixi run cli schema`, all 8 CLI commands, JSON output schemas, CI/CD gating, and [`llms.txt`](../llms.txt) | Autonomous AI Agents & CI |

---

## Plain-English Robotics Glossary

- **URDF (Unified Robot Description Format):** An XML blueprint describing a robot arm's links, joints, limits, inertias, and 3D CAD meshes.
- **TCP (Tool Center Point):** The working tip of the attached tool or gripper (local `+Z` axis of `tool0` after applying tool length offset).
- **Max Reach vs. Feasible Workspace:** *Max Reach* (amber-gold outer surface) shows where the tip can physically touch; *Feasible Workspace* (emerald inner surface) shows points passing your approach cone, Tool-Z spin, Coal collision clearance, Pinocchio torque limits, velocity polytope, and singularity margin.
- **Reliability Threshold $`\rho(p)`$:** Minimum fraction (0–100%) of local task poses passing every constraint. Lower values show the generous reachable rim; 100% shows the guaranteed interior core.
- **Arbitrary `SO(3)` Inscribed Shapes:** Maximum-volume **Sphere**, **Ellipsoid**, **Cylinder**, and **Cuboid** rotated freely in 3D space to fit strictly inside the feasible iso-surface.
- **Single-Branch Continuity (`1-Branch`):** 6-connected BFS flood-fill guaranteeing adjacent points can be reached continuously without shoulder, elbow, wrist, or redundant-joint flips.
- **Singularity:** A posture where the arm loses freedom to move smoothly along one or more axes (visualized as crimson markers and a flattened 3D manipulability ellipsoid).
- **Isotropy ($`\sigma_{\min}/\sigma_{\max}`$):** Roundness of the 3D manipulability ellipsoid (`0%` = singular pancake, `100%` = perfectly balanced sphere).
- **Decision Brief (`GO` / `CONDITIONAL` / `NO-GO`):** Instant summary verdict emitted by the CLI, ROS 2 node, and Web Studio Report Drawer.
