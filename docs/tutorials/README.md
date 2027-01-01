# MagicReach Step-by-Step Tutorials

Four hands-on walkthroughs covering hobbyist Embodied-AI desktop setups, medical 7-DOF ROS 2 cells, custom URDF validation with AI agents, and workpiece surface reach studies with RM4D base-placement heatmaps. Every screenshot and command output is captured directly from the live **C++20 + ROS 2 Lyrical + `zenoh-ros-web`** studio.

| # | Tutorial | Robot & Stack | Key Skills Learned |
| --- | --- | --- | --- |
| **01** | **[Desktop Pick-and-Place with Seeed reBot Arm B601](./01-desktop-pick-and-place-rebot.md)** | Seeed reBot B601 (6-DOF, 2 kg) | Step 1 approach cone, Step 2 workbench & clearance margin, Step 3 feasible iso-surface & `.pcd`/`.csv` export |
| **02** | **[Medical 7-DOF Cell with KUKA LBR Med 7 & ROS 2](./02-medical-ultrasound-kuka-lbr-med.md)** | KUKA LBR Med 7 R800 (7-DOF, 7 kg) | Fine sampling granularity, Tool-Z spin, `SO(3)` inscribed shapes, singularities & live RViz2 sync |
| **03** | **[Custom URDFs, Permalinks & AI Agents](./03-custom-urdf-and-ai-agents.md)** | Any `.urdf` / `.zip` + `magicreach_cli` | URDF upload/validation, `schema`, `compare-arms`, CI/CD gating & shareable browser URLs |
| **04** | **[Workpiece Reach Study, Clearance & Base Placement (IRM)](./04-workpiece-reach-and-base-placement.md)** | UR5e + KUKA LBR Med 7 | STL/OBJ surface normal reach heatmaps, signed Coal clearance, `Reach Score`, RM4D base placement, live RViz2 & `.pcd`/`.csv`/`.ply` export |

Before starting, make sure you have installed Pixi and launched the stack (see **[Getting Started](../getting-started.md)**):

```bash
pixi install && pixi run web-install && pixi run build-cpp && pixi run build-ros
pixi run dev
```
