# MagicReach Step-by-Step Tutorials

Three hands-on walkthroughs covering hobbyist Embodied-AI desktop setups, medical 7-DOF ROS 2 cells, and custom URDF validation with AI agents. Every screenshot and command output is captured directly from the live **C++20 + ROS 2 Lyrical + `zenoh-ros-web`** studio.

| # | Tutorial | Robot & Stack | Key Skills Learned |
| --- | --- | --- | --- |
| **01** | **[Desktop Pick-and-Place with Seeed reBot Arm B601](./01-desktop-pick-and-place-rebot.md)** | Seeed reBot B601 (6-DOF, 2 kg) | Step 1 approach cone, Step 2 workbench obstacle, Step 3 feasible iso-surface & CLI check |
| **02** | **[Medical 7-DOF Cell with KUKA LBR Med 7 & ROS 2](./02-medical-ultrasound-kuka-lbr-med.md)** | KUKA LBR Med 7 R800 (7-DOF, 7 kg) | Fine sampling granularity, Tool-Z spin, `SO(3)` inscribed shapes, singularities & RViz2 |
| **03** | **[Custom URDFs, Permalinks & AI Agents](./03-custom-urdf-and-ai-agents.md)** | Any `.urdf` / `.zip` + `magicreach_cli` | URDF upload/validation, `schema`, `compare-arms`, CI/CD gating & shareable browser URLs |

Before starting, make sure you have installed Pixi and launched the stack (see **[Getting Started](../getting-started.md)**):

```bash
pixi install && pixi run web-install && pixi run build-cpp && pixi run build-ros
pixi run dev
```
