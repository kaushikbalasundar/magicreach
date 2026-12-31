# MagicReach Documentation Home

Welcome to **MagicReach** — a visual 3D robotic workspace studio, mount optimizer, and Pixi + ROS 2 kinematic toolkit.

This documentation is written for **humans first**: whether you are a robotics hobbyist mounting a desktop arm for the first time, a mechanical engineer laying out a factory or medical workcell, or a software engineer integrating ROS 2 and AI agents, every guide uses plain language and concrete examples.

---

## Start Here: Pick Your Path

| If you want to... | Read this guide | Time |
| --- | --- | --- |
| **Install MagicReach and explore the 3D Studio** | [Getting Started Guide](./getting-started.md) | 5 min |
| **Understand reach, Jacobians, singularities & manipulability in plain English** | [Robotics Fundamentals Guide](./robotics-fundamentals.md) | 6 min |
| **Follow a complete worked example from start to finish** | [Tutorials Hub](./tutorials/README.md) → [Tutorial 1: Seeed reBot Desktop Pick-and-Place](./tutorials/01-desktop-pick-and-place-rebot.md) | 8 min |
| **Design a medical / 7-DOF workcell with ROS 2 & RViz2** | [Tutorial 2: Medical Ultrasound Cell with KUKA LBR Med 7](./tutorials/02-medical-ultrasound-kuka-lbr-med.md) | 8 min |
| **Upload your own URDF/ZIP or connect an AI agent** | [Tutorial 3: Custom URDFs, CLI & AI Agents](./tutorials/03-custom-urdf-and-ai-agents.md) | 6 min |
| **Compare specs for all 12 built-in robot arms** | [12-Arm Catalog & Custom URDF Guide](./robot-catalog-and-urdf.md) | Reference |
| **Learn how the AI Assistant & Mount Optimizer work** | [AI Task Assistant & Configuration Envisioner](./ai-assistant-and-optimizer.md) | Reference |
| **Use Pixi, `colcon`, ROS 2 topics, services & RViz2** | [Pixi & ROS 2 Integration Guide](./pixi-and-ros2.md) | Reference |
| **Automate checks via CLI or autonomous AI agents** | [Headless CLI & Agent Guide](./cli-and-agents.md) & [`AGENTS.md`](../AGENTS.md) | Reference |
| **Dive into the underlying robotics equations & code layout** | [Architecture](./architecture.md) & [Kinematics Math Reference](./kinematics-math.md) | Deep Dive |

---

## Plain-English Robotics Glossary (No PhD Required)

You will see a handful of robotics terms inside the MagicReach 3D Studio and reports. Here is what each one actually means in everyday terms:

- **URDF (Unified Robot Description Format):** An XML blueprint file that describes a robot arm's links (bones), joints (hinges/motors), movement limits, weights, and 3D shape.
- **TCP (Tool Center Point):** The exact working tip of whatever tool or gripper is attached to the end of the robot arm (for example, the center between gripper fingers or the tip of a probe).
- **Reachable Workspace vs. Useful Workspace:**
  - *Reachable* means "the tip of the arm can physically touch this spot."
  - *Useful* means "the tip can reach this spot **at the right angle**, **without hitting the table or walls**, **without overloading the motors**, and **without getting stuck in an awkward joint posture**."
- **IK (Inverse Kinematics):** Asking the computer: *"I want the gripper tip at this 3D point—what angles should all the arm's joints bend to?"*
- **Singularity:** An awkward pose (like a fully straight elbow or reaching directly above the shoulder) where the arm loses freedom to move smoothly in one or more directions.
- **Manipulability & Isotropy (Dexterity):**
  - *Manipulability* measures how easily and smoothly the arm can move around a point. Higher is better.
  - *Isotropy* measures how balanced that movement is in all directions (shown visually as a glowing 3D egg/sphere around the gripper tip: a round green sphere means smooth motion in every direction; a flat red pancake means you are dangerously close to a singularity).
- **Static Torque Safety:** Measures how hard gravity is pulling down on the arm + payload when holding still, as a percentage of each motor's rated torque limit. Staying under **80%** leaves comfortable margin for real-world acceleration.
- **Decision Brief (`GO` / `CONDITIONAL` / `NO-GO`):** The concise summary card at the top of every report and CLI run that tells you immediately whether your layout works, why any points failed, and the single best fix to try next.
