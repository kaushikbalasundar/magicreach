# 12-Arm Robot Catalog & Custom URDF / ZIP Guide

MagicReach ships with **12 official URDF robot arms** (with real STL/DAE CAD meshes, manufacturer datasheet joint `effort` and `velocity` limits, and rated max payloads) and supports uploading custom `.urdf` or `.zip` bundles.

---

## 1. Curated 12-Arm Specification Matrix

### Industrial Arms (5)

| ID | Name | Manufacturer | DOF | Reach | Rated Payload | Weight | Repeatability | Best For |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `ur5e` | Universal Robots UR5e | Universal Robots | 6 | 850 mm | 5.0 kg | 20.6 kg | ±0.03 mm | General pick-and-place, tending, lab automation |
| `ur10e` | Universal Robots UR10e | Universal Robots | 6 | 1300 mm | 12.5 kg | 33.5 kg | ±0.05 mm | Palletizing, large trays, heavy workpieces |
| `franka-panda` | Franka Emika Panda | Franka Robotics | 7 | 855 mm | 3.0 kg | 18.0 kg | ±0.10 mm | Force-controlled assembly, cluttered-cell redundancy |
| `abb-irb120` | ABB IRB 120 | ABB Robotics | 6 | 580 mm | 3.0 kg | 25.0 kg | ±0.01 mm | High-speed compact electronics & precision assembly |
| `fanuc-lrmate-200id` | FANUC LR Mate 200iD | FANUC | 6 | 717 mm | 7.0 kg | 25.0 kg | ±0.01 mm | CNC machine tending, dispensing, high-speed cells |

### Medical & Surgical-Grade Arms (2)

| ID | Name | Manufacturer | DOF | Reach | Rated Payload | Weight | Repeatability | Best For |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `kuka-lbr-med-7` | KUKA LBR Med 7 R800 | KUKA Medical | 7 | 800 mm | 7.0 kg | 25.5 kg | ±0.10 mm | Surgical assistance, ultrasound, needle/biopsy guidance |
| `kuka-lbr-med-14` | KUKA LBR Med 14 R820 | KUKA Medical | 7 | 820 mm | 14.0 kg | 32.3 kg | ±0.15 mm | Heavy imaging gantries, orthopedic navigation |

### Hobbyist & Embodied-AI Arms (5)

| ID | Name | Manufacturer | DOF | Reach | Rated Payload | Weight | Repeatability | Best For |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `seeed-rebot-b601` | Seeed reBot Arm B601 | Seeed Studio | 6 | 620 mm | 2.0 kg | 4.5 kg | ±0.30 mm | Open-source Embodied AI, LeRobot imitation learning, teleop |
| `lerobot-so101` | LeRobot SO-101 | Hugging Face / TheRobotStudio | 5 | 390 mm | 0.5 kg | 1.3 kg | ±1.00 mm | Low-cost 3D-printed VLA & desktop manipulation |
| `widowx-250-6dof` | Interbotix WidowX 250 6DOF | Trossen Robotics | 6 | 650 mm | 0.25 kg | 3.2 kg | ±1.00 mm | ALOHA / BridgeData bimanual policy research |
| `ufactory-xarm6` | uFactory xArm 6 | uFactory | 6 | 700 mm | 5.0 kg | 12.2 kg | ±0.10 mm | Prosumer lab cobot bridging hobbyist & industrial budgets |
| `openmanipulator-x` | ROBOTIS OpenManipulator-X | ROBOTIS | 4 | 380 mm | 0.5 kg | 0.7 kg | ±1.00 mm | ROS 2 education & constrained-DOF reachability study |

Every built-in arm's URDF lives in `public/urdfs/` (indexed by `public/urdfs/catalog.json`) and its meshes live in `public/meshes/`. Click **`.URDF`** in the top studio bar or run `pixi run cli export-urdf --arm <id>` to export any arm for MoveIt 2, Gazebo, or Isaac Sim.

---

## 2. Uploading Custom `.urdf` or `.zip` Bundles

In Step 1 (**Arm & Motion**), click **Change / Upload URDF**:

![MagicReach Step 1 custom URDF/ZIP uploader and 12-arm catalog](./assets/t3-urdf-and-granularity.png)

- **Single `.urdf` / `.xml` file:** Parsed by Pinocchio, TRAC-IK, and Coal on the live C++20 ROS 2 node.
- **`.zip` Bundle:** Include your `.urdf` alongside `.stl`, `.obj`, or `.dae` meshes (click **`Sample .ZIP`** for a working reference archive):

```text
my_robot.zip
├── urdf/my_robot.urdf
└── meshes/*.stl|.obj|.dae
```

### Validating a Custom URDF via CLI First

```bash
pixi run cli validate-urdf --urdf ./path/to/my_robot.urdf
```

Returns JSON reporting `valid`, `dof`, `maxReachM`, `baseLink`, `tipLink`, `homeCollisionFree`, and per-joint position, velocity, and effort limits.
