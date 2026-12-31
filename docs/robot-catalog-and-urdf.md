# 12-Arm Robot Catalog & Custom URDF / ZIP Guide

> **30-Second Arm Picker Cheat Sheet**
>
> - **General Industrial Pick & Place / Cobot:** Start with **`ur5e`** (850 mm, 5 kg) or **`ur10e`** (1300 mm, 12.5 kg).
> - **Cluttered Cells / Obstacle Avoidance:** Pick a **7-DOF redundant arm** — **`franka-panda`** (research/assembly) or **`kuka-lbr-med-7` / `kuka-lbr-med-14`** (medical/surgical/clinical).
> - **Embodied AI / LeRobot / Hobbyist Desktop:** Pick **`seeed-rebot-b601`** (6-DOF, 620 mm, 2 kg), **`lerobot-so101`** (low-cost 5-DOF), or **`widowx-250-6dof`** (ALOHA benchmark).
> - **Custom Hardware:** Drag & drop any `.urdf` file (uses clean procedural link rendering) or a `.zip` containing your `.urdf` + `.stl`/`.obj`/`.dae` meshes.

---

## 1. Curated 12-Arm Specification Matrix

Every built-in arm is generated as a valid ROS 2 / MuJoCo-compatible URDF XML via `src/lib/robots/urdf-builder.ts` and parsed by the exact same `parseUrdf()` engine used for custom uploads. You can download any built-in arm's `.urdf` directly from the studio top bar.

### Industrial Arms (5)

| ID | Name | Manufacturer | DOF | Reach | Payload | Weight | Repeatability | Best For |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `ur5e` | Universal Robots UR5e | Universal Robots | 6 | 850 mm | 5.0 kg | 20.6 kg | ±0.03 mm | General pick-and-place, tending, lab automation |
| `ur10e` | Universal Robots UR10e | Universal Robots | 6 | 1300 mm | 12.5 kg | 33.5 kg | ±0.05 mm | Palletizing, large trays, heavy workpieces |
| `franka-panda` | Franka Emika Panda | Franka Robotics | 7 | 855 mm | 3.0 kg | 18.0 kg | ±0.10 mm | Force-controlled assembly, cluttered-cell redundancy |
| `abb-irb120` | ABB IRB 120 | ABB Robotics | 6 | 580 mm | 3.0 kg | 25.0 kg | ±0.01 mm | High-speed compact electronics & precision assembly |
| `fanuc-lrmate-200id` | FANUC LR Mate 200iD | FANUC | 6 | 717 mm | 7.0 kg | 25.0 kg | ±0.01 mm | CNC machine tending, dispensing, rugged high-speed cells |

### Medical & Surgical-Grade Arms (2)

| ID | Name | Manufacturer | DOF | Reach | Payload | Weight | Repeatability | Best For |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `kuka-lbr-med-7` | KUKA LBR Med 7 R800 | KUKA Medical | 7 | 800 mm | 7.0 kg | 25.5 kg | ±0.10 mm | IEC 60601 surgical assistance, ultrasound, needle/biopsy guidance |
| `kuka-lbr-med-14` | KUKA LBR Med 14 R820 | KUKA Medical | 7 | 820 mm | 14.0 kg | 32.3 kg | ±0.15 mm | Heavy imaging gantries, orthopedic navigation, clinical positioning |

### Hobbyist & Embodied-AI Arms (5)

| ID | Name | Manufacturer | DOF | Reach | Payload | Weight | Repeatability | Best For |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `seeed-rebot-b601` | Seeed reBot Arm B601 | Seeed Studio | 6 | 620 mm | 2.0 kg | 4.5 kg | ±0.30 mm | Open-source Embodied AI, LeRobot imitation learning, teleop |
| `lerobot-so101` | LeRobot SO-101 | Hugging Face / TheRobotStudio | 5 | 390 mm | 0.5 kg | 1.3 kg | ±1.00 mm | Low-cost 3D-printed VLA / desktop manipulation |
| `widowx-250-6dof` | Interbotix WidowX 250 6DOF | Trossen Robotics | 6 | 650 mm | 0.25 kg | 3.2 kg | ±1.00 mm | ALOHA / BridgeData bimanual policy research |
| `ufactory-xarm6` | uFactory xArm 6 | uFactory | 6 | 700 mm | 5.0 kg | 12.2 kg | ±0.10 mm | Prosumer lab cobot bridging hobbyist & industrial budgets |
| `openmanipulator-x` | ROBOTIS OpenManipulator-X | ROBOTIS | 4 | 380 mm | 0.5 kg | 0.7 kg | ±1.00 mm | ROS 2 education, constrained-DOF reachability learning |

---

## 2. Uploading Custom `.urdf` or `.zip` Files

Open the **Arms & URDF** tab in the left sidebar and drop either:

1. **Single `.urdf` / `.xml` file:**
   - Parses `<link>`, `<joint>`, `<origin>`, `<axis>`, `<limit>`, `<inertial>`, `<visual>`, and `<material>` tags.
   - Automatically identifies the root `baseLink` (link never referenced as a joint child) and selects the longest actuated kinematic chain to `tipLink`.
   - If `<visual>` references external meshes that aren't bundled (or has no `<visual>` tags), MagicReach automatically synthesizes clean procedural link cylinders and joint spheres so kinematics and 3D inspection still work immediately.
2. **`.zip` Archive (URDF + Meshes):**
   - Bundle your `.urdf` alongside `.stl`, `.obj`, or `.dae` (Collada) files in any folder structure.
   - MagicReach strips `package://<pkg_name>/` prefixes and matches meshes by relative path or case-insensitive basename.
   - Example ZIP layout:
     ```text
     my_arm.zip
     ├── urdf/my_arm.urdf
     └── meshes/
         ├── base_link.stl
         ├── link_1.stl
         └── wrist.dae
     ```

### Validating a URDF via CLI Before Uploading
```bash
npm run cli -- validate-urdf --urdf ./path/to/my_arm.zip
```
This prints the detected DOF, `baseLink`, `tipLink`, joint limits, effort ratings, and estimated reach in JSON.

---

## 3. Adding a Permanent Arm to the Built-in Catalog

Add a `ParametricArmSpec` entry to `ARM_SPECS` in `src/lib/robots/catalog.ts`. Every new entry automatically appears in:
- The 3D Studio **Arms & URDF** gallery (filtered by `industrial`, `medical`, or `hobbyist`)
- The **Configuration Envisioner** cross-arm benchmark
- The headless CLI (`list-arms`, `analyze`, `optimize-config`, `compare-arms`, `check-pose`)
- The downloadable `.URDF` exporter
