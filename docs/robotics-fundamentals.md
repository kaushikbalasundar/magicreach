# Robotics Reach & Manipulability Fundamentals

You don't need a robotics degree to understand why a robot arm struggles in one spot and glides effortlessly in another. Everything MagicReach calculates comes down to **7 physical ideas**—and you can feel almost every one with your own arm.

---

## 1. Degrees of Freedom (DOF): Position vs. Orientation

To place a tool anywhere in 3D space **at any angle**, a robot needs **6 independent numbers**: 3 for position ($`X, Y, Z`$) and 3 for orientation (roll, pitch, yaw).

| Arm DOF | Examples in MagicReach | What It Can Do |
| --- | --- | --- |
| **4-DOF** | ROBOTIS OpenManipulator-X | Reaches 3D points, but tool angle is tied to arm posture (limited wrist tilt). |
| **5-DOF** | LeRobot SO-101 | Good pitch/roll control, missing one independent wrist axis. |
| **6-DOF** | UR5e, UR10e, ABB IRB 120, FANUC LR Mate, Seeed reBot B601, xArm 6, WidowX 250 | Reaches any point in range at virtually any 3D orientation. |
| **7-DOF (Redundant)** | Franka Emika Panda, KUKA LBR Med 7 & 14 | Can hold the gripper fixed while **swinging its elbow** around obstacles or joint limits. |

---

## 2. Max Reach vs. Feasible Workspace

Stretch your fingertips as far across a desk as possible. You can *touch* that far edge (**Max Reach**)—but you could never pour a cup of coffee there cleanly.

MagicReach separates raw reach (amber-gold outer surface) from **feasible workspace** (emerald inner surface) by passing every candidate pose through real-world filters:

```mermaid
flowchart LR
    A["Max Reach<br/>(Can the tip touch it?)"] --> B["Approach Cone<br/>(Right tool tilt?)"]
    B --> C["Tool-Z Spin<br/>(Continuous Rz?)"]
    C --> D["Coal Collision<br/>(No self/table hits?)"]
    D --> E["Torque & Speed<br/>(Rated payload & v/ω?)"]
    E --> F["Dexterity Margin<br/>(Far from singularities?)"]
    F --> G["Feasible Iso-Surface<br/>(Green in MagicReach)"]
```

**Rule of thumb:** The healthiest working sweet spot is typically **50% to 65% of datasheet max reach**—far from the shoulder column yet comfortably inside the outer boundary.

---

## 3. Forward Kinematics (FK) vs. Inverse Kinematics (IK)

- **Forward Kinematics (FK):** *"Given joint angles $`\mathbf{q}`$, where does the tool tip end up?"* Fast and unique.
- **Inverse Kinematics (IK):** *"Given target point $`(x, y, z)`$ and approach cone, what joint angles achieve it?"* Harder—multiple branches (elbow-up/down, shoulder-left/right, redundant arm flips) may exist, or none. MagicReach uses **TRAC-IK** for fast multi-start solutions and **Pinocchio** for exact FK/Jacobians.

---

## 4. The Jacobian: Your Arm's Leverage Table

The **Jacobian** ($`J`$) relates tiny joint nudges ($`\Delta \mathbf{q}`$) to tool tip motion ($`\Delta \mathbf{x}`$). Flipping it on its side ($`J^T`$) translates forces at the gripper (like gravity pulling on your payload) directly into **holding torque on every motor**.

---

## 5. Singularities & the 3D Manipulability Ellipsoid

A **singularity** occurs when two joint axes align or the arm stretches straight out, causing it to lose freedom to move smoothly along one or more directions:

1. **Outer Boundary Singularity:** Elbow fully straight—cannot push farther radially.
2. **Overhead Shoulder Singularity:** Tool straight above the base—small sideways moves force huge base rotation.
3. **Wrist Singularity:** Two wrist rotation axes align, temporarily losing a twist degree.

MagicReach visualizes this live with:
- **Crimson Singularity Markers** highlighting low-isotropy 6-DOF SVD zones inside the workspace.
- **The 3D Manipulability Ellipsoid** at the TCP: a rounded egg means balanced motion in every direction; a flat disc means you are dangerously close to a singularity.

![MagicReach XZ cross-section slice showing interior feasible volume and crimson SVD singularity markers](./assets/05-slice-and-singularities.png)

---

## 6. Continuous `1-Branch` Motion vs. Discontinuous Flips

Two neighboring points might both be "reachable," yet switching from elbow-up to elbow-down (or flipping redundant joints) between them causes impossible velocity spikes on real hardware. Turning on **`1-Branch`** in Step 1 runs a 6-connected BFS flood-fill guaranteeing continuous, flip-free neighbor transitions.

---

## 7. Static Gravity Torque & Arbitrary `SO(3)` Usable Volume

Holding a 2 kg object close to the base is effortless; holding it at full horizontal reach multiplies the torque lever arm:

```math
\text{Torque} = \text{Force} \times \text{Horizontal Lever Arm}
```

Once feasible points are mapped, MagicReach fits the **largest arbitrarily oriented `SO(3)` Sphere, Ellipsoid, Cylinder, or Cuboid** strictly inside the feasible iso-surface—so even tilted task corridors report their true maximum usable volume.

**Next:** Put these concepts into action in **[Tutorial 1: Desktop Pick-and-Place with Seeed reBot Arm B601](./tutorials/01-desktop-pick-and-place-rebot.md)**.
