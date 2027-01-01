# Kinematics, `SO(3)` Volume & Scoring Math Reference

MagicReach computes all kinematics, collisions, dynamics, velocity polytopes, and inscribed volumes in its C++20 core (`cpp/`) using **Pinocchio 4.1**, **TRAC-IK 2.2**, and **Coal 3.0**.

---

## Metric Cheat Sheet

| Metric | Meaning | Healthy Target |
| --- | --- | --- |
| **Feasible Volume (L)** | Volume of the continuous iso-surface where local task-pose feasibility meets $`\rho(\mathbf{p}) \ge \rho_{\min}`$ | Larger = greater layout margin |
| **Max Reach Volume (L)** | Outer continuous envelope of physically reachable TCP positions | Superset of Feasible Volume |
| **Inscribed `SO(3)` Shapes (L)** | Largest arbitrarily oriented Sphere, Ellipsoid, Cylinder, or Cuboid fitting strictly inside the iso-surface | Strictly $`\le`$ Iso-Surface |
| **Isotropy ($`\sigma_{\min}/\sigma_{\max}`$)** | 6-DOF SVD conditioning (1.0 = isotropic; < 0.15 = near-singularity) | $`\ge 0.20`$ |
| **Peak Static Torque (%)** | Worst joint gravity-holding torque divided by URDF rated `effort` limit | $`\le 80\%`$ |
| **TCP Velocity ($`v_{\max}`$, $`\omega_{\max}`$)** | Guaranteed isotropic linear/angular speed achievable in every direction | Above task cycle speed |

---

## 1. Forward Kinematics & Rated Payload Gravity Torque (Pinocchio)

Each joint $`q_i`$ along the URDF kinematic chain computes the world-frame TCP pose in ROS Z-up:

```math
T_{\text{tcp}}(\mathbf{q}) = T_{\text{mount}} \cdot \left(\prod_{i=1}^{m} T_{\text{origin},i} \, M_{\text{joint},i}(q_i)\right) \cdot T_{\text{tcp\_offset}}
```

The desired tool approach vector $`\hat{\mathbf{z}}_{\text{tcp}}`$ is the third column (local $+Z$) of $`T_{\text{tcp}}`$. Using Pinocchio's RNEA static gravity model plus the external payload wrench $`\mathbf{f}_g = [0, 0, -m_{\text{payload}} g]^T`$ at the TCP:

```math
\boldsymbol{\tau}_g(\mathbf{q}) = \boldsymbol{\tau}_{\text{arm}}(\mathbf{q}) - J_v(\mathbf{q})^T \mathbf{f}_g
```

If requested payload $`m_{\text{payload}}`$ exceeds the arm's manufacturer rated max payload, or any joint exceeds its torque margin $`|\tau_{g,i}| / \tau_{\text{effort},i} > 1 / \gamma`$, the configuration is strictly rejected (`0 L` infeasible when over rated payload).

---

## 2. Thread-Safe IK & Approach Cones (TRAC-IK)

For each voxel or query point $`\mathbf{p}^*`$, MagicReach dispatches warm-started `TRAC-IK` worker clones (combining KDL Newton-Raphson with NLopt SLSQP) constrained to the user's approach cone:

```math
\angle(\hat{\mathbf{z}}_{\text{tcp}}, \hat{\mathbf{a}}_d) = \arccos(\hat{\mathbf{z}}_{\text{tcp}} \cdot \hat{\mathbf{a}}_d) \le \theta_{\max}
```

Continuous Tool-Z axial spin ($`R_z(\Delta\theta_z)`$) sweeps uninterrupted rotation about $`\hat{\mathbf{z}}_{\text{tcp}}`$ with position and approach axis held fixed, respecting distal joint limits and Coal collision clearance.

---

## 3. 6-DOF SVD Singularities & Isotropic Velocity Polytope

From Pinocchio's $`6 \times N`$ world-frame Jacobian $`J = \begin{bmatrix} J_v \\ J_\omega \end{bmatrix}`$, MagicReach computes:

- **Yoshikawa Translational Manipulability:** $`w = \sqrt{\det(J_v J_v^T)} = \sigma_1 \sigma_2 \sigma_3`$
- **6-DOF SVD Isotropy:** $`\kappa^{-1} = \sigma_{\min} / \sigma_{\max}`$ (flags shoulder, elbow, and wrist singularities uniformly across 4- to 7-DOF arms)
- **Guaranteed Isotropic Linear & Angular Speeds:** Within URDF joint velocity limits $`|\dot{q}_i| \le \dot{q}_{\max,i}`$, evaluates the worst-case direction inside the velocity polytope $`J_W^+ \dot{\mathbf{x}}`$ so high-speed tasks cannot hide behind one lucky axis.

---

## 4. Continuous Iso-Surface (Surface Nets) & Base Cavity Carving

Evaluated 3D capability map samples are splatted onto a uniform voxel grid (scaling from `26` to `32` cells per axis across `Standard` / `Fine` / `Ultra` granularity) with adaptive nearest-neighbor Gaussian smoothing:

```math
\rho(\mathbf{p}) = \frac{\sum_j w_j \, r_j}{\sum_j w_j}, \qquad f(\mathbf{p}) = \rho(\mathbf{p}) - \rho_{\min}
```

The feasible region is the exact zero level-set $`\{ \mathbf{p} \in \mathbb{R}^3 \mid f(\mathbf{p}) \ge 0 \}`$ extracted via Surface Nets with the robot base keep-out cylinder carved cleanly. The amber-gold **Max Reach** surface uses the same field with $`\rho_{\min} = 0`$ across all reachable samples so $`V_{\text{feasible}} \le V_{\text{reach}}`$ always holds.

---

## 5. Arbitrarily Oriented `SO(3)` Inscribed Shapes

To find the largest **Sphere**, **Ellipsoid**, **Cylinder**, or **Cuboid** fitting strictly inside the continuous iso-surface in **any 3D orientation**:

1. **Seed Selection:** Top 8 deepest interior voxels (ranked by 3D Euclidean distance to the outer/cavity boundary) plus up to 4 farthest-point interior lobe seeds (clearance $`\ge 0.45 \, d_{\max}`$).
2. **Candidate `SO(3)` Frames per Seed:**
   - World identity $`I`$ (guarantees `SO(3)` volume is never smaller than axis-aligned)
   - **Global & Local PCA frames** from `Eigen::SelfAdjointEigenSolver` of feasible voxel covariance
   - **Radial-tangential spherical-shell frame** aligned to $`\mathbf{c} - \mathbf{p}_{\text{base}}`$
   - **Canonical 45° diagonals** ($`R_z(45^\circ), R_y(45^\circ), R_x(45^\circ)`$)
3. **Strict Continuous Containment & 2-Stage Polish:**
   - Every candidate grows along its local frame axes checking all corners/edges/rim/mid-shells against trilinearly interpolated $`f(\mathbf{p}) \ge 0.005`$.
   - The top 2 winners undergo 2-stage continuous `SO(3)` refinement ($`\pm 12^\circ`$, then $`\pm 5^\circ`$ around local axes) keeping strictly larger volume.
   - Sphere adds local sub-voxel center nudging.
   - Solution Replay projects every sampled waypoint into the winning shape's orthonormal frame $`R = [\mathbf{a}_0, \mathbf{a}_1, \mathbf{a}_2]`$, guaranteeing every replayed TCP pose lies strictly inside the rendered green primitive.

---

## 6. Verdict Thresholds

| Target Zone Mode | Freeform Mode (No Target Grid) | `metrics.verdict` | `brief.decision` |
| --- | --- | --- | --- |
| Coverage $`\ge 88\%`$ | Feasible / Max Reach $`\ge 45\%`$ | `optimal` | **`GO`** |
| Coverage $`65\% - 87.9\%`$ | Feasible / Max Reach $`15\% - 44.9\%`$ | `viable` | **`CONDITIONAL`** |
| Coverage $`30\% - 64.9\%`$ | Feasible / Max Reach $`< 15\%`$ | `marginal` | **`NO-GO`** |
| Coverage $`< 30\%`$ or `0 L` | Over rated payload or `0 L` feasible | `infeasible` | **`NO-GO`** |
