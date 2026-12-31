# Kinematics, Workspace & Scoring Math Reference

## Metric Cheat Sheet

| Metric | Plain-English Meaning | Healthy Target |
| --- | --- | --- |
| **Useful Target Coverage (%)** | % of points inside your task box passing **every** constraint (reach + approach angle + collision + torque + dexterity) | **≥ 88%** (`GO`) |
| **Raw Reach (%)** | % of task points the TCP can physically touch if orientation/obstacles/torque were ignored | ≥ 95% |
| **Yoshikawa Manipulability** | How freely the end-effector can move in all 3D directions (0 = locked at a singularity) | ≥ 30% normalized |
| **Isotropy ($\sigma_{\min}/\sigma_{\max}$)** | Roundness of the 3D manipulability ellipsoid (1.0 = sphere; < 0.15 = flattened pancake near singularity) | ≥ 20% |
| **Peak Static Torque (%)** | Highest holding torque across all joints divided by URDF rated `effort` limit | **≤ 80%** (leaves dynamic margin) |
| **Useful Volume (Liters)** | 3D volume of the arm's reachable envelope that satisfies all active constraints | Larger = more layout flexibility |

---

## 1. Forward Kinematics (URDF Chain)

Each joint $i$ along the primary kinematic chain (`baseLink` $\to$ `tipLink`) applies a rigid transform in ROS Z-up:

```math
T_i(q_i) = T_{\text{origin}}(\mathbf{t}_i, \text{rpy}_i) \cdot M_{\text{joint}}(\hat{\mathbf{a}}_i, q_i)
```

- **URDF Origin Transform:** $`T_{\text{origin}} = \text{Trans}(x,y,z)\,R_z(\text{yaw})\,R_y(\text{pitch})\,R_x(\text{roll})`$.
- **Revolute / Continuous Joint:** $`M_{\text{joint}}`$ is the Rodrigues rotation around unit axis $`\hat{\mathbf{a}}_i`$ by angle $`q_i`$ (clamped to $`[q_{\min}, q_{\max}]`$ for revolute joints).
- **Prismatic Joint:** $`M_{\text{joint}} = \text{Trans}(q_i \hat{\mathbf{a}}_i)`$.
- **Full TCP Pose:**

```math
T_{\text{tcp}}(\mathbf{q}) = T_{\text{mount}} \cdot \left(\prod_{i=1}^{m} T_i(q_i)\right) \cdot T_{\text{tool\_offset}}
```

The end-effector pointing vector $`\hat{\mathbf{u}}_{\text{tool}}`$ is the third column (local $+Z$) of $`T_{\text{tcp}}`$.

---

## 2. Geometric Jacobian & 3D Manipulability Ellipsoid

For an $N$-DOF arm, column $i$ of the $6 \times N$ world-frame geometric Jacobian $`J = \begin{bmatrix} J_v \\ J_\omega \end{bmatrix}`$ is:

```math
\text{Revolute: } \begin{cases} J_{v,i} = \hat{\mathbf{z}}_i \times (\mathbf{p}_{\text{tcp}} - \mathbf{p}_i) \\ J_{\omega,i} = \hat{\mathbf{z}}_i \end{cases}
\qquad
\text{Prismatic: } \begin{cases} J_{v,i} = \hat{\mathbf{z}}_i \\ J_{\omega,i} = \mathbf{0} \end{cases}
```

To visualize dexterity uniformly across 4-DOF, 5-DOF, 6-DOF, and 7-DOF arms, MagicReach forms the $3 \times 3$ symmetric positive semi-definite matrix $A = J_v J_v^T$ and computes its exact eigenvalues $\lambda_1 \ge \lambda_2 \ge \lambda_3 \ge 0$ and orthonormal eigenvectors $\mathbf{v}_1, \mathbf{v}_2, \mathbf{v}_3$ via cyclic Jacobi rotations:

- **Ellipsoid Semi-Axes:** $\sigma_k = \sqrt{\lambda_k}$ oriented along $\mathbf{v}_k$ (rendered live around the TCP in `Viewport3D.tsx`).
- **Yoshikawa Translational Manipulability:** $w = \sigma_1 \sigma_2 \sigma_3 = \sqrt{\det(J_v J_v^T)}$.
- **Isotropy (Inverse Condition Number):** $\kappa^{-1} = \sigma_3 / \sigma_1 \in [0, 1]$.

---

## 3. Multi-Start Damped Least Squares (DLS) Inverse Kinematics

For any 3D target point $\mathbf{p}^*$, `solveInverseKinematics()` runs Levenberg-Marquardt DLS iterations with optional approach-axis alignment ($\hat{\mathbf{u}}_{\text{tool}} \to \hat{\mathbf{u}}^*$):

1. **Position Error:** $`\mathbf{e}_p = \text{clamp}(\mathbf{p}^* - \mathbf{p}_{\text{tcp}}, 0.14\text{ m})`$.
2. **Approach Orientation Error (when $N \ge 4$ and mode $\neq$ `any`):**

```math
\mathbf{e}_\omega = \alpha \cdot \theta \frac{\hat{\mathbf{u}}_{\text{tool}} \times \hat{\mathbf{u}}^*}{\|\hat{\mathbf{u}}_{\text{tool}} \times \hat{\mathbf{u}}^*\|}, \qquad \theta = \arccos(\hat{\mathbf{u}}_{\text{tool}} \cdot \hat{\mathbf{u}}^*)
```

3. **Damped Update with Joint-Centering Null-Space Pull:**

```math
\Delta\mathbf{q} = J^T (J J^T + \lambda^2 I)^{-1}\mathbf{e} + k_{\text{mid}}(\mathbf{q}_{\text{mid}} - \mathbf{q})
```

where $`\lambda = 0.045 + \min(0.08, 0.15\|\mathbf{e}_p\|)`$ stabilizes motion near singularities.
4. **Multi-Start Seeding:** Evaluates up to 4 seeds (previous grid solution, azimuth-aligned home pose, elbow-up, and elbow-down) and picks the minimum-cost converged configuration.

---

## 4. Static Gravity & Payload Torque Model

Using link masses $m_k$ and centers of mass $\mathbf{p}_{\text{com},k}$ from URDF `<inertial>` tags plus the user's end-effector payload $m_{\text{payload}}$ at $\mathbf{p}_{\text{tcp}}$, MagicReach computes the exact static holding torque required at every joint $i$:

```math
\tau_i = -\sum_{k \ge i} \left( \hat{\mathbf{z}}_i \times (\mathbf{p}_{\text{com},k} - \mathbf{p}_i) \right) \cdot (m_k \mathbf{g})
\quad \text{with } \mathbf{g} = [0, 0, -9.81]^T \text{ m/s}^2
```

A configuration passes the torque check when:

```math
\max_i \frac{|\tau_i|}{\tau_{\text{effort},i}} \le \frac{1}{\text{torqueSafetyFactor}}
```

---

## 5. Obstacle Collision Checking & Useful Volume

- **Collision Checking:** Each link segment between consecutive joint frames is sampled at $\le 5\text{ cm}$ intervals and tested against every obstacle AABB inflated by `linkRadius = 2.5 cm`. Base-link contact with `kind: "table"` is automatically exempted so tabletop-mounted arms do not self-collide with their mounting surface.
- **Voxel Volume Estimation:** Monte Carlo samples (seeded Mulberry32 PRNG for deterministic reproducibility) are quantized onto a cubic voxel grid of pitch $h = \text{clamp}(0.08 \cdot R_{\max}, 3.5\text{ cm}, 9\text{ cm})$. Both total reachable volume and constraint-passing useful volume are reported in Liters ($V = N_{\text{voxels}} \cdot h^3 \cdot 1000$).

---

## 6. Configuration Scoring & Verdict Thresholds

Each envisioned mount or alternative arm candidate receives a composite score in $[0, 100]$:

```math
\text{Score} = 0.68 \cdot \text{Coverage\%} + 17 \cdot \bar{w}_{\text{norm}} + 15 \cdot \bar{\kappa}^{-1} - \text{TorqueOverloadPenalty}
```

| Target Coverage % | Technical Verdict | Decision Badge | Recommended Engineering Action |
| --- | --- | --- | --- |
| **$\ge 88\%$** | `optimal` | **`GO`** | Ready for trajectory planning & deployment |
| **$65\% - 87.9\%$** | `viable` | **`CONDITIONAL`** | Check Envision Configs — a pedestal or mount shift typically reaches >95% |
| **$30\% - 64.9\%$** | `marginal` | **`NO-GO`** | Re-mount (overhead/wall/tilted) or adjust target/arm before motion planning |
| **$< 30\%$** | `infeasible` | **`NO-GO`** | Hardware or layout mismatch — switch mount archetype or upgrade arm |
