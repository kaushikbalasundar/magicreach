# AGENTS.md — AI Agent Playbook for MagicReach

**MagicReach** is a deterministic C++20 kinematic workspace analyzer (Pinocchio 4.1 + TRAC-IK 2.2 + Coal 3.0) with a native ROS 2 Lyrical node (`rmw_zenoh_cpp`) and a `zenoh-ros-web` 3D studio. This guide gives autonomous coding and robotics agents everything needed to evaluate arms, mounts, custom URDFs, and single poses programmatically.

---

## 1. What to Use MagicReach For (and When Not To)

**Use MagicReach for:**
- **Workcell feasibility gating** before trajectory planning or physical fabrication (`GO` / `CONDITIONAL` / `NO-GO`).
- **Arm & mount selection:** Comparing all 12 built-in arms and 5 mount archetypes (tabletop, pedestal, ceiling inverted, rear wall, 35° tilted).
- **Sizing guaranteed usable volume:** Computing the continuous iso-reachability surface (`ρ(p) >= threshold`) and the largest **arbitrarily oriented `SO(3)`** Sphere, Ellipsoid, Cylinder, or Cuboid that fits strictly inside it.
- **Physics & safety checks:** Enforcing manufacturer rated max payload, Pinocchio static gravity torques, Coal self- and obstacle-collision checks, 6-DOF SVD singularities, isotropic linear/angular TCP speeds, continuous Tool-Z axial spin (`Rz`), and continuous `1-Branch` joint continuity.
- **Custom URDF validation & export:** Validating user-supplied `.urdf` files or exporting built-in URDFs for MoveIt 2, Gazebo, or Isaac Sim.
- **Human handoff:** Returning a 1-click **shareable permalink URL** (`?arm=...&pts=...&solve=1`) that opens and auto-solves the exact configuration in the 3D Web Studio.

**Do NOT use MagicReach for:**
- Time-optimal dynamic trajectory generation, obstacle-avoiding motion planning, or real-time MPC/servo control. Use MoveIt 2, Pinocchio OCP, or your robot controller *after* gating feasibility with MagicReach.

---

## 2. Self-Discovery Command (Call This First)

Always run the self-describing manifest when entering an unfamiliar environment:

```bash
pixi run cli schema
```

Outputs a single strict JSON object containing `useWhen`, `notFor`, `conventions`, `decisionThresholds`, `cliCommands`, `cliFlags`, `ros2Interfaces`, and `webPermalink` parameters.

---

## 3. Coordinate & Unit Conventions

- **World Frame:** Right-handed ROS **Z-up** (`+X` forward, `+Y` left, `+Z` up).
- **Length / Volume:** Meters (`m`) and Liters (`L`).
- **Angles:** Radians (`rad`) in URDF, joint states, and RPY fields; degrees (`deg`) where explicitly suffixed (`maxTiltDeg`, `achievableToolZSpinDeg`, `maxAngularSpeedDegS`).
- **Mass / Torque:** Kilograms (`kg`) and Newton-meters (`N·m`).
- **Tool Approach Axis:** Local `+Z` of `tool0` after applying `mount.tcpOffset` and `mount.tcpRpy`.
- **Stdout vs. Stderr:** Note that `kdl_parser` may emit `[WARN]` lines if a URDF root link carries inertia; when parsing JSON in scripts, slice from the first `{` character (`s[s.find("{"):]`).

---

## 4. Headless CLI Commands (`pixi run cli`)

Always invoke via `pixi run cli` so Pixi activates `AMENT_PREFIX_PATH` and `MAGICREACH_ROOT`.

### A. List Built-In Arms (12)
```bash
pixi run cli list-arms
```
- **Industrial (5):** `ur5e`, `ur10e`, `franka-panda`, `abb-irb120`, `fanuc-lrmate-200id`
- **Medical / Certified 7-DOF (2):** `kuka-lbr-med-7`, `kuka-lbr-med-14`
- **Hobbyist & Embodied AI (5):** `seeed-rebot-b601`, `lerobot-so101`, `widowx-250-6dof`, `ufactory-xarm6`, `openmanipulator-x`

### B. Validate a Custom URDF
```bash
pixi run cli validate-urdf --urdf ./path/to/robot.urdf
```
Returns `valid`, `dof`, `maxReachM`, `baseLink`, `tipLink`, `homeCollisionFree`, and per-joint `lowerRad`, `upperRad`, `effortNm`, `velocityRadS`.

### C. Analyze Useful Workspace & `SO(3)` Inscribed Shapes
```bash
# Freeform workspace (no target zone): concise Decision Brief
pixi run cli analyze --arm ur5e --approach top-down --payload 2.0 --brief

# Full JSON including arbitrary SO(3) Sphere/Ellipsoid/Cylinder/Cuboid with `axes`
pixi run cli analyze \
  --arm ur5e \
  --mount tilted \
  --approach top-down \
  --max-tilt 35 \
  --tool-rz 90 \
  --payload 2.0 \
  --threshold 80 \
  --shape cuboid \
  --samples 3000
```
- **Granularity `--samples`:** `500` (Coarse), `1400` (Standard, default), `3000` (Fine), `5000` (Ultra).
- **Optional Target Zone:** Pass `--center x,y,z --size sx,sy,sz` (or `--target-shape box|surface|cylinder`) to compute `targetCoveragePct`. When omitted (`target-shape=none`), `verdict` and `brief` evaluate freeform usable volume directly.
- **Full JSON configs:** Use `--task ./task.json` and `--mount-file ./mount.json`.
- **Single-Branch & Speed Limits:** Add `--single-branch --linear-speed 0.25 --angular-speed 60`.
- **Signed Coal Clearance & Exports:** Add `--min-clearance 0.05 --export-pcd map.pcd --export-csv map.csv --export-ply env.ply`.

### D. Workpiece Surface Reach Study (`reach-study`)
```bash
pixi run cli reach-study --arm ur5e --preset curved-panel --pos 0.48,0,0.26 --payload 1.5 --export-ply panel.ply
pixi run cli reach-study --arm ur5e --mesh ./part.stl --scale 1.0 --targets 140 --min-clearance 0.03
```
Returns `coveragePct`, `meanReachScore`, `meanClearanceM`, `vertexCount`, `triangleCount`, and optional colored `.ply`.

### E. Optimal Base Placement / IRM (`base-placement`)
```bash
pixi run cli base-placement --arm kuka-lbr-med-7 --target-center 0.55,0,0.30 --target-size 0.35,0.35,0.20 --payload 1.5
```
Uses an RM4D-inspired J1-symmetry `(r, dz)` slice lookup + exact top-6 verification to return `bestPosition`, `bestYawRad`, `bestCoveragePct`, `currentCoveragePct`, and `gainPct`.

### F. Check a Single 3D Target Pose
```bash
pixi run cli check-pose --arm kuka-lbr-med-7 --target 0.45,0,0.35 --approach top-down --payload 2.0
```
Returns `reachable`, `positionErrorM`, `orientationErrorDeg`, `collisionFree`, `yoshikawaManipulability`, `isotropy`, `maxTorqueUtilizationPct`, `maxLinearSpeedMs`, `maxAngularSpeedDegS`, `achievableToolZSpinDeg`, `jointAnglesRad`, and `torquesNm`.

### E. Compare All Arms Against a Task
```bash
pixi run cli compare-arms --approach top-down --payload 2.0 --samples 600
pixi run cli compare-arms --category medical --approach top-down --payload 5.0
```
Returns arms ranked by `targetCoveragePct` (when target zone set) or `feasibleVolumeLiters` (when freeform).

### F. Optimize Mounts & Alternative Arms
```bash
pixi run cli optimize-config --arm seeed-rebot-b601 --center 0.35,0,0.14 --size 0.32,0.26,0.12 --approach top-down --payload 0.8
```
Evaluates tabletop, pedestal, ceiling inverted, wall, 35° tilted pedestal, and angled TCP brackets plus cross-arm benchmarks.

### G. Export Raw URDF XML
```bash
pixi run cli export-urdf --arm seeed-rebot-b601 > rebot.urdf
```

---

## 5. Key JSON Fields Agents Should Read

Inside `analyze` JSON output:
- `brief.decision`: `"GO"` | `"CONDITIONAL"` | `"NO-GO"`
- `brief.headline`, `brief.diagnosis`, `brief.topAction`
- `metrics.verdict`: `"optimal"` | `"viable"` | `"marginal"` | `"infeasible"`
- `metrics.usefulVolumeLiters`, `metrics.totalReachableVolumeLiters`
- `metrics.targetCoveragePct` (when a target zone is specified)
- `metrics.meanIsotropy`, `metrics.maxTorqueUtilizationPct`, `metrics.meanMaxLinearSpeedMs`, `metrics.meanMaxAngularSpeedDegS`
- `metrics.meanClearanceM`, `metrics.minClearanceM`, `metrics.meanScaledManipulability`, `metrics.meanReachScore`
- `metrics.bottlenecks`: Human-readable list of active constraints limiting volume or coverage.
- `solvedVolume.shapes.<shape>`: `{ center, volumeLiters, dimensionsLabel, radius, height, radii, size, axes }`
  - `axes` is a right-handed 3×3 orthonormal basis `[col0, col1, col2]` describing the **arbitrary `SO(3)` orientation** of the inscribed `cuboid`, `cylinder` (`axes[2]` is the cylinder axis), or `ellipsoid`.

---

## 6. Agent Decision Playbook

1. **Gate on `brief.decision` / `metrics.verdict` first:**
   - `optimal` / `GO`: Proceed to motion planning or present the shareable browser link.
   - `viable` / `CONDITIONAL`: Run `optimize-config` before locking the layout; a pedestal or tilted mount often recovers 15–35% coverage.
   - `marginal` or `infeasible` / `NO-GO`: **Stop.** Do not force motion planning. Read `metrics.bottlenecks`.
2. **Remediate the exact bottleneck:**
   - **Payload exceeds rated limit (`0 L` feasible):** Immediately switch arms via `compare-arms --payload <kg>`.
   - **Approach cone fails on 4-DOF/5-DOF arm:** Test `ceiling` inverted mount or upgrade to 6-DOF (`seeed-rebot-b601`, `ur5e`) or 7-DOF (`franka-panda`, `kuka-lbr-med-7`).
   - **Obstacle collisions:** Raise base (`--mount pedestal` / `--base-pos 0,0,0.25`), try `--mount wall` or `--mount ceiling`, or switch to a 7-DOF redundant arm.
   - **Static torque > 85%:** Move base closer horizontally (keep target centroid near 50–65% of `maxReachM`) or select a higher-payload arm.
   - **Low isotropy (`< 0.15`):** Avoid targets directly above the shoulder or at full reach; test `--mount tilted` (35°) to rotate the singular cone out of the task volume.
   - **Speed limit infeasible:** Check `meanMaxLinearSpeedMs` / `meanMaxAngularSpeedDegS` and compare faster industrial arms (`abb-irb120`, `fanuc-lrmate-200id`, `ur5e`).

---

## 7. Live ROS 2 Lyrical Integration (`rmw_zenoh_cpp`)

When driving the live node (`pixi run router` + `pixi run ros-node`):

- **Services:** `/magicreach/list_robots`, `/magicreach/select_robot`, `/magicreach/analyze_workspace`, `/magicreach/solve_ik`, `/magicreach/set_joint_state`, `/magicreach/optimize_config`, `/magicreach/control_replay`, `/magicreach/set_slice`
- **Topics:** `/robot_description` (`transient_local`), `/joint_states`, `/tf`, `/magicreach/state` (`transient_local`), `/magicreach/solve_progress`, `/magicreach/replay_status` (`transient_local`), `/magicreach/workspace_markers` (`transient_local`), `/magicreach/live_gizmos` (`transient_local`), `/magicreach/workspace_cloud` (`transient_local`), `/magicreach/replay_markers` (`transient_local`)

---

## 8. Shareable Browser Permalink Format (Human Review Handoff)

Agents can return a pre-solved link directly to the user whenever the studio is running:

```text
http://localhost:3005/?arm=ur5e&mount=tilted&app=top-down&tilt=35&spin=90&pay=2.0&pts=3000&shape=cylinder&solve=1
```

Supported parameters: `arm`, `mount`, `bpos` (`x,y,z`), `brpy` (`r,p,y`), `tcp` (mm), `app`, `tilt` (deg), `axis` (`x,y,z`), `spin` (deg), `pay` (kg), `v` (m/s), `w` (deg/s), `branch=1`, `thr` (0–100), `shape`, `tz`, `tzc`, `tzs`, `pts` (`500|1400|3000|5000`), `solve=1`.

---

## 9. Verification Commands

- `pixi run test-cpp` — Run all 19 C++20 GoogleTests (kinematics, Coal, TRAC-IK, payload limits, velocity polytope, `SO(3)` tilted-lobe shapes, sampling granularity).
- `pixi run test-ros` — Run all 3 ROS 2 Lyrical adapter tests.
- `pixi run web-build` — Type-check, lint, and build the Next.js Web Studio.
- `pixi run test` — Run C++20, ROS 2, and Web test suites together.
