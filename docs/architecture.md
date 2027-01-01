# Architecture & System Design

MagicReach separates deterministic robotics computation from middleware and browser rendering using a **hexagonal C++20 core** (`cpp/`), a **first-class ROS 2 Lyrical node** (`magicreach_ros/` + `magicreach_interfaces/` over `rmw_zenoh_cpp`), and a **Next.js 15 web studio** built on upstream **`Yadunund/zenoh-ros-web`** (zero vendored/copied visualizer code).

---

## 1. Whole-System Architecture Diagram

```mermaid
flowchart TB
    subgraph Entry["Entry Points"]
        direction LR
        USER["Human Engineer<br/>(Browser 3D Studio)"]
        CLI_U["Terminal / CI<br/>(pixi run cli)"]
        AGENT["Autonomous AI Agent<br/>(AGENTS.md + llms.txt)"]
        RVIZ["RViz2 / MoveIt 2<br/>(Native ROS 2 Clients)"]
    end

    subgraph Pixi["Unified Pixi Environment (pixi.toml — ROS 2 Lyrical)"]
        ENV["RoboStack robostack-lyrical • Pinocchio 4.1 • TRAC-IK 2.2 • Coal 3.0 • Node.js 22"]
    end

    subgraph Web["Web Studio (Next.js 15 + React 19 + zenoh-ros-web)"]
        HDR["HeaderBar<br/>Share URL • Copy MD • Report • .URDF"]
        SIDE["LeftSidebar (3-Step Flow)<br/>Step 1 Motion • Step 2 Scene • Step 3 Solve/Chips/Granularity"]
        VP["ZenohViewport (zenoh-ros-web/viz)<br/>robot-model • marker-array • point-cloud • interactive-markers"]
        URL["url-state.ts<br/>Permalink Hydration & Markdown Spec"]
        HDR --- SIDE
        SIDE <--> VP
        HDR --- URL
    end

    subgraph Transport["Stock Zenoh Router (rmw_zenohd)"]
        ROUTER["TCP 7491 (Native ROS 2)<br/>WS 7492 (Browser CDR)"]
    end

    subgraph ROS["ROS 2 Lyrical Packages (magicreach_interfaces + magicreach_ros)"]
        NODE["workspace_node (rclcpp MultiThreadedExecutor)<br/>3 Callback Groups: Realtime • Solver • Optimizer"]
        PUB["Publishers<br/>/robot_description • /tf • /joint_states<br/>workspace_markers • live_gizmos • workspace_cloud"]
        SRV["8 Services<br/>list_robots • select_robot • analyze_workspace • solve_ik<br/>set_joint_state • optimize_config • control_replay • set_slice"]
        NODE --- PUB
        NODE --- SRV
    end

    subgraph Core["Hexagonal C++20 Core (cpp/ — Zero ROS/DOM Dependencies)"]
        APP["app/<br/>WorkspaceService • RobotCatalog • ConfigOptimizer • DecisionBrief • JsonCodec"]
        DOMAIN["core/<br/>workspace_sampler (3D IK Map & BFS) • volume_solver (Surface Nets & SO(3))<br/>velocity_polytope • axial_spin"]
        BACK["backends/<br/>PinocchioModel (FK/J/Gravity) • TracIkSolver • CoalCollisionChecker"]
        CLI["apps/cli/main.cpp<br/>schema • list-arms • validate-urdf • analyze • check-pose • optimize-config • compare-arms"]
        APP --> DOMAIN --> BACK
        CLI --> APP
    end

    USER --> Web
    CLI_U --> CLI
    AGENT --> CLI
    AGENT --> SRV
    Web <-->|"zenoh-ros-web CDR/RIHS01"| ROUTER
    ROUTER <-->|"rmw_zenoh_cpp"| ROS
    RVIZ <--> ROUTER
    NODE --> APP
    Pixi -.-> Core
    Pixi -.-> ROS
    Pixi -.-> Web
```

---

## 2. How Upstream `zenoh-ros-web` Is Integrated

MagicReach consumes `github:Yadunund/zenoh-ros-web` purely as an npm dependency across three layers:

1. **`zenoh-ros-web/zenoh` (`Session`):** Direct browser WebSocket connection to stock `rmw_zenohd` (no `rosbridge_server`).
2. **`zenoh-ros-web/ros` (`createNode`, `QoS`, CDR + RIHS01 hashing):** Typed subscriptions and service calls matching `magicreach_interfaces` definitions at runtime.
3. **`zenoh-ros-web/viz` (`createViewer`):**
   - `robot-model`: Renders `/robot_description` CAD meshes (`.dae`/`.stl`) driven live by `/tf`, wrapped with a 4-retry self-healing `MeshLoader` cache.
   - `marker-array` (9 filtered namespaces): `iso_surface`, `inscribed_shape`, `reach_envelope`, `singularities`, `slice_plane`, `approach_cone`, `spin_spiral`, `obstacles`, `target_zone_box`, `ellipsoid`, `target_grid`, `waypoints`, `replay_markers`.
   - `point-cloud`: Constant-width `6,000`-point `PointCloud2` (NaN-padded tail prevents Three.js `InterleavedBuffer` shrink crashes).
   - `interactive-markers`: 3D draggable obstacle handles synced to Coal collision geometry.
   - `publish-point`, `setView`, `renderNow`: Click-to-IK raycasting, `Iso/Top/Front/Side` camera snaps, and fresh-frame PNG spec-card exports.

---

## 3. Coordinate System Contract

All kinematics, collisions, `SO(3)` inscribed volumes, ROS 2 messages, and CLI JSON outputs operate strictly in **right-handed ROS Z-up** (`+X` forward, `+Y` left, `+Z` up, meters, radians). Conversion into Three.js Y-up happens entirely inside `zenoh-ros-web/viz`.

```math
\mathbf{p}_{\text{three}} = B\,\mathbf{p}_{\text{ros}} =
\begin{bmatrix}
1 & 0 & 0 \\
0 & 0 & 1 \\
0 & -1 & 0
\end{bmatrix}
\begin{bmatrix} x \\ y \\ z \end{bmatrix}
=
\begin{bmatrix} x \\ z \\ -y \end{bmatrix}
```

---

## 4. Repository Map

| Path | Responsibility |
| --- | --- |
| `cpp/include/magicreach/core/` | Pure domain types, ports, sampler, Surface Nets + `SO(3)` volume solver, velocity polytope, axial spin |
| `cpp/src/backends/` | `PinocchioModel` (FK, Jacobian, SVD, gravity torques), `TracIkSolver` (thread-safe worker clones), `CoalCollisionChecker` |
| `cpp/src/app/` | `WorkspaceService`, `RobotCatalog`, `ConfigOptimizer`, `DecisionBrief`, `JsonCodec` |
| `cpp/apps/cli/main.cpp` | Headless C++20 CLI (`schema`, `list-arms`, `validate-urdf`, `analyze`, `check-pose`, `optimize-config`, `compare-arms`, `export-urdf`) |
| `cpp/tests/` | 19 GoogleTests verifying backends, all 12 arms, payload limits, velocity polytope, `SO(3)` tilted shapes, and granularity |
| `magicreach_interfaces/` | Custom ROS 2 `.msg` and `.srv` definitions |
| `magicreach_ros/` | `workspace_node.cpp`, `visualization_builders.cpp`, `ros_conversions.cpp`, launch file, and 3 adapter tests |
| `src/components/` | `StudioApp.tsx`, `HeaderBar.tsx`, `LeftSidebar.tsx`, `ViewportOverlay.tsx`, `ZenohViewport.tsx`, `ReportDrawer.tsx` |
| `src/lib/ros/` | `client.ts`, `definitions.ts`, `state-mapper.ts` (typed `zenoh-ros-web` bridge) |
| `src/lib/share/url-state.ts` | Shareable permalink encoder/decoder and Markdown brief generator |
| `public/urdfs/` & `public/meshes/` | Official URDFs + STL/DAE CAD meshes for all 12 arms |
| `AGENTS.md` & `llms.txt` | AI agent playbook and LLM discovery index |

---

## 5. Threading & Performance Design

- **Multi-Threaded 3D Capability Map:** `workspace_sampler.cpp` uses a lock-free `Pinocchio` model and per-thread `TRAC-IK` worker clones (up to 8 threads) to evaluate full 3D grids in ~0.3–1.5 s.
- **Fast Re-Extraction (~15–80 ms):** Changing only Reliability Threshold or Envelope Shape reuses cached samples without re-running IK.
- **Isolated ROS 2 Callback Groups:** `workspace_node.cpp` isolates realtime (`solve_ik`, `set_joint_state`, `set_slice`, `control_replay`), solver (`analyze_workspace`, `select_robot`), and optimizer (`optimize_config`) callbacks on a 3-thread `MultiThreadedExecutor`.
- **Change-Guarded `/robot_description`:** `publishRobotDescriptionIfChangedLocked` only republishes `/robot_description` when switching arms or uploading custom URDFs, avoiding unnecessary mesh reloads during slider drags or solves.
