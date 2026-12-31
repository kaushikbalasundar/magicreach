# Architecture & System Design

## Architecture Summary

MagicReach uses a **single pure-TypeScript kinematics core** (`src/lib/kinematics/`) that executes identically in three places: (1) a browser **Web Worker** keeping Three.js at 60 fps, (2) **Next.js** client components for live Click-to-IK, and (3) a **Node.js CLI** (`bin/magicreach.ts`) for AI agents and CI. All physics and geometry live in **ROS Z-up meters**, converted cleanly to **Three.js Y-up** strictly at the rendering boundary.

---

## 1. Whole-System Architecture Diagram

```mermaid
flowchart TB
    subgraph Entry["User & Agent Entry Points"]
        direction LR
        USER["Browser User\n3D CAD Workbench"]
        DEV["Terminal / CI\npixi run cli"]
        AGENT["AI Agents\nAGENTS.md Playbook"]
        ROS_EXT["External ROS 2 Stack\nRViz2 / MoveIt 2 / Nodes"]
    end

    subgraph Pixi["Unified Pixi Workspace (pixi.toml)"]
        ENV["RoboStack ROS 2 Jazzy / Kilted • Node.js 22 • Python 3.12 • colcon"]
    end

    subgraph WebApp["Browser 3D CAD Workbench (Next.js 15 + React 19 + Three.js)"]
        HDR["HeaderBar\nLive Coverage / Volume / Dex / Torque"]
        SIDE["LeftSidebar Inspector\nTask CAD Controls • Robot/URDF + Sample ZIP • Optimize"]
        VP["Viewport3D + Overlay\nThree.js Y-up • STL/OBJ/DAE • 5 Modes • Slicer • IK Probe • Ghost"]
        REP["ReportDrawer\nDecision Brief • Histograms • Joint Load • HTML/MD/JSON"]
        WW["kinematics.worker.ts\nOff-Main-Thread Compute"]
        HDR --- SIDE
        SIDE <--> VP
        VP <--> REP
        SIDE <-->|postMessage| WW
    end

    subgraph API["Constraint Parser Route (/api/assistant)"]
        LLM["llm-client.ts\nOptional Gemini / OpenAI / Anthropic"]
        NLP["fallback-parser.ts\nOffline Robotics NLP + Clarifying Questions"]
        LLM -.->|No key or offline| NLP
    end

    subgraph Core["Shared Pure-TypeScript Core (src/lib/ — ROS Z-up, Zero DOM)"]
        URDF["urdf-parser.ts + urdf-builder.ts\n12-Arm Catalog + .URDF / .ZIP Extractor"]
        KIN["math.ts + fk-ik.ts\nSE(3) • 6xN Jacobian • Ellipsoid • Torque • Multi-Start DLS IK • AABB"]
        WS["workspace.ts + optimizer.ts\nMonte Carlo Voxels • Target IK Grid • 6 Mounts + Cross-Arm Ranking"]
        SUM["summary.ts + exporter.ts\nDecision Brief (GO/CONDITIONAL/NO-GO) • HTML / MD / JSON"]
        URDF --> KIN --> WS --> SUM
    end

    subgraph ROS2["Headless CLI & Native ROS 2 Package (magicreach_ros)"]
        CLI["bin/magicreach.ts\nanalyze • optimize-config • compare-arms • check-pose • export-urdf"]
        BRIDGE["engine_bridge.py + urdf_exporter.py\nZero-Duplication Core Bridge"]
        NODE["workspace_node.py (rclpy)\n/magicreach/brief • /analysis_json • /workspace_markers • /reanalyze"]
        RSP["robot_state_publisher\n/robot_description + /tf"]
        CLI --> BRIDGE --> NODE
        NODE -->|/joint_states| RSP
    end

    USER --> WebApp
    DEV --> CLI
    AGENT --> CLI
    AGENT --> NODE
    ROS_EXT <-->|/target_pose, /task_json, /markers, /tf| NODE
    ROS_EXT <--> RSP
    Pixi -.-> WebApp
    Pixi -.-> ROS2

    SIDE <-->|POST /api/assistant| API
    WW --> Core
    VP -->|Live Click-to-IK| KIN
    CLI --> Core
```

---

## 2. Coordinate System Contract (ROS Z-Up ↔ Three.js Y-Up)

Robotics URDF files, ROS 2, MoveIt 2, and MuJoCo use a **right-handed Z-up** frame (`+X` forward, `+Y` left, `+Z` up). Three.js WebGL cameras and `OrbitControls` assume **right-handed Y-up** (`+X` right, `+Y` up, `+Z` toward viewer).

MagicReach enforces a strict boundary:
- **Every calculation** inside `src/lib/kinematics/`, `src/lib/assistant/`, `src/lib/robots/`, `bin/magicreach.ts`, and exported JSON/Markdown/HTML reports is strictly **ROS Z-up in meters and radians**.
- **Only `src/components/Viewport3D.tsx`** applies the orthogonal similarity transform $B$ when creating Three.js transforms and raycasting clicks back to ROS coordinates:

```math
\mathbf{p}_{\text{three}} = B\,\mathbf{p}_{\text{ros}} =
\begin{bmatrix}
1 & 0 & 0 \\
0 & 0 & 1 \\
0 & -1 & 0
\end{bmatrix}
\begin{bmatrix} x \\ y \\ z \end{bmatrix}
=
\begin{bmatrix} x \\ z \\ -y \end{bmatrix},
\qquad
M_{\text{three}} = B\,M_{\text{ros}}\,B^{-1}
```

Because $B$ is a pure $+90^\circ$ rotation around $+X$ ($\det(B) = +1$), handedness, right-hand screw axes, cylinder Z-alignment (ROS local $+Z$ maps directly to Three.js CylinderGeometry local $+Y$), and ellipsoid principal axes remain geometrically exact without mirroring artifacts.

---

## 3. Repository Map

| Path | Responsibility |
| --- | --- |
| `src/lib/kinematics/types.ts` | Canonical TypeScript interfaces (`RobotModel`, `MountConfig`, `TaskConstraintSpec`, `WorkspaceAnalysisResult`, `ConfigCandidate`) + defaults |
| `src/lib/kinematics/math.ts` | Row-major 4×4 homogeneous transforms, Rodrigues rotations, 6×N geometric Jacobian, 3×3 Jacobi eigendecomposition, static gravity torque, linear solver |
| `src/lib/kinematics/urdf-parser.ts` | `fast-xml-parser` URDF parser (Node + Browser + Worker safe) and `JSZip` `.zip` bundle extractor |
| `src/lib/kinematics/fk-ik.ts` | Forward kinematics, segment-vs-AABB obstacle collision checking, multi-start damped-least-squares (DLS) IK |
| `src/lib/kinematics/workspace.ts` | Seeded Monte Carlo workspace envelope sampling, 3D voxel volume estimator, structured target-zone IK grid, joint utilization & bottleneck diagnostics |
| `src/lib/kinematics/optimizer.ts` | Configuration Envisioner generating 6 mount/TCP proposals + cross-arm benchmark ranking |
| `src/lib/kinematics/summary.ts` | **Decision Brief** generator (`GO` / `CONDITIONAL` / `NO-GO`, diagnosis, top fix, 4 health checks) |
| `src/lib/robots/urdf-builder.ts` | Parametric URDF XML generator ensuring every prebuilt arm is a valid downloadable URDF |
| `src/lib/robots/catalog.ts` | 12 curated arms (5 Industrial, 2 Medical KUKA LBR Med, 5 Hobbyist/Embodied-AI) |
| `src/lib/assistant/fallback-parser.ts` | Deterministic robotics NLP parser & contextual clarifying-question engine |
| `src/lib/assistant/llm-client.ts` | Provider-agnostic Gemini / OpenAI / Anthropic JSON client with automatic fallback |
| `src/lib/report/exporter.ts` | Standalone HTML, Markdown, and JSON report generators |
| `src/workers/kinematics.worker.ts` | Web Worker handling `analyze` and `envision` requests without blocking rendering |
| `src/components/Viewport3D.tsx` | Three.js WebGL studio: articulated arm, STL/OBJ/DAE mesh loading, ghost arm, instanced voxels, point clouds, slice plane, manipulability ellipsoid, Click-to-IK |
| `src/components/StudioApp.tsx` | Top-level studio state machine, worker lifecycle, debounced recomputation, request-ID staleness guard |
| `bin/magicreach.ts` | Headless CLI for AI agents and scripts |

---

## 4. Concurrency & GPU Memory Safety

1. **Stale-Response Protection:** `StudioApp.tsx` assigns a monotonically increasing `requestId` to every `analyze` and `envision` message sent to `kinematics.worker.ts`. Rapid slider drags discard out-of-order responses cleanly.
2. **Mesh Buffer Stripping:** Uploaded STL/OBJ/DAE `Uint8Array` buffers are kept strictly on the main thread for Three.js loaders and stripped before `postMessage` to avoid redundant structured cloning.
3. **Explicit Three.js Disposal:** Every scene layer (`robotLayer`, `ghostLayer`, `workspaceLayer`, `sceneObjectsLayer`, `ellipsoidLayer`) runs `disposeObject3D()` on geometry and materials prior to each update so prolonged interactive sessions never leak WebGL buffers.
