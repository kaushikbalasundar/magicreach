# Contributing to MagicReach

Thank you for helping make **MagicReach** a faster, clearer, and more capable open-source robotic workspace analyzer. This guide covers our architecture rules, local setup with Pixi + ROS 2 Lyrical, common contribution workflows, and our testing bar.

---

## Architecture & Design Rules

MagicReach follows a hexagonal three-layer architecture with a single C++20 source of truth:

```mermaid
flowchart LR
    WEB["Next.js 15 Web Studio<br/>(src/ + zenoh-ros-web)"] <-->|"Native CDR over WS"| ZEN["rmw_zenohd Router<br/>(TCP 7491 / WS 7492)"]
    ZEN <-->|"ROS 2 Lyrical"| ROS["magicreach_ros Node<br/>(magicreach_ros/ + magicreach_interfaces/)"]
    ROS --> CORE["C++20 Core Library<br/>(cpp/: Pinocchio + TRAC-IK + Coal)"]
    CLI["magicreach_cli<br/>(cpp/apps/cli/)"] --> CORE
```

Please follow these core invariants in every pull request:

1. **Keep kinematics math in C++20 (`cpp/`):** Never duplicate FK, IK, torque, collision, or volume-fitting logic in TypeScript. Both `magicreach_cli` and `magicreach_ros` link the exact same `cpp/src/` files.
2. **Keep ROS 2 `.msg`/`.srv` definitions bit-for-bit aligned:** Any field added or reordered in `magicreach_interfaces/msg/*` or `srv/*` must be copied identically (same names, types, and field order) into `src/lib/ros/definitions.ts` so `zenoh-ros-web` and `magicreach_ros` compute matching RIHS01 type hashes.
3. **Preserve constant-width `PointCloud2` buffers:** `magicreach_ros/src/visualization_builders.cpp` pads `/magicreach/workspace_cloud` to a fixed width of `6000` points (`NaN` tail) so Three.js / `zenoh-ros-web` WebGL `InterleavedBuffer` uploads never resize downward and crash.
4. **Reuse mature open-source foundations:** Prefer Pinocchio, TRAC-IK, Coal, Eigen, and upstream `zenoh-ros-web` APIs over custom reimplementations. Never fork or vendor upstream `zenoh-ros-web` source code directly into the repo.
5. **Dual-compile source lists:** When adding a new `.cpp` file under `cpp/src/`, register it in **both** `cpp/CMakeLists.txt` (`magicreach_core`) and `magicreach_ros/CMakeLists.txt` (`magicreach_core_ros`).

---

## Local Development Setup

MagicReach uses **[Pixi](https://pixi.sh)** to provision **ROS 2 Lyrical** (`robostack-lyrical`), Pinocchio 4.1, TRAC-IK 2.2, Coal 3.0, CMake/Ninja, and Node.js 22 natively—no Docker required.

```bash
git clone git@github.com:kaushikbalasundar/magicreach.git
cd magicreach

pixi install             # Provision ROS 2 Lyrical + C++20 libs + Node.js 22
pixi run web-install     # Install Next.js 15 + upstream zenoh-ros-web
pixi run build-cpp       # Build libmagicreach_core, magicreach_cli & GoogleTests
pixi run build-ros       # Build magicreach_interfaces & magicreach_ros via colcon
pixi run dev             # Launch rmw_zenohd + magicreach_ros + 3D Web Studio
```

Open `http://localhost:3005` once the `ROS 2 · Zenoh` badge turns green.

---

## Common Contribution Workflows

### Adding a New Built-In Robot Arm

1. Place the clean `.urdf` under `public/urdfs/<arm-id>.urdf` and visual meshes (`.stl`/`.dae`) under `public/meshes/<arm-id>/` using `package://magicreach_meshes/...` URIs.
2. Register metadata (name, category, DOF, reach, rated `payload_kg`, `base_link`, `tip_link`, home joint angles) in `cpp/src/app/robot_catalog.cpp` and `src/lib/robots/catalog.ts`.
3. Verify the arm loads, passes Coal self-collision at home, and respects rated payload/effort limits via:
   ```bash
   pixi run cli validate-urdf --urdf ./public/urdfs/<arm-id>.urdf
   pixi run test-cpp
   ```

### Adding an Evaluator, Workpiece Preset, or Exporter

- **C++20 Evaluators & Clearance:** Extend `cpp/include/magicreach/core/types.hpp` and `cpp/src/core/workspace_sampler.cpp`. Keep signed distance queries via `coal::distance` inside `cpp/src/backends/coal_collision.cpp`.
- **Workpiece Presets:** Add procedural CAD presets inside `buildWorkpiecePreset()` in `cpp/src/core/workpiece_reach.cpp` with consistent outward triangle winding.
- **Map Exporters:** Add pure string serializers to `cpp/include/magicreach/app/map_exporter.hpp` / `cpp/src/app/map_exporter.cpp`, then expose them in `cpp/apps/cli/main.cpp` and `/magicreach/export_map`.

### Modifying ROS 2 Interfaces

1. Edit or add `.msg` / `.srv` files in `magicreach_interfaces/` and register new files in `magicreach_interfaces/CMakeLists.txt`.
2. Mirror the **exact** IDL text in `src/lib/ros/definitions.ts`.
3. Update typed wrappers in `src/lib/ros/client.ts` and mappers in `src/lib/ros/state-mapper.ts`.
4. Rebuild both ROS and Web layers (`pixi run build-ros && pixi run web-build`).

---

## Code Style & Repository Hygiene

- **C++20:** Compile cleanly with `-Wall -Wextra -Wpedantic` (no new compiler warnings). Prefer clear hexagonal separation (`core/` pure math, `backends/` Pinocchio/TRAC-IK/Coal adapters, `app/` CLI & ROS orchestration).
- **TypeScript / React:** Keep Next.js builds strictly type-checked and lint-clean (`pixi run web-build`).
- **Docs & Agent Schema:** When adding or renaming CLI commands, flags, ROS services, or topics, update:
  - `buildAgentSchema()` in `cpp/apps/cli/main.cpp` (`pixi run cli schema`)
  - `AGENTS.md`, `llms.txt`, and the matching guide under `docs/`
- **Keep the repo clean:** Do not commit `logs/session_inputs.jsonl`, temporary `.pcd`/`.ply`/`.csv` outputs, or scratch recorder scripts.

---

## Testing & PR Checklist

Run every relevant suite before opening a pull request:

```bash
pixi run build-cpp && pixi run test-cpp   # 24 C++20 GoogleTests
pixi run build-ros && pixi run test-ros   # 3 ROS 2 Lyrical adapter tests
pixi run web-build                        # Next.js 15 type-check, lint & production build
```

For any UI or 3D viewport change:
- Verify the live app at `http://localhost:3005/` end-to-end in a browser with `0` uncaught React, JavaScript, or WebGL console errors.
- Attach a brief screenshot or clip in your PR description for visual changes.

---

## Opening a Pull Request

1. Branch from `main` using a descriptive name (e.g., `feat/my-evaluator` or `fix/urdf-mesh-loading`).
2. Keep commits focused with clear, imperative subjects.
3. Describe *what* changed, *why*, and paste the summary output of `test-cpp`, `test-ros`, and `web-build`.
