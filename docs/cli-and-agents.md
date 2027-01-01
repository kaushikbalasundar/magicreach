# Headless CLI & AI Agent Integration Guide

MagicReach ships a native C++20 headless CLI (`magicreach_cli`) backed by the exact same **Pinocchio 4.1 + TRAC-IK 2.2 + Coal 3.0** engine used by the ROS 2 Lyrical node and 3D Web Studio. For the complete autonomous decision playbook, see [`AGENTS.md`](../AGENTS.md) and [`llms.txt`](../llms.txt).

---

## 1. Agent Discovery First (`schema`)

Autonomous agents should start by reading the self-describing runtime manifest:

```bash
pixi run cli schema
```

This prints strict JSON documenting `useWhen`, `notFor`, `conventions`, `decisionThresholds`, `cliCommands`, `cliFlags`, `ros2Interfaces`, and `webPermalink` parameters.

---

## 2. CLI Command Reference (`pixi run cli`)

| Command | Purpose | Key Flags |
| --- | --- | --- |
| `schema` | Print self-describing JSON manifest for AI agents | — |
| `list-arms` | List all 12 curated arms with ID, DOF, reach, payload | — |
| `validate-urdf` | Parse custom `.urdf`, run Pinocchio + Coal self-collision check at home | `--urdf <path>` |
| `analyze` | Compute feasible workspace, arbitrary `SO(3)` shapes (with `axes`), metrics & Decision Brief | `--arm`, `--urdf`, `--mount`, `--base-pos`, `--base-rpy`, `--tcp-z`, `--approach`, `--max-tilt`, `--tool-rz`, `--payload`, `--min-clearance`, `--single-branch`, `--linear-speed`, `--angular-speed`, `--threshold`, `--shape`, `--samples`, `--target-shape`, `--center`, `--size`, `--export-pcd`, `--export-csv`, `--export-ply`, `--task`, `--mount-file`, `--brief` |
| `reach-study` | Evaluate workpiece surface reach heatmap (`ros-industrial/reach` style) | `--arm`, `--preset curved-panel\|l-bracket\|dome`, `--mesh <stl\|obj>`, `--pos x,y,z`, `--rpy r,p,y`, `--scale`, `--targets`, `--payload`, `--min-clearance`, `--export-ply` |
| `base-placement` | Compute RM4D-inspired Inverse Reachability Map (IRM) & optimal floor base pose | `--arm`, `--target-center x,y,z`, `--target-size sx,sy,sz`, `--approach`, `--payload`, `--min-clearance`, `--cell-size` |
| `check-pose` | Solve single-pose TRAC-IK + Coal collision + Pinocchio torque + velocity + Tool-Z spin | `--arm`, `--urdf`, `--target <x,y,z>`, `--approach`, `--payload`, `--mount` |
| `optimize-config` | Rank mount presets and alternative arms for a task | Same as `analyze` + `--no-arm-compare` |
| `compare-arms` | Benchmark all catalog arms (or one category) against a task | `--category all\|industrial\|medical\|hobbyist`, `--samples`, plus task flags |
| `export-urdf` | Print raw URDF XML to stdout for MoveIt 2 / Gazebo / Isaac Sim | `--arm <id>` |

> **Parsing tip for scripts:** `kdl_parser` may print `[WARN]` lines to stdout/stderr when a URDF root link specifies `<inertia>`. When piping to `json.loads` / `JSON.parse`, slice from the first `{` character.

---

## 3. Verified Output Examples

### Concise Freeform Decision Brief (`--brief`)

```text
$ pixi run cli analyze --arm ur5e --approach top-down --payload 2.0 --brief

[GO] Ready to deploy: Universal Robots UR5e yields 2843.9 L feasible workspace (80.3% of max reach).
Why:    Workspace satisfies reach, approach, collision, gravity torque, velocity, and dexterity constraints.
Action: Proceed with current mount configuration or run Optimize to compare mounts and arms.
Stats:  Useful=2843.9 L | v_max=0.61 m/s | w_max=126 deg/s | Torque=49.1%
```

### Arbitrary `SO(3)` Inscribed Shapes in JSON (`axes` included)

```json
{
  "shape": "cylinder",
  "label": "Inscribed Cylinder",
  "center": [0.4207, 0.0730, 0.2656],
  "volumeLiters": 683.05,
  "dimensionsLabel": "Ø 141 × 44 cm",
  "radius": 0.7069,
  "height": 0.4350,
  "axes": [
    [0.2741, 0.0, 0.9617],
    [0.2252, 0.9722, -0.0642],
    [-0.9350, 0.2341, 0.2665]
  ]
}
```

### Single-Pose Feasibility Check (`check-pose`)

```json
{
  "reachable": true,
  "positionErrorM": 0.00058,
  "orientationErrorDeg": 0.13,
  "collisionFree": true,
  "isotropy": 0.278,
  "yoshikawaManipulability": 0.135,
  "maxTorqueUtilizationPct": 20.7,
  "maxLinearSpeedMs": 0.65,
  "maxAngularSpeedDegS": 122.8,
  "achievableToolZSpinDeg": 180.0
}
```

---

## 4. Custom JSON File Schemas (`--task` and `--mount-file`)

### `task.json`
```json
{
  "approachMode": "top-down",
  "approachAxis": [0, 0, -1],
  "maxTiltDeg": 30,
  "payloadKg": 2.5,
  "minClearanceM": 0.05,
  "requiredToolZSpinDeg": 90,
  "enforceSingleBranch": true,
  "maxLinearSpeedMs": 0.25,
  "maxAngularSpeedDegS": 0,
  "minReachabilityPct": 80,
  "bubbleShape": "cuboid"
}
```

### `mount.json`
```json
{
  "type": "tilted",
  "label": "35° Tilted",
  "basePosition": [0.0, 0.0, 0.18],
  "baseRpy": [0.0, 0.6109, 0.0],
  "tcpOffset": [0.0, 0.0, 0.08],
  "tcpRpy": [0.0, 0.0, 0.0]
}
```

---

## 5. CI/CD Feasibility Gate Example

Fail a pull request automatically if a workcell layout drops below `GO`:

```bash
DECISION=$(pixi run cli analyze --arm kuka-lbr-med-7 --task ./cell_task.json --mount-file ./cell_mount.json \
  | python3 -c "import sys,json; s=sys.stdin.read(); print(json.loads(s[s.find('{'):])['brief']['decision'])")
test "$DECISION" = "GO" || { echo "Workspace check failed: $DECISION"; exit 1; }
```

---

## 6. Human Handoff via Shareable Permalink

After choosing an optimal arm and mount, return a pre-solved URL so a human engineer can inspect the exact 3D volume, slices, and replay in one click:

```text
http://localhost:3005/?arm=ur5e&mount=tilted&app=top-down&tilt=35&spin=90&pay=2.0&pts=3000&shape=cylinder&solve=1
```
