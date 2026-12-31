# Headless CLI & AI Agent Integration Guide

> **30-Second Agent Quickstart**
>
> Run two commands to decide whether a robot can do a task and find the optimal mount/arm:
> ```bash
> # 1. Get an instant 30-second Go/No-Go brief + top fix
> npm run cli -- optimize-config --arm seeed-rebot-b601 --center 0.35,0,0.14 --size 0.32,0.26,0.12 --approach top-down --payload 0.8 --brief
>
> # 2. Or omit --brief to get full machine-readable JSON (includes summary30s + ranked candidates)
> npm run cli -- optimize-config --arm seeed-rebot-b601 --center 0.35,0,0.14 --size 0.32,0.26,0.12 --approach top-down --payload 0.8
> ```
> For full autonomous decision rules (when to switch mounts vs switch arms), see [`AGENTS.md`](../AGENTS.md).

---

## 1. CLI Command Reference

Invoke via `npm run cli -- <command> [flags]` (powered by `tsx bin/magicreach.ts`).

| Command | Purpose | Key Flags |
| --- | --- | --- |
| `list-arms` | List all 12 curated arms with specs & IDs | — |
| `validate-urdf` | Inspect a custom `.urdf` or `.zip` bundle (DOF, limits, reach) | `--urdf <path>` |
| `analyze` | Compute full workspace metrics, bottlenecks, joint loads & `summary30s` | `--arm`, `--urdf`, `--task`, `--mount`, `--center`, `--size`, `--approach`, `--max-tilt`, `--payload`, `--samples`, `--brief` |
| `optimize-config` | Evaluate 6 mount/TCP configs + alternative arms & rank by composite score | Same as `analyze` + `--no-arm-compare`, `--brief` |
| `compare-arms` | Rank every arm in a category (`industrial`, `medical`, `hobbyist`, `all`) | `--category`, `--task`, `--center`, `--size`, `--approach`, `--payload` |
| `check-pose` | Solve IK, manipulability, static torque & collision for one 3D point | `--arm`, `--urdf`, `--target <x,y,z>`, `--approach`, `--payload`, `--base-pos`, `--base-rpy` |

---

## 2. Understanding the 30-Second Output (`--brief` & `summary30s`)

Every `analyze` and `optimize-config` response includes a `summary30s` object (and `--brief` prints its 4-line terminal summary):

```json
{
  "headline": "Partially viable: Seeed reBot Arm B601 covers 66.7% — a mount adjustment can optimize it.",
  "decision": "CONDITIONAL",
  "diagnosis": "33% of target points collide with Workbench Surface — elevate base on a pedestal or invert mount above workspace.",
  "topAction": "Switch Seeed reBot Arm B601 to \"Elevated Pedestal Mount\" to lift coverage from 66.7% → 100% (+33.3%).",
  "potentialGainPct": 33.3,
  "checks": [
    { "label": "Task Coverage", "value": "66.7%", "status": "warn", "detail": "Raw reach 100% • 184.2 L useful" },
    { "label": "Dexterity", "value": "54%", "status": "pass", "detail": "Isotropy 49% (singularity margin)" },
    { "label": "Torque Safety", "value": "38.4%", "status": "pass", "detail": "Peak load at 0.8 kg payload" },
    { "label": "Obstacle Clearance", "value": "67%", "status": "fail", "detail": "1 scene keep-out" }
  ]
}
```

---

## 3. Custom JSON File Schemas (`--task` and `--mount`)

### `task.json` (`TaskConstraintSpec`)
```json
{
  "id": "surgical-ultrasound",
  "summary": "Ultrasound scan over patient torso with 2.5 kg probe",
  "targetZone": {
    "label": "Clinical Scan Volume",
    "shape": "box",
    "center": [0.46, 0.0, 0.24],
    "size": [0.36, 0.32, 0.20]
  },
  "approach": {
    "mode": "top-down",
    "axis": [0, 0, -1],
    "maxTiltDeg": 25
  },
  "obstacles": [
    {
      "id": "table",
      "label": "Surgical Bed",
      "kind": "table",
      "center": [0.25, 0, -0.025],
      "size": [1.4, 1.2, 0.05]
    }
  ],
  "payloadKg": 2.5,
  "minManipulability": 0.18,
  "minJointMargin": 0.03,
  "torqueSafetyFactor": 1.35
}
```

### `mount.json` (`MountConfig`)
```json
{
  "type": "ceiling",
  "label": "Overhead Gantry",
  "basePosition": [0.30, 0.0, 0.88],
  "baseRpy": [3.14159, 0.0, 0.0],
  "tcpOffset": [0.0, 0.0, 0.10],
  "tcpRpy": [0.0, 0.0, 0.0]
}
```

---

## 4. CI/CD Hardware Gate Example

Gate robot cell layout changes automatically in GitHub Actions or local scripts:
```bash
DECISION=$(npm run cli -- analyze --arm kuka-lbr-med-7 --task ./cell_task.json --mount ./cell_mount.json | node -e "const d=JSON.parse(require('fs').readFileSync(0,'utf8')); console.log(d.summary30s.decision)")
test "$DECISION" = "GO" || { echo "Workspace check failed: $DECISION"; exit 1; }
```
