# Tutorial 3: Custom URDFs, `SO(3)` Shapes & AI Agents

In this tutorial you will validate a custom URDF, run MagicReach's self-describing AI-agent CLI (`schema` + `compare-arms`), inspect arbitrary `SO(3)` inscribed volumes from JSON, and hand off a pre-solved permalink URL to a human engineer.

---

## Step 1: Upload or Validate a Custom `.urdf` / `.zip`

In the 3D Studio, open **Step 1 → `Change / Upload URDF`** to drag-and-drop any `.urdf` or `.zip` mesh bundle (click **`Sample .ZIP`** to download a reference archive):

![Custom URDF/ZIP uploader and 12-arm catalog in Step 1](../assets/t3-urdf-and-granularity.png)

From a terminal or AI agent, validate before loading:

```bash
pixi run cli validate-urdf --urdf ./public/urdfs/seeed-rebot-b601.urdf
```

Returns `valid: true`, `dof`, `maxReachM`, `baseLink`, `tipLink`, `homeCollisionFree`, and every joint's position, velocity, and effort limits.

---

## Step 2: Let an AI Agent Discover MagicReach (`schema`)

Point any autonomous coding or robotics agent at [`AGENTS.md`](../../AGENTS.md) and [`llms.txt`](../../llms.txt), or let it query the live CLI manifest:

```bash
pixi run cli schema
```

Then benchmark all 12 arms against your task constraints:

```bash
pixi run cli compare-arms --approach top-down --payload 2.0 --samples 500
```

Example top-ranked output:
- `#1 Universal Robots UR10e` — `7929.8 L` feasible (`9570.4 L` max reach, `35.6%` peak torque)
- `#2 Universal Robots UR5e` — `2770.6 L` feasible (`3251.2 L` max reach, `48.6%` peak torque)
- `#3 Franka Emika Panda` — `1293.6 L` feasible (`2404.9 L` max reach, `31.8%` peak torque)

---

## Step 3: Extract Arbitrary `SO(3)` Inscribed Shapes Programmatically

Ask MagicReach for the largest rotated `cuboid`, `cylinder`, or `ellipsoid` that fits inside a tilted mount's feasible workspace:

```bash
pixi run cli analyze --arm ur5e --mount tilted --shape cylinder --samples 900
```

The returned `solvedVolume.shapes.cylinder` object includes exact `center`, `radius`, `height`, `volumeLiters`, `dimensionsLabel`, and the right-handed orthonormal rotation frame `axes: [col0, col1, col2]` (`axes[2]` is the cylinder axis).

---

## Step 4: Return a 1-Click Browser Link for Human Review

After selecting the winning arm and mount, hand the engineer a pre-solved permalink so they can inspect the 3D envelope, slice cutaways, and Solution Replay immediately:

```text
http://localhost:3005/?arm=ur5e&mount=tilted&app=top-down&tilt=35&spin=90&pay=2.0&pts=3000&shape=cylinder&solve=1
```

For full autonomous decision rules (when to change mounts, elevate a pedestal, or switch to a 7-DOF redundant arm), see **[`AGENTS.md`](../../AGENTS.md)**.

Next: **[Tutorial 4: Workpiece Reach Study, Clearance & Base Placement (IRM)](./04-workpiece-reach-and-base-placement.md)** — covers STL/OBJ surface heatmaps, signed Coal clearance, RM4D base placement, and `.pcd`/`.csv`/`.ply` export.
