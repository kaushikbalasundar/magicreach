# Tutorial 1: Desktop Pick-and-Place with Seeed reBot Arm B601

In this tutorial you will evaluate the open-source **Seeed reBot Arm B601** (6-DOF, 620 mm reach, 2.0 kg rated payload) for a top-down desktop pick-and-place setup with a `0.8 kg` gripper + object payload.

---

## Step 1: Open the Configured Arm & Approach Cone

Open this pre-configured link (or pick **Seeed reBot Arm B601** manually in Step 1, select **`-Z`** with `±35°` cone, and set Payload to `0.8 kg`):

```text
http://localhost:3005/?arm=seeed-rebot-b601&app=top-down&tilt=35&pay=0.8
```

Confirm the yellow-and-black **Seeed reBot Arm B601** STL model renders cleanly with the amber `-Z ±35°` approach cone at `tool0`:

![Seeed reBot Arm B601 in Step 1 with -Z ±35° approach cone and 0.8 kg payload](../assets/t1-rebot-step1.png)

---

## Step 2: Optionally Check Obstacles & Base Mount

Switch to **Step 2 (`Scene`)**:
- Leave **Target Grid** `OFF` to measure the full usable desktop volume.
- Optionally add **`+ Workbench`** (`0.25, 0, -0.025`) to carve out the table surface via Coal collision checking, dial in a **`Clearance Margin`** (`0–150 mm` signed `coal::distance` buffer), or pick **`Pedestal`** to lift the shoulder clear of low fixtures.

---

## Step 3: Solve the Feasible Workspace

Click **3 Workspace** (or press `3`). The multi-threaded C++20 solver evaluates the 3D Task-Space IK Capability Map in under a second (`0.96s` at `Standard` granularity):

![Seeed reBot Arm B601 solved feasible workspace showing 264.4 L feasible vs 613.4 L max reach](../assets/t1-rebot-solved.png)

Observed results:
- **Feasible Workspace (`ρ ≥ 80%`):** **`264.4 L`** (`94 × 104 × 58 cm span`)
- **Max Reach Envelope:** **`613.4 L`**
- **Removable Chips:** `-Z ±35° ×` and `0.8 kg ×` — click `×` on either chip to immediately see how relaxing the constraint expands the volume live!

---

## Step 4: Verify via Headless CLI & Export

Run the same check programmatically for CI or documentation:

```bash
pixi run cli analyze --arm seeed-rebot-b601 --approach top-down --max-tilt 35 --payload 0.8 --min-clearance 0.04 --export-pcd rebot.pcd --export-csv rebot.csv --brief
```

Want to inspect the arm's rated specs or use it in MoveIt 2? Click **`.URDF`** in the top bar or run:

```bash
pixi run cli export-urdf --arm seeed-rebot-b601 > rebot.urdf
```

Next: **[Tutorial 2: Medical 7-DOF Cell with KUKA LBR Med 7 & ROS 2](./02-medical-ultrasound-kuka-lbr-med.md)**.
