# Tutorial 1: Desktop Pick-and-Place with the Seeed reBot Arm B601

**Time:** ~8 minutes  
**What you'll learn:** How to go from a plain-English task idea to a verified **100% coverage** hardware layout using MagicReach's **Task AI**, **Clarifying Questions**, **3D Workspace Visualizer**, **Configuration Envisioner (Ghost Overlay)**, **Decision Brief**, and **Headless CLI**.

---

## The Real-World Scenario

Imagine you just assembled a **Seeed reBot Arm B601** (an open-source 6-DOF Embodied AI / LeRobot arm with 620 mm reach and 2.0 kg payload) on your desk. You want to train an imitation-learning policy to pick small parts weighing **0.8 kg** (including the parallel gripper) out of a **32 × 26 × 12 cm** tray sitting **35 cm** in front of the robot base, approaching **straight down from above**.

Before you screw the arm onto the table and record 100 teleoperation episodes, you want to know:
1. *Can the reBot Arm B601 smoothly cover the entire tray?*
2. *If any corners struggle, what simple mount or wrist change fixes it?*

---

## Step 1: Select the Seeed reBot Arm B601

1. Start the 3D Studio:
   ```bash
   pixi run web-dev
   ```
   Open **[http://localhost:3000](http://localhost:3000)**.
2. In the left sidebar, click the **Arms & URDF** tab.
3. Click the **Hobbyist / AI** filter pill, then select **Seeed reBot Arm B601** (`6-DOF • 620 mm reach • 2.0 kg payload`).
4. Notice the 3D viewport immediately updates to show the dark carbon-slate reBot arm with emerald joint rings, surrounded by its live 3D workspace cloud.

![Seeed reBot Arm B601 loaded in MagicReach with Dexterity Heatmap and XZ Slicer](../assets/02-arms-and-dexterity.png)

---

## Step 2: Describe Your Task in Plain English (and Answer Clarifying Questions)

1. Switch to the **Task AI** tab in the left sidebar.
2. Type a casual description — intentionally leaving out a few details so you can see how MagicReach asks clarifying questions:
   > *"I want to pick and place parts across a 32x26x12 cm tray at distance 35 cm"*
3. Press **Enter**. MagicReach immediately parses your tray dimensions (`32 × 26 × 12 cm`) and distance (`X = 0.35 m`), resizes the cyan target box in 3D, and replies with **clickable clarifying question chips** for the missing details:
   - **Approach orientation:** Click **`Flexible top-down (±40°)`** or type *"Use a top-down vertical approach within ±35 degrees."*
   - **Payload weight:** Type *"The total payload including gripper is 0.8 kg."*
   - **Obstacles:** Click **`Open workbench only`**.

Every time you click a chip or answer a question, the Web Worker silently recomputes 2,400 workspace samples and 48 structured IK probes inside your tray in under 150 ms — without ever freezing the 3D viewport.

![Seeed reBot Arm B601 with Task AI parsed constraint badges and clickable clarifying question chips](../assets/t1-rebot-clarifying.png)

---

## Step 3: Read the Decision Brief

Click **Kinematic Report** in the top header bar. Right at the top of the report drawer, you will see the **Decision Brief**:

- **Decision Badge:** `CONDITIONAL` *(74.1% useful coverage)*
- **Why:** *"26% of target points sit near kinematic singularities or joint stops (low manipulability)."*
- **4-Glance Health Strip:**
  - **Task Coverage:** `74.1%` (`WARN`) — raw reach is high, so the arm *can* touch the tray, but about a quarter of the tray feels awkward/singular.
  - **Dexterity:** `73%` (`PASS`)
  - **Torque Safety:** `38.8%` (`PASS`) — 0.8 kg is well inside the B601's 2.0 kg capacity!
  - **Obstacle Clearance:** `100%` (`PASS`)

**Why did 26% of the tray fail?** Because on a flat tabletop mount, pointing the straight wrist directly downward near the closer/lower edges of the tray forces the wrist joints close to their hard stops and flattens the manipulability ellipsoid.

---

## Step 4: Inspect the Problem Visually in 3D

Close the report drawer and explore *where* those awkward points sit:

1. In the top-left floating toolbar over the 3D viewport, click **`Target Grid`**. Now you see crisp colored spheres inside the cyan tray:
   - **Green spheres:** Smooth, collision-free, top-down reachable poses.
   - **Amber spheres:** Reachable, but struggling with wrist singularity or approach tilt.
2. Make sure **`Click-to-IK Active`** (top-right toolbar) and **`Ellipsoid`** are both highlighted.
3. Click on a **green sphere** near the center of the tray (`[0.35, 0.05, 0.16]`):
   - The reBot arm snaps smoothly to that pick pose.
   - The glowing green **3D Manipulability Ellipsoid** around the TCP looks plump and balanced (`Iso: 55%`, `Torque: 28%`, `tilt: 3°`).
4. Now click on an **amber sphere** near an edge:
   - Watch the ellipsoid flatten and shift amber/red as the wrist nears its joint limit!
5. Try the **Cross-Section Slicer** (bottom-left): switch from `3D` to `XZ` and drag the slider across `Y = 0.00 m` to inspect the side-profile sweet spot of the workspace.

---

## Step 5: Envision & Preview Better Configurations (3D Ghost Overlay)

Now let MagicReach solve the problem for you:

1. Click the **Envision** tab in the left sidebar (or click **Envision Configs** in the top bar).
2. Filter by **`Current Arm Mounts`** to see all 6 mounting and tooling ideas tested specifically for your Seeed reBot Arm B601.
3. Look at the top recommendation:
   - **`Extended Reach + 45° Angled Wrist TCP`** — **100% coverage (`+25.9%`)**!
   - *Engineering rationale:* Adding a simple 3D-printed 45° angled gripper bracket aligns the tool axis naturally with top-down picking while keeping all 6 wrist joints comfortably in the middle of their travel!
4. **Hover** over that card (or click **`Ghost`** to pin it):
   - A glowing **translucent purple ghost arm** appears right inside the 3D viewport alongside your current arm so you can visually compare the elevated pedestal + angled wrist geometry in space.
5. Click **`Apply`** (or click **`Apply Top Fix (+25.9%)`** inside the Report Drawer).
6. Watch the top verdict badge turn green **`OPTIMAL • 100%`** (`GO`)!

![Applying Extended Reach + 45° Angled Wrist TCP lifts Seeed reBot Arm B601 to OPTIMAL 100% coverage](../assets/t1-rebot-optimal.png)

---

## Step 6: Export Your Engineering Report & URDF

1. Open **Kinematic Report** again:
   - Confirm the **Decision Brief** now shows **`GO`**.
   - Click **`HTML`** to download a standalone shareable interactive report (`magicreach-seeed-rebot-b601-report.html`), **`MD`** to paste into a GitHub issue or team wiki, or **`JSON`** for downstream scripts.

![Interactive Kinematic Analysis Report showing GO Decision Brief, 100% coverage, manipulability histogram, and joint utilization](../assets/04-kinematic-report-30s.png)
2. Click **`.URDF`** in the top header bar if you want to drop the exact robot model into ROS 2, MoveIt 2, or MuJoCo.

---

## Bonus: Run This Exact Same Analysis from the Terminal (or ROS 2!)

Everything you just did visually takes **one command** in Pixi:

```bash
pixi run cli optimize-config \
  --arm seeed-rebot-b601 \
  --center 0.35,0,0.14 \
  --size 0.32,0.26,0.12 \
  --approach top-down \
  --payload 0.8 \
  --brief
```

**Actual output:**
```text
[CONDITIONAL] Partially viable: Seeed reBot Arm B601 covers 74.1% — a mount adjustment can optimize it.
Why:    26% of target points sit near kinematic singularities or joint stops (low manipulability).
Action: Switch Seeed reBot Arm B601 to "Extended Reach + 45° Angled Wrist TCP" to lift coverage from 74.1% → 100% (+25.9%).
Checks: Task Coverage=74.1% (WARN) | Dexterity=73% (PASS) | Torque Safety=38.8% (PASS) | Obstacle Clearance=100% (PASS)
```

And to inspect a single 3D pick point via CLI:
```bash
pixi run cli check-pose \
  --arm seeed-rebot-b601 \
  --target 0.35,0.05,0.16 \
  --approach top-down \
  --payload 0.8
```

**Actual output (excerpt):**
```json
{
  "robotId": "seeed-rebot-b601",
  "reachable": true,
  "positionErrorM": 0.00671,
  "orientationErrorDeg": 3.18,
  "collisionFree": true,
  "isotropy": 0.546,
  "maxTorqueUtilizationPct": 28.2
}
```

**Next up:** Ready to work with a 7-DOF certified medical arm and live **ROS 2 + RViz2** visualization? Continue to **[Tutorial 2: Medical Ultrasound Cell with KUKA LBR Med 7](./02-medical-ultrasound-kuka-lbr-med.md)**.
