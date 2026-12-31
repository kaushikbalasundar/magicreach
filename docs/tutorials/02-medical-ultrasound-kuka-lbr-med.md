# Tutorial 2: Designing a Medical Ultrasound Cell with KUKA LBR Med 7 + ROS 2 & RViz2

**Time:** ~8 minutes  
**What you'll learn:** How to evaluate a **7-DOF certified medical cobot** (*KUKA LBR Med 7 R800*), see how cart/table elevation dramatically changes coverage (**70.4% → 88.9% `GO` with 97% dexterity**), and launch the live workspace and TF tree inside **ROS 2 + RViz2** via Pixi.

---

## The Real-World Scenario

You are designing a robotic ultrasound station using a **KUKA LBR Med 7 R800** (an IEC 60601-certified, 7-DOF torque-sensing medical manipulator with 800 mm reach and 7 kg payload).

Your clinical constraints:
- **Scan Volume:** A `36 × 30 × 18 cm` region over a patient torso
- **Probe + Force Sensor Payload:** `3.0 kg`
- **Probe Angle:** Top-down approach within **±25°** so the ultrasound probe stays normal to the skin
- **Dexterity Priority:** High manipulability so the clinician can smoothly glide and tilt the probe without hitting joint singularities

---

## Step 1: Load the KUKA LBR Med 7 in MagicReach Studio

1. Open **[http://localhost:3000](http://localhost:3000)** (`pixi run web-dev`).
2. Open the **Arms & URDF** tab and filter by **`Medical`**.
3. Select **KUKA LBR Med 7 R800** (`7-DOF • 800 mm reach • 7 kg payload`).
   - *(Tip: If your probe or imaging head exceeds 7 kg, you can switch in one click to the **KUKA LBR Med 14 R820**, rated for 14 kg.)*

![KUKA LBR Med 7 R800 selected under the Medical filter with 3D Voxels workspace shell and Base Mount controls](../assets/t2-kuka-lbr-med-7-voxels.png)

---

## Step 2: Test the Initial Low-Table Placement

1. Switch to **Task AI** and type:
   > *"Surgical ultrasound scan over a 36x30x18 cm volume at 48 cm distance and 24 cm height, top-down within 25 degrees, 3 kg probe"*
2. Click **Kinematic Report** to read the **Decision Brief** (or run the exact CLI command below):

```bash
pixi run cli optimize-config \
  --arm kuka-lbr-med-7 \
  --center 0.48,0,0.24 \
  --size 0.36,0.30,0.18 \
  --approach top-down \
  --max-tilt 25 \
  --payload 3.0 \
  --no-arm-compare \
  --brief
```

**Actual output:**
```text
[CONDITIONAL] Partially viable: KUKA LBR Med 7 R800 covers 70.4% — a mount adjustment can optimize it.
Why:    22% of target zone lies outside kinematic reach — consider moving base closer, elevating on a pedestal, or selecting a longer-reach arm.
Action: Move the target zone closer to ~55% of arm reach, relax the approach tilt cone, or elevate the robot base on a pedestal.
Checks: Task Coverage=70.4% (WARN) | Dexterity=90% (PASS) | Torque Safety=46% (PASS) | Obstacle Clearance=100% (PASS)
```

Notice two crucial facts right away:
- **Torque safety is great (`46%`)** and **dexterity is awesome (`90%`)** — the 7-DOF KUKA LBR Med 7 handles the 3 kg probe effortlessly.
- **Why did 22% fail reach?** Because the KUKA LBR Med 7's shoulder sits **34 cm above its base** (`lbr_A1 = 0.34 m`). Placing the patient scan volume low (`Z = 0.24 m`) forces the arm to reach down and forward simultaneously, cutting off the far bottom corners.

---

## Step 3: Align the Surgical Cart Height to the Shoulder Sweet Spot

In real operating rooms, medical robots sit on a height-adjustable mobile cart so the robot's shoulder aligns cleanly with the patient bed height.

Let's adjust the relative scan height from `Z = 0.24 m` to `Z = 0.35 m` (by lowering the robot cart by 11 cm relative to the bed) and slightly refine the scan box (`34 × 28 × 16 cm` at `X = 0.50 m`):

```bash
pixi run cli optimize-config \
  --arm kuka-lbr-med-7 \
  --center 0.50,0,0.35 \
  --size 0.34,0.28,0.16 \
  --approach top-down \
  --max-tilt 25 \
  --payload 3.0 \
  --no-arm-compare \
  --brief
```

**Actual output:**
```text
[GO] Ready to deploy: KUKA LBR Med 7 R800 covers 88.9% of your task cleanly.
Why:    All key constraints (reach, top-down ±25° approach, 3 kg static torque, and obstacle clearance) are satisfied with 97% dexterity.
Action: Proceed with current mount configuration — export the report or URDF to move into trajectory planning.
Checks: Task Coverage=88.9% (PASS) | Dexterity=97% (PASS) | Torque Safety=45.4% (PASS) | Obstacle Clearance=100% (PASS)
```

In a single height adjustment—without changing robots or compromising IEC 60601 certification—you went from **`70.4% (CONDITIONAL)`** to **`88.9% (GO)`** with **97% dexterity** and **45.4% peak static torque**!

> **Tip:** In the 3D Studio, switch to **Target Grid** and open the **Joint Jogger** to inspect all 7 joints (`lbr_A1` through `lbr_A7`) and verify clearance around the patient volume before exporting to ROS 2.

![Inspecting KUKA LBR Med 7 Target Grid probes and 7-DOF Joint Jogger in MagicReach](../assets/t3-urdf-upload-and-joints.png)

---

## Step 4: Launch Live in ROS 2 + RViz2 via Pixi

Now bring this exact medical arm and workspace into your ROS 2 graph (for MoveIt 2, Gazebo, or RViz2):

### 1. Build the ROS 2 package (once)
```bash
pixi run build-ros
```

### 2. Launch `robot_state_publisher` + `magicreach_workspace_node`
```bash
pixi run bash -c "source ros2_ws/install/setup.bash && \
  ros2 launch magicreach_ros magicreach.launch.py \
    arm_id:=kuka-lbr-med-7 \
    approach_mode:=top-down \
    payload_kg:=3.0"
```

### 3. (Optional) Open RViz2 with Preconfigured Markers & TF
```bash
pixi run -e desktop bash -c "source ros2_ws/install/setup.bash && \
  ros2 launch magicreach_ros magicreach.launch.py \
    arm_id:=kuka-lbr-med-7 \
    payload_kg:=3.0 \
    launch_rviz:=true"
```
RViz2 opens automatically displaying:
- The articulated **KUKA LBR Med 7** `RobotModel` & TF frames
- The translucent target scan volume, yellow approach arrow, and obstacle boxes on `/magicreach/workspace_markers`
- A floating 3D verdict banner directly above the scan zone

### 4. Export the URDF for MoveIt 2 or Gazebo
```bash
pixi run cli export-urdf --arm kuka-lbr-med-7 > kuka_lbr_med_7.urdf
```

**Next up:** Want to upload your own custom `.urdf` / `.zip` mesh archive or wire an autonomous AI agent into MagicReach? Continue to **[Tutorial 3: Custom URDFs, Headless CLI & AI Agents](./03-custom-urdf-and-ai-agents.md)**.
