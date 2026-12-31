import type { RobotModel } from "../kinematics/types";
import { parseUrdf } from "../kinematics/urdf-parser";
import { buildParametricUrdf, type ParametricArmSpec } from "./urdf-builder";
import { OFFICIAL_URDFS } from "./real-urdfs";

const ARM_SPECS: ParametricArmSpec[] = [
  // ============================ INDUSTRIAL (5) ============================
  {
    id: "ur5e",
    name: "Universal Robots UR5e",
    manufacturer: "Universal Robots",
    category: "industrial",
    maxReachM: 0.85,
    payloadKg: 5.0,
    weightKg: 20.6,
    repeatabilityMm: 0.03,
    description:
      "Industry-standard 6-DOF collaborative arm with 850 mm reach and 5 kg payload for pick-and-place, tending, and assembly.",
    tags: ["Cobot", "6-DOF", "ROS2", "Pick & Place"],
    accentColor: "#38bdf8",
    baseColor: "#334155",
    baseRadius: 0.075,
    baseHeight: 0.09,
    joints: [
      { name: "shoulder_pan_joint", axis: [0, 0, 1], xyz: [0, 0, 0.1625], lowerDeg: -360, upperDeg: 360, effortNm: 150, velocityRad: 3.14, linkRadius: 0.056, linkMassKg: 3.7, linkColor: "#cbd5e1", jointCapColor: "#0284c7" },
      { name: "shoulder_lift_joint", axis: [0, 1, 0], xyz: [0, 0.138, 0], lowerDeg: -180, upperDeg: 180, effortNm: 150, velocityRad: 3.14, linkRadius: 0.048, linkMassKg: 8.3, linkColor: "#e2e8f0", jointCapColor: "#0284c7" },
      { name: "elbow_joint", axis: [0, 1, 0], xyz: [0, -0.131, 0.425], lowerDeg: -165, upperDeg: 165, effortNm: 150, velocityRad: 3.14, linkRadius: 0.042, linkMassKg: 2.3, linkColor: "#e2e8f0", jointCapColor: "#0284c7" },
      { name: "wrist_1_joint", axis: [0, 1, 0], xyz: [0, 0.127, 0.3922], lowerDeg: -360, upperDeg: 360, effortNm: 28, velocityRad: 3.14, linkRadius: 0.036, linkMassKg: 1.2, linkColor: "#cbd5e1", jointCapColor: "#0284c7" },
      { name: "wrist_2_joint", axis: [0, 0, 1], xyz: [0, 0, 0.0997], lowerDeg: -360, upperDeg: 360, effortNm: 28, velocityRad: 3.14, linkRadius: 0.034, linkMassKg: 1.2, linkColor: "#cbd5e1", jointCapColor: "#0284c7" },
      { name: "wrist_3_joint", axis: [0, 1, 0], xyz: [0, 0.0996, 0], lowerDeg: -360, upperDeg: 360, effortNm: 28, velocityRad: 3.14, linkRadius: 0.032, linkMassKg: 0.4, linkColor: "#94a3b8", jointCapColor: "#38bdf8" },
    ],
    flangeOffset: [0, 0, 0.06],
    flangeRadius: 0.034,
  },
  {
    id: "ur10e",
    name: "Universal Robots UR10e",
    manufacturer: "Universal Robots",
    category: "industrial",
    maxReachM: 1.3,
    payloadKg: 12.5,
    weightKg: 33.5,
    repeatabilityMm: 0.05,
    description:
      "Long-reach 6-DOF industrial cobot (1300 mm reach, 12.5 kg payload) built for palletizing, machine tending, and large workcells.",
    tags: ["Cobot", "Long Reach", "Palletizing", "6-DOF"],
    accentColor: "#0ea5e9",
    baseColor: "#1e293b",
    baseRadius: 0.095,
    baseHeight: 0.11,
    joints: [
      { name: "shoulder_pan_joint", axis: [0, 0, 1], xyz: [0, 0, 0.1807], lowerDeg: -360, upperDeg: 360, effortNm: 330, velocityRad: 2.09, linkRadius: 0.066, linkMassKg: 7.7, linkColor: "#cbd5e1", jointCapColor: "#0369a1" },
      { name: "shoulder_lift_joint", axis: [0, 1, 0], xyz: [0, 0.176, 0], lowerDeg: -180, upperDeg: 180, effortNm: 330, velocityRad: 2.09, linkRadius: 0.056, linkMassKg: 12.9, linkColor: "#e2e8f0", jointCapColor: "#0369a1" },
      { name: "elbow_joint", axis: [0, 1, 0], xyz: [0, -0.137, 0.6127], lowerDeg: -165, upperDeg: 165, effortNm: 150, velocityRad: 3.14, linkRadius: 0.048, linkMassKg: 3.9, linkColor: "#e2e8f0", jointCapColor: "#0369a1" },
      { name: "wrist_1_joint", axis: [0, 1, 0], xyz: [0, 0.135, 0.5715], lowerDeg: -360, upperDeg: 360, effortNm: 56, velocityRad: 3.14, linkRadius: 0.04, linkMassKg: 1.9, linkColor: "#cbd5e1", jointCapColor: "#0369a1" },
      { name: "wrist_2_joint", axis: [0, 0, 1], xyz: [0, 0, 0.1198], lowerDeg: -360, upperDeg: 360, effortNm: 56, velocityRad: 3.14, linkRadius: 0.038, linkMassKg: 1.9, linkColor: "#cbd5e1", jointCapColor: "#0369a1" },
      { name: "wrist_3_joint", axis: [0, 1, 0], xyz: [0, 0.1165, 0], lowerDeg: -360, upperDeg: 360, effortNm: 56, velocityRad: 3.14, linkRadius: 0.035, linkMassKg: 0.5, linkColor: "#94a3b8", jointCapColor: "#0ea5e9" },
    ],
    flangeOffset: [0, 0, 0.065],
    flangeRadius: 0.038,
  },
  {
    id: "franka-panda",
    name: "Franka Emika Panda",
    manufacturer: "Franka Robotics",
    category: "industrial",
    maxReachM: 0.855,
    payloadKg: 3.0,
    weightKg: 18.0,
    repeatabilityMm: 0.1,
    description:
      "7-DOF torque-controlled research & precision assembly manipulator with kinematic redundancy for obstacle avoidance.",
    tags: ["7-DOF", "Redundant", "Force Control", "Research"],
    accentColor: "#a855f7",
    baseColor: "#18181b",
    baseRadius: 0.082,
    baseHeight: 0.12,
    homeAnglesDeg: [0, -25, 0, -110, 0, 95, 45],
    joints: [
      { name: "panda_joint1", axis: [0, 0, 1], xyz: [0, 0, 0.333], lowerDeg: -166, upperDeg: 166, effortNm: 87, velocityRad: 2.17, linkRadius: 0.056, linkMassKg: 2.3, linkColor: "#f8fafc", jointCapColor: "#27272a" },
      { name: "panda_joint2", axis: [0, 1, 0], xyz: [0, 0, 0], lowerDeg: -101, upperDeg: 101, effortNm: 87, velocityRad: 2.17, linkRadius: 0.052, linkMassKg: 2.4, linkColor: "#f8fafc", jointCapColor: "#27272a" },
      { name: "panda_joint3", axis: [0, 0, 1], xyz: [0, 0, 0.316], lowerDeg: -166, upperDeg: 166, effortNm: 87, velocityRad: 2.17, linkRadius: 0.048, linkMassKg: 2.4, linkColor: "#f8fafc", jointCapColor: "#27272a" },
      { name: "panda_joint4", axis: [0, 1, 0], xyz: [0.0825, 0, 0], lowerDeg: -176, upperDeg: -4, effortNm: 87, velocityRad: 2.17, linkRadius: 0.045, linkMassKg: 2.4, linkColor: "#f8fafc", jointCapColor: "#27272a" },
      { name: "panda_joint5", axis: [0, 0, 1], xyz: [-0.0825, 0, 0.384], lowerDeg: -166, upperDeg: 166, effortNm: 12, velocityRad: 2.61, linkRadius: 0.04, linkMassKg: 1.7, linkColor: "#f8fafc", jointCapColor: "#27272a" },
      { name: "panda_joint6", axis: [0, 1, 0], xyz: [0, 0, 0], lowerDeg: -10, upperDeg: 215, effortNm: 12, velocityRad: 2.61, linkRadius: 0.036, linkMassKg: 1.5, linkColor: "#f8fafc", jointCapColor: "#27272a" },
      { name: "panda_joint7", axis: [0, 0, 1], xyz: [0.088, 0, 0.088], lowerDeg: -166, upperDeg: 166, effortNm: 12, velocityRad: 2.61, linkRadius: 0.032, linkMassKg: 0.7, linkColor: "#e2e8f0", jointCapColor: "#a855f7" },
    ],
    flangeOffset: [0, 0, 0.075],
    flangeRadius: 0.034,
  },
  {
    id: "abb-irb120",
    name: "ABB IRB 120",
    manufacturer: "ABB Robotics",
    category: "industrial",
    maxReachM: 0.58,
    payloadKg: 3.0,
    weightKg: 25.0,
    repeatabilityMm: 0.01,
    description:
      "Ultra-compact, agile 6-DOF industrial robot (580 mm reach, 0.01 mm repeatability) designed for high-speed electronics & small-parts assembly.",
    tags: ["Industrial", "High Speed", "6-DOF", "Compact"],
    accentColor: "#f97316",
    baseColor: "#27272a",
    baseRadius: 0.08,
    baseHeight: 0.12,
    joints: [
      { name: "joint_1", axis: [0, 0, 1], xyz: [0, 0, 0.29], lowerDeg: -165, upperDeg: 165, effortNm: 95, velocityRad: 4.36, linkRadius: 0.056, linkMassKg: 4.2, linkColor: "#ea580c", jointCapColor: "#27272a" },
      { name: "joint_2", axis: [0, 1, 0], xyz: [0, 0, 0], lowerDeg: -110, upperDeg: 110, effortNm: 95, velocityRad: 4.36, linkRadius: 0.048, linkMassKg: 4.8, linkColor: "#f97316", jointCapColor: "#27272a" },
      { name: "joint_3", axis: [0, 1, 0], xyz: [0, 0, 0.27], lowerDeg: -110, upperDeg: 70, effortNm: 65, velocityRad: 4.36, linkRadius: 0.042, linkMassKg: 3.1, linkColor: "#f97316", jointCapColor: "#27272a" },
      { name: "joint_4", axis: [1, 0, 0], xyz: [0.134, 0, 0.07], lowerDeg: -160, upperDeg: 160, effortNm: 25, velocityRad: 5.58, linkRadius: 0.035, linkMassKg: 1.8, linkColor: "#ea580c", jointCapColor: "#27272a" },
      { name: "joint_5", axis: [0, 1, 0], xyz: [0.168, 0, 0], lowerDeg: -120, upperDeg: 120, effortNm: 20, velocityRad: 5.58, linkRadius: 0.03, linkMassKg: 1.0, linkColor: "#27272a", jointCapColor: "#f97316" },
      { name: "joint_6", axis: [1, 0, 0], xyz: [0.072, 0, 0], lowerDeg: -400, upperDeg: 400, effortNm: 15, velocityRad: 7.33, linkRadius: 0.026, linkMassKg: 0.4, linkColor: "#52525b", jointCapColor: "#f97316" },
    ],
    flangeOffset: [0.04, 0, 0],
    flangeRadius: 0.028,
  },
  {
    id: "fanuc-lrmate-200id",
    name: "FANUC LR Mate 200iD",
    manufacturer: "FANUC",
    category: "industrial",
    maxReachM: 0.717,
    payloadKg: 7.0,
    weightKg: 25.0,
    repeatabilityMm: 0.01,
    description:
      "Rugged 6-DOF tabletop industrial arm with 717 mm reach and 7 kg payload, trusted across CNC tending, dispensing, and testing.",
    tags: ["Industrial", "7 kg Payload", "High Speed", "6-DOF"],
    accentColor: "#eab308",
    baseColor: "#18181b",
    baseRadius: 0.088,
    baseHeight: 0.13,
    joints: [
      { name: "joint_1", axis: [0, 0, 1], xyz: [0, 0, 0.33], lowerDeg: -170, upperDeg: 170, effortNm: 160, velocityRad: 7.85, linkRadius: 0.06, linkMassKg: 5.0, linkColor: "#facc15", jointCapColor: "#18181b" },
      { name: "joint_2", axis: [0, 1, 0], xyz: [0.05, 0, 0], lowerDeg: -100, upperDeg: 145, effortNm: 160, velocityRad: 6.63, linkRadius: 0.052, linkMassKg: 6.2, linkColor: "#facc15", jointCapColor: "#18181b" },
      { name: "joint_3", axis: [0, 1, 0], xyz: [0, 0, 0.33], lowerDeg: -140, upperDeg: 205, effortNm: 100, velocityRad: 9.07, linkRadius: 0.044, linkMassKg: 3.6, linkColor: "#eab308", jointCapColor: "#18181b" },
      { name: "joint_4", axis: [1, 0, 0], xyz: [0.165, 0, 0.035], lowerDeg: -190, upperDeg: 190, effortNm: 38, velocityRad: 9.6, linkRadius: 0.036, linkMassKg: 2.0, linkColor: "#facc15", jointCapColor: "#18181b" },
      { name: "joint_5", axis: [0, 1, 0], xyz: [0.17, 0, 0], lowerDeg: -125, upperDeg: 125, effortNm: 32, velocityRad: 9.51, linkRadius: 0.032, linkMassKg: 1.1, linkColor: "#27272a", jointCapColor: "#facc15" },
      { name: "joint_6", axis: [1, 0, 0], xyz: [0.08, 0, 0], lowerDeg: -360, upperDeg: 360, effortNm: 22, velocityRad: 17.45, linkRadius: 0.028, linkMassKg: 0.5, linkColor: "#3f3f46", jointCapColor: "#eab308" },
    ],
    flangeOffset: [0.045, 0, 0],
    flangeRadius: 0.03,
  },

  // ============================ MEDICAL (2) ============================
  {
    id: "kuka-lbr-med-7",
    name: "KUKA LBR Med 7 R800",
    manufacturer: "KUKA Medical Robotics",
    category: "medical",
    maxReachM: 0.8,
    payloadKg: 7.0,
    weightKg: 25.5,
    repeatabilityMm: 0.1,
    description:
      "IEC 60601-1 certified 7-DOF surgical & medical collaborative arm (800 mm reach, 7 kg payload) with integrated joint torque sensors and sterile-ready housing.",
    tags: ["Medical", "IEC 60601", "7-DOF", "Surgical", "Torque Sensing"],
    accentColor: "#14b8a6",
    baseColor: "#f1f5f9",
    baseRadius: 0.095,
    baseHeight: 0.14,
    homeAnglesDeg: [0, 26, 0, -78, 0, 76, 0],
    joints: [
      { name: "lbr_A1", axis: [0, 0, 1], xyz: [0, 0, 0.34], lowerDeg: -170, upperDeg: 170, effortNm: 176, velocityRad: 1.71, linkRadius: 0.068, linkMassKg: 4.0, linkColor: "#f8fafc", jointCapColor: "#f97316" },
      { name: "lbr_A2", axis: [0, 1, 0], xyz: [0, 0, 0], lowerDeg: -120, upperDeg: 120, effortNm: 176, velocityRad: 1.71, linkRadius: 0.062, linkMassKg: 4.1, linkColor: "#f8fafc", jointCapColor: "#f97316" },
      { name: "lbr_A3", axis: [0, 0, 1], xyz: [0, 0, 0.4], lowerDeg: -170, upperDeg: 170, effortNm: 110, velocityRad: 1.75, linkRadius: 0.056, linkMassKg: 3.2, linkColor: "#f8fafc", jointCapColor: "#f97316" },
      { name: "lbr_A4", axis: [0, 1, 0], xyz: [0, 0, 0], lowerDeg: -120, upperDeg: 120, effortNm: 110, velocityRad: 2.27, linkRadius: 0.052, linkMassKg: 2.9, linkColor: "#f8fafc", jointCapColor: "#f97316" },
      { name: "lbr_A5", axis: [0, 0, 1], xyz: [0, 0, 0.4], lowerDeg: -170, upperDeg: 170, effortNm: 110, velocityRad: 2.44, linkRadius: 0.044, linkMassKg: 2.1, linkColor: "#f8fafc", jointCapColor: "#f97316" },
      { name: "lbr_A6", axis: [0, 1, 0], xyz: [0, 0, 0], lowerDeg: -120, upperDeg: 120, effortNm: 40, velocityRad: 3.14, linkRadius: 0.04, linkMassKg: 1.6, linkColor: "#f8fafc", jointCapColor: "#f97316" },
      { name: "lbr_A7", axis: [0, 0, 1], xyz: [0, 0, 0.126], lowerDeg: -175, upperDeg: 175, effortNm: 40, velocityRad: 3.14, linkRadius: 0.036, linkMassKg: 0.8, linkColor: "#e2e8f0", jointCapColor: "#14b8a6" },
    ],
    flangeOffset: [0, 0, 0.06],
    flangeRadius: 0.035,
  },
  {
    id: "kuka-lbr-med-14",
    name: "KUKA LBR Med 14 R820",
    manufacturer: "KUKA Medical Robotics",
    category: "medical",
    maxReachM: 0.82,
    payloadKg: 14.0,
    weightKg: 32.3,
    repeatabilityMm: 0.15,
    description:
      "Heavy-duty 7-DOF certified medical manipulator (820 mm reach, 14 kg payload) for ultrasound, orthopedic navigation, and imaging gantry positioning.",
    tags: ["Medical", "14 kg Payload", "7-DOF", "Orthopedic", "Imaging"],
    accentColor: "#06b6d4",
    baseColor: "#f1f5f9",
    baseRadius: 0.105,
    baseHeight: 0.15,
    homeAnglesDeg: [0, 26, 0, -78, 0, 76, 0],
    joints: [
      { name: "lbr14_A1", axis: [0, 0, 1], xyz: [0, 0, 0.36], lowerDeg: -170, upperDeg: 170, effortNm: 320, velocityRad: 1.48, linkRadius: 0.074, linkMassKg: 5.5, linkColor: "#f8fafc", jointCapColor: "#f97316" },
      { name: "lbr14_A2", axis: [0, 1, 0], xyz: [0, 0, 0], lowerDeg: -120, upperDeg: 120, effortNm: 320, velocityRad: 1.48, linkRadius: 0.068, linkMassKg: 5.6, linkColor: "#f8fafc", jointCapColor: "#f97316" },
      { name: "lbr14_A3", axis: [0, 0, 1], xyz: [0, 0, 0.42], lowerDeg: -170, upperDeg: 170, effortNm: 176, velocityRad: 1.75, linkRadius: 0.06, linkMassKg: 4.3, linkColor: "#f8fafc", jointCapColor: "#f97316" },
      { name: "lbr14_A4", axis: [0, 1, 0], xyz: [0, 0, 0], lowerDeg: -120, upperDeg: 120, effortNm: 176, velocityRad: 1.31, linkRadius: 0.055, linkMassKg: 3.9, linkColor: "#f8fafc", jointCapColor: "#f97316" },
      { name: "lbr14_A5", axis: [0, 0, 1], xyz: [0, 0, 0.4], lowerDeg: -170, upperDeg: 170, effortNm: 110, velocityRad: 2.27, linkRadius: 0.048, linkMassKg: 2.7, linkColor: "#f8fafc", jointCapColor: "#f97316" },
      { name: "lbr14_A6", axis: [0, 1, 0], xyz: [0, 0, 0], lowerDeg: -120, upperDeg: 120, effortNm: 40, velocityRad: 2.36, linkRadius: 0.042, linkMassKg: 2.0, linkColor: "#f8fafc", jointCapColor: "#f97316" },
      { name: "lbr14_A7", axis: [0, 0, 1], xyz: [0, 0, 0.126], lowerDeg: -175, upperDeg: 175, effortNm: 40, velocityRad: 2.36, linkRadius: 0.038, linkMassKg: 1.0, linkColor: "#e2e8f0", jointCapColor: "#06b6d4" },
    ],
    flangeOffset: [0, 0, 0.065],
    flangeRadius: 0.038,
  },

  // ============================ HOBBYIST & EMBODIED AI (5) ============================
  {
    id: "seeed-rebot-b601",
    name: "Seeed reBot Arm B601",
    manufacturer: "Seeed Studio",
    category: "hobbyist",
    maxReachM: 0.62,
    payloadKg: 2.0,
    weightKg: 4.5,
    repeatabilityMm: 0.3,
    description:
      "Open-source 6-DOF Embodied-AI arm (reBot B601-DM / B601-RS) with quasidirect-drive actuators, built for LeRobot imitation learning, teleop, and desktop manipulation.",
    tags: ["Open Source", "Embodied AI", "LeRobot", "6-DOF", "reBot"],
    accentColor: "#10b981",
    baseColor: "#1e293b",
    baseRadius: 0.062,
    baseHeight: 0.075,
    joints: [
      { name: "rebot_joint1", axis: [0, 0, 1], xyz: [0, 0, 0.125], lowerDeg: -170, upperDeg: 170, effortNm: 28, velocityRad: 3.2, linkRadius: 0.038, linkMassKg: 0.9, linkColor: "#334155", jointCapColor: "#10b981" },
      { name: "rebot_joint2", axis: [0, 1, 0], xyz: [0, 0, 0], lowerDeg: -115, upperDeg: 115, effortNm: 36, velocityRad: 3.2, linkRadius: 0.032, linkMassKg: 1.1, linkColor: "#475569", jointCapColor: "#10b981" },
      { name: "rebot_joint3", axis: [0, 1, 0], xyz: [0, 0, 0.275], lowerDeg: -155, upperDeg: 145, effortNm: 24, velocityRad: 3.5, linkRadius: 0.028, linkMassKg: 0.85, linkColor: "#475569", jointCapColor: "#10b981" },
      { name: "rebot_joint4", axis: [1, 0, 0], xyz: [0.125, 0, 0.035], lowerDeg: -175, upperDeg: 175, effortNm: 12, velocityRad: 4.0, linkRadius: 0.024, linkMassKg: 0.5, linkColor: "#334155", jointCapColor: "#34d399" },
      { name: "rebot_joint5", axis: [0, 1, 0], xyz: [0.13, 0, 0], lowerDeg: -120, upperDeg: 120, effortNm: 10, velocityRad: 4.0, linkRadius: 0.022, linkMassKg: 0.35, linkColor: "#1e293b", jointCapColor: "#34d399" },
      { name: "rebot_joint6", axis: [1, 0, 0], xyz: [0.068, 0, 0], lowerDeg: -180, upperDeg: 180, effortNm: 8, velocityRad: 4.5, linkRadius: 0.02, linkMassKg: 0.25, linkColor: "#334155", jointCapColor: "#10b981" },
    ],
    flangeOffset: [0.045, 0, 0],
    flangeRadius: 0.022,
  },
  {
    id: "lerobot-so101",
    name: "LeRobot SO-101",
    manufacturer: "Hugging Face / TheRobotStudio",
    category: "hobbyist",
    maxReachM: 0.39,
    payloadKg: 0.5,
    weightKg: 1.3,
    repeatabilityMm: 1.0,
    description:
      "Ultra-accessible 5-DOF (+gripper) 3D-printed Feetech servo arm powering the Hugging Face LeRobot ecosystem for low-cost desktop VLA policies.",
    tags: ["LeRobot", "3D Printed", "5-DOF", "Low Cost", "Desktop"],
    accentColor: "#f59e0b",
    baseColor: "#292524",
    baseRadius: 0.048,
    baseHeight: 0.055,
    joints: [
      { name: "shoulder_pan", axis: [0, 0, 1], xyz: [0, 0, 0.065], lowerDeg: -120, upperDeg: 120, effortNm: 4.5, velocityRad: 3.5, linkRadius: 0.024, linkMassKg: 0.25, linkColor: "#f59e0b", jointCapColor: "#292524" },
      { name: "shoulder_lift", axis: [0, 1, 0], xyz: [0.03, 0, 0.045], lowerDeg: -100, upperDeg: 100, effortNm: 5.5, velocityRad: 3.5, linkRadius: 0.02, linkMassKg: 0.28, linkColor: "#fbbf24", jointCapColor: "#292524" },
      { name: "elbow_flex", axis: [0, 1, 0], xyz: [0, 0, 0.145], lowerDeg: -135, upperDeg: 120, effortNm: 4.0, velocityRad: 3.5, linkRadius: 0.018, linkMassKg: 0.22, linkColor: "#f59e0b", jointCapColor: "#292524" },
      { name: "wrist_flex", axis: [0, 1, 0], xyz: [0.135, 0, 0], lowerDeg: -110, upperDeg: 110, effortNm: 3.0, velocityRad: 4.0, linkRadius: 0.016, linkMassKg: 0.16, linkColor: "#d97706", jointCapColor: "#292524" },
      { name: "wrist_roll", axis: [1, 0, 0], xyz: [0.06, 0, 0], lowerDeg: -170, upperDeg: 170, effortNm: 2.5, velocityRad: 4.5, linkRadius: 0.015, linkMassKg: 0.12, linkColor: "#44403c", jointCapColor: "#f59e0b" },
    ],
    flangeOffset: [0.045, 0, 0],
    flangeRadius: 0.016,
  },
  {
    id: "widowx-250-6dof",
    name: "Interbotix WidowX 250 6DOF",
    manufacturer: "Trossen Robotics",
    category: "hobbyist",
    maxReachM: 0.65,
    payloadKg: 0.25,
    weightKg: 3.2,
    repeatabilityMm: 1.0,
    description:
      "6-DOF Dynamixel X-series arm (650 mm reach) famously used in ALOHA and BridgeData bimanual robot learning datasets.",
    tags: ["ALOHA", "Dynamixel", "6-DOF", "Research", "Bimanual"],
    accentColor: "#6366f1",
    baseColor: "#0f172a",
    baseRadius: 0.065,
    baseHeight: 0.072,
    joints: [
      { name: "waist", axis: [0, 0, 1], xyz: [0, 0, 0.11], lowerDeg: -180, upperDeg: 180, effortNm: 10, velocityRad: 3.0, linkRadius: 0.028, linkMassKg: 0.65, linkColor: "#1e293b", jointCapColor: "#6366f1" },
      { name: "shoulder", axis: [0, 1, 0], xyz: [0, 0, 0], lowerDeg: -108, upperDeg: 114, effortNm: 14, velocityRad: 3.0, linkRadius: 0.024, linkMassKg: 0.72, linkColor: "#334155", jointCapColor: "#6366f1" },
      { name: "elbow", axis: [0, 1, 0], xyz: [0.05, 0, 0.25], lowerDeg: -123, upperDeg: 92, effortNm: 10, velocityRad: 3.0, linkRadius: 0.022, linkMassKg: 0.55, linkColor: "#334155", jointCapColor: "#6366f1" },
      { name: "forearm_roll", axis: [1, 0, 0], xyz: [0.125, 0, 0], lowerDeg: -180, upperDeg: 180, effortNm: 5, velocityRad: 3.5, linkRadius: 0.02, linkMassKg: 0.38, linkColor: "#1e293b", jointCapColor: "#818cf8" },
      { name: "wrist_angle", axis: [0, 1, 0], xyz: [0.125, 0, 0], lowerDeg: -100, upperDeg: 123, effortNm: 5, velocityRad: 3.5, linkRadius: 0.018, linkMassKg: 0.28, linkColor: "#1e293b", jointCapColor: "#818cf8" },
      { name: "wrist_rotate", axis: [1, 0, 0], xyz: [0.065, 0, 0], lowerDeg: -180, upperDeg: 180, effortNm: 4, velocityRad: 4.0, linkRadius: 0.016, linkMassKg: 0.18, linkColor: "#334155", jointCapColor: "#6366f1" },
    ],
    flangeOffset: [0.05, 0, 0],
    flangeRadius: 0.018,
  },
  {
    id: "ufactory-xarm6",
    name: "uFactory xArm 6",
    manufacturer: "uFactory",
    category: "hobbyist",
    maxReachM: 0.7,
    payloadKg: 5.0,
    weightKg: 12.2,
    repeatabilityMm: 0.1,
    description:
      "Bridges prosumer and industrial automation: sleek carbon-aluminum 6-DOF arm with 700 mm reach, 5 kg payload, and harmonic drives.",
    tags: ["Prosumer", "Lab Cobot", "6-DOF", "5 kg Payload"],
    accentColor: "#ec4899",
    baseColor: "#334155",
    baseRadius: 0.068,
    baseHeight: 0.09,
    joints: [
      { name: "joint1", axis: [0, 0, 1], xyz: [0, 0, 0.267], lowerDeg: -360, upperDeg: 360, effortNm: 50, velocityRad: 3.14, linkRadius: 0.044, linkMassKg: 2.1, linkColor: "#f8fafc", jointCapColor: "#475569" },
      { name: "joint2", axis: [0, 1, 0], xyz: [0, 0, 0], lowerDeg: -118, upperDeg: 120, effortNm: 50, velocityRad: 3.14, linkRadius: 0.04, linkMassKg: 2.4, linkColor: "#f8fafc", jointCapColor: "#ec4899" },
      { name: "joint3", axis: [0, 1, 0], xyz: [0.0535, 0, 0.2845], lowerDeg: -225, upperDeg: 11, effortNm: 32, velocityRad: 3.14, linkRadius: 0.036, linkMassKg: 1.8, linkColor: "#f8fafc", jointCapColor: "#475569" },
      { name: "joint4", axis: [0, 0, 1], xyz: [0.0775, 0, 0.3425], lowerDeg: -360, upperDeg: 360, effortNm: 32, velocityRad: 3.14, linkRadius: 0.032, linkMassKg: 1.3, linkColor: "#f1f5f9", jointCapColor: "#ec4899" },
      { name: "joint5", axis: [0, 1, 0], xyz: [0, 0, 0], lowerDeg: -97, upperDeg: 180, effortNm: 32, velocityRad: 3.14, linkRadius: 0.028, linkMassKg: 0.9, linkColor: "#f1f5f9", jointCapColor: "#475569" },
      { name: "joint6", axis: [0, 0, 1], xyz: [0.076, 0, 0.097], lowerDeg: -360, upperDeg: 360, effortNm: 20, velocityRad: 3.14, linkRadius: 0.026, linkMassKg: 0.4, linkColor: "#cbd5e1", jointCapColor: "#ec4899" },
    ],
    flangeOffset: [0, 0, 0.05],
    flangeRadius: 0.028,
  },
  {
    id: "openmanipulator-x",
    name: "ROBOTIS OpenManipulator-X",
    manufacturer: "ROBOTIS",
    category: "hobbyist",
    maxReachM: 0.38,
    payloadKg: 0.5,
    weightKg: 0.7,
    repeatabilityMm: 1.0,
    description:
      "Compact 4-DOF ROS2 educational & prototyping manipulator powered by Dynamixel XM430 servos — ideal for learning kinematics and constrained-DOF reachability.",
    tags: ["STEM", "ROS2", "4-DOF", "Dynamixel", "Compact"],
    accentColor: "#ef4444",
    baseColor: "#1f2937",
    baseRadius: 0.045,
    baseHeight: 0.042,
    joints: [
      { name: "joint1", axis: [0, 0, 1], xyz: [0, 0, 0.077], lowerDeg: -162, upperDeg: 162, effortNm: 4.1, velocityRad: 4.8, linkRadius: 0.02, linkMassKg: 0.16, linkColor: "#6b7280", jointCapColor: "#ef4444" },
      { name: "joint2", axis: [0, 1, 0], xyz: [0, 0, 0], lowerDeg: -102, upperDeg: 90, effortNm: 4.1, velocityRad: 4.8, linkRadius: 0.018, linkMassKg: 0.18, linkColor: "#9ca3af", jointCapColor: "#ef4444" },
      { name: "joint3", axis: [0, 1, 0], xyz: [0.024, 0, 0.128], lowerDeg: -87, upperDeg: 80, effortNm: 4.1, velocityRad: 4.8, linkRadius: 0.017, linkMassKg: 0.15, linkColor: "#9ca3af", jointCapColor: "#ef4444" },
      { name: "joint4", axis: [0, 1, 0], xyz: [0.124, 0, 0], lowerDeg: -103, upperDeg: 114, effortNm: 4.1, velocityRad: 4.8, linkRadius: 0.015, linkMassKg: 0.12, linkColor: "#6b7280", jointCapColor: "#ef4444" },
    ],
    flangeOffset: [0.126, 0, 0],
    flangeRadius: 0.016,
  },
];

let cachedLibrary: RobotModel[] | null = null;

/**
 * Returns all 12 curated robot arm models (parsed through the exact same URDF engine as uploads).
 */
export function getRobotCatalog(): RobotModel[] {
  if (cachedLibrary) return cachedLibrary;
  cachedLibrary = ARM_SPECS.map((spec) => {
    const urdfXml = OFFICIAL_URDFS[spec.id] ?? buildParametricUrdf(spec);
    const deg = Math.PI / 180;
    // Sensible non-singular articulated home poses for official URDFs
    const defaultHomesDeg: Record<string, number[]> = {
      ur5e: [180, -75, 95, -110, -90, 0],
      ur10e: [180, -75, 95, -110, -90, 0],
      "franka-panda": [0, -25, 0, -115, 0, 95, 45],
      "kuka-lbr-med-7": [0, 26, 0, -78, 0, 76, 0],
      "kuka-lbr-med-14": [0, 26, 0, -78, 0, 76, 0],
      "abb-irb120": [0, 15, -25, 0, 40, 0],
      "fanuc-lrmate-200id": [0, 15, -25, 0, -50, 0],
      "ufactory-xarm6": [0, -25, -55, 0, 80, 0],
      "seeed-rebot-b601": [0, -105, -80, 0, 30, 0],
    };
    const homeDeg = defaultHomesDeg[spec.id] ?? spec.homeAnglesDeg;
    const model = parseUrdf(urdfXml, {
      id: spec.id,
      name: spec.name,
      manufacturer: spec.manufacturer,
      category: spec.category,
      payloadKg: spec.payloadKg,
      weightKg: spec.weightKg,
      repeatabilityMm: spec.repeatabilityMm,
      description: spec.description,
      tags: spec.tags,
      accentColor: spec.accentColor,
      homeAngles: homeDeg?.map((a) => Number((a * deg).toFixed(4))),
    });
    // Ensure homeAngles strictly sit inside each official URDF's joint limits
    const clampedHome = model.activeJoints.map((j, i) => {
      const q = model.homeAngles[i] ?? 0;
      if (j.type === "continuous") return q;
      return Math.max(j.limit.lower, Math.min(j.limit.upper, q));
    });
    // Use datasheet maxReachM as canonical spec while preserving exact URDF geometry
    return { ...model, homeAngles: clampedHome, maxReachM: spec.maxReachM };
  });
  return cachedLibrary;
}

export function getRobotById(id: string): RobotModel | undefined {
  return getRobotCatalog().find((r) => r.id === id);
}
