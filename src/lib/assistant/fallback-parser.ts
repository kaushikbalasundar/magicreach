import type {
  ApproachMode,
  ObstacleBox,
  TaskConstraintSpec,
  Vec3,
} from "../kinematics/types";
import type { AssistantApiResponse, ClarifyingQuestion } from "./types";

function parseLengthMeters(val: number, unit: string): number {
  const u = unit.toLowerCase();
  if (u === "mm") return val / 1000;
  if (u === "cm") return val / 100;
  if (u === "in" || u === "inch" || u === "inches") return val * 0.0254;
  if (u === "ft" || u === "feet") return val * 0.3048;
  return val;
}

/**
 * Deterministic robotics-aware natural-language task parser & clarifying question generator.
 * Guarantees full functionality out of the box with zero external API keys, and serves as
 * a safe fallback when LLM calls fail or are offline.
 */
export function parseTaskDeterministic(
  message: string,
  currentTask: TaskConstraintSpec,
  robotInfo: { name: string; maxReachM: number; payloadKg: number; category: string },
  answeredFields: Set<string> = new Set()
): AssistantApiResponse {
  const text = message.toLowerCase();
  const next: TaskConstraintSpec = structuredClone(currentTask);
  const signals: string[] = [];
  const detectedFields = new Set<string>(answeredFields);

  // 1. Domain presets & task archetypes
  if (/\b(surg|medical|ultrasound|biopsy|needle|clinical|patient|endoscop)\b/.test(text)) {
    next.targetZone = {
      label: "Clinical Target Volume",
      shape: "box",
      center: [Math.min(0.48, robotInfo.maxReachM * 0.58), 0, 0.24],
      size: [0.36, 0.32, 0.22],
    };
    next.approach = { mode: "top-down", axis: [0, 0, -1], maxTiltDeg: 25 };
    next.minManipulability = 0.2;
    next.torqueSafetyFactor = 1.4;
    signals.push("Clinical precision preset (high manipulability, 1.4× safety factor)");
    detectedFields.add("dexterity");
  } else if (/\b(palletiz|box|carton|warehouse|case pack)\b/.test(text)) {
    next.targetZone = {
      label: "Palletizing Stack Zone",
      shape: "box",
      center: [Math.min(0.72, robotInfo.maxReachM * 0.62), 0, 0.28],
      size: [0.55, 0.55, 0.45],
    };
    next.approach = { mode: "top-down", axis: [0, 0, -1], maxTiltDeg: 20 };
    signals.push("Palletizing envelope (tall vertical stack, strict top-down)");
    detectedFields.add("dimensions");
    detectedFields.add("approach");
  } else if (/\b(shelf|rack|drawer|cnc|lathe|machine tend|oven|cabinet|cubby)\b/.test(text)) {
    next.targetZone = {
      label: "Shelf / Machine Bay",
      shape: "box",
      center: [Math.min(0.55, robotInfo.maxReachM * 0.62), 0, 0.38],
      size: [0.32, 0.46, 0.36],
    };
    next.approach = { mode: "horizontal-x", axis: [1, 0, 0], maxTiltDeg: 25 };
    signals.push("Horizontal shelf / machine-tending zone (+X insertion)");
    detectedFields.add("dimensions");
    detectedFields.add("approach");
  } else if (/\b(bin pick|deep bin|tote|crate|basket)\b/.test(text)) {
    next.targetZone = {
      label: "Deep Bin Interior",
      shape: "box",
      center: [Math.min(0.42, robotInfo.maxReachM * 0.55), 0, 0.14],
      size: [0.38, 0.28, 0.22],
    };
    next.approach = { mode: "top-down", axis: [0, 0, -1], maxTiltDeg: 20 };
    // Add bin front rim obstacle
    if (!next.obstacles.some((o) => o.id === "bin-rim")) {
      next.obstacles.push({
        id: "bin-rim",
        label: "Bin Front Rim Wall",
        kind: "fixture",
        center: [Math.min(0.42, robotInfo.maxReachM * 0.55) - 0.21, 0, 0.12],
        size: [0.03, 0.34, 0.24],
      });
    }
    signals.push("Bin-picking envelope with front rim clearance & strict top-down approach");
    detectedFields.add("obstacles");
    detectedFields.add("approach");
  } else if (/\b(pcb|solder|inspect|camera|microscop|dispens|glue|pipett|lab|3d print)\b/.test(text)) {
    next.targetZone = {
      label: "Precision Workplate",
      shape: "surface",
      center: [Math.min(0.34, robotInfo.maxReachM * 0.55), 0, 0.08],
      size: [0.3, 0.25, 0.06],
    };
    next.approach = { mode: "top-down", axis: [0, 0, -1], maxTiltDeg: 18 };
    next.minManipulability = 0.16;
    signals.push("Precision flat surface envelope (±18° vertical tool)");
    detectedFields.add("dimensions");
    detectedFields.add("approach");
  } else if (/\b(pick|place|sort|tray|conveyor|tabletop|kitchen|fold|manipulat)\b/.test(text)) {
    next.targetZone = {
      label: "Pick & Place Zone",
      shape: "box",
      center: [Math.min(0.42, robotInfo.maxReachM * 0.56), 0, 0.14],
      size: [
        Math.min(0.48, robotInfo.maxReachM * 0.55),
        Math.min(0.38, robotInfo.maxReachM * 0.45),
        0.16,
      ],
    };
    signals.push("Scaled tabletop pick-and-place zone to arm class");
  }

  // 2. Parse explicit 2D/3D dimensions like "60x40cm", "0.5m by 0.4m by 0.2m", "500 x 300 mm"
  const dim3 = text.match(
    /(\d+(?:\.\d+)?)\s*(mm|cm|m|in)?\s*(?:x|×|by)\s*(\d+(?:\.\d+)?)\s*(mm|cm|m|in)?(?:\s*(?:x|×|by)\s*(\d+(?:\.\d+)?)\s*(mm|cm|m|in)?)?/
  );
  if (dim3) {
    const unitFallback = dim3[6] || dim3[4] || dim3[2] || "cm";
    const dx = Math.max(0.08, Math.min(2.2, parseLengthMeters(Number(dim3[1]), dim3[2] || unitFallback)));
    const dy = Math.max(0.08, Math.min(2.2, parseLengthMeters(Number(dim3[3]), dim3[4] || unitFallback)));
    const dz = dim3[5]
      ? Math.max(0.04, Math.min(1.8, parseLengthMeters(Number(dim3[5]), dim3[6] || unitFallback)))
      : next.targetZone.size[2];
    next.targetZone.size = [
      Number(dx.toFixed(3)),
      Number(dy.toFixed(3)),
      Number(dz.toFixed(3)),
    ];
    signals.push(
      `Target dimensions: ${(dx * 100).toFixed(0)} × ${(dy * 100).toFixed(0)} × ${(dz * 100).toFixed(0)} cm`
    );
    detectedFields.add("dimensions");
  }

  // 3. Parse distance / height mentions: "at 50cm away", "distance 0.6m", "height 40cm"
  const distMatch = text.match(/(?:distance|away|reach|front|out|center(?:ed)?\s+at)\s*(?:of\s*)?(\d+(?:\.\d+)?)\s*(mm|cm|m|in)/);
  if (distMatch) {
    const d = Math.max(0.12, Math.min(1.8, parseLengthMeters(Number(distMatch[1]), distMatch[2])));
    next.targetZone.center[0] = Number(d.toFixed(3));
    signals.push(`Target distance X = ${d.toFixed(2)} m`);
    detectedFields.add("dimensions");
  }
  const heightMatch = text.match(/(?:height|elevation|elevated|above table|z\s*=)\s*(?:of\s*)?(\d+(?:\.\d+)?)\s*(mm|cm|m|in)/);
  if (heightMatch) {
    const z = Math.max(0.04, Math.min(1.5, parseLengthMeters(Number(heightMatch[1]), heightMatch[2])));
    next.targetZone.center[2] = Number(z.toFixed(3));
    signals.push(`Target height Z = ${z.toFixed(2)} m`);
    detectedFields.add("dimensions");
  }

  // 4. Parse payload: "2.5 kg", "500g", "3 lbs", "lightweight", "no payload"
  const kgMatch = text.match(/(\d+(?:\.\d+)?)\s*(kg|kilograms?|g|grams?|lb|lbs|pounds?)\b/);
  if (kgMatch) {
    let val = Number(kgMatch[1]);
    const unit = kgMatch[2];
    if (unit.startsWith("g")) val /= 1000;
    else if (unit.startsWith("lb") || unit.startsWith("pound")) val *= 0.453592;
    next.payloadKg = Number(Math.max(0, Math.min(50, val)).toFixed(2));
    signals.push(`Payload: ${next.payloadKg} kg`);
    detectedFields.add("payload");
  } else if (/\b(lightweight|light payload|sub-?0\.5|tiny|camera only|pen|laser)\b/.test(text)) {
    next.payloadKg = 0.35;
    signals.push("Payload: 0.35 kg (lightweight)");
    detectedFields.add("payload");
  } else if (/\b(heavy|dense|high payload)\b/.test(text)) {
    next.payloadKg = Math.max(4.0, Number((robotInfo.payloadKg * 0.75).toFixed(1)));
    signals.push(`Payload: ${next.payloadKg} kg (heavy)`);
    detectedFields.add("payload");
  }

  // 5. Parse approach orientation & tilt tolerance
  const approachMap: Array<{ re: RegExp; mode: ApproachMode; axis: Vec3; label: string }> = [
    { re: /\b(top[- ]?down|vertical|from above|downward|overhead pick|straight down)\b/, mode: "top-down", axis: [0, 0, -1], label: "Top-down vertical (-Z)" },
    { re: /\b(horizontal|side approach|front insertion|straight in|forward|lateral)\b/, mode: "horizontal-x", axis: [1, 0, 0], label: "Horizontal forward (+X)" },
    { re: /\b(sideways|from the side|y[- ]?axis)\b/, mode: "horizontal-y", axis: [0, 1, 0], label: "Lateral (+Y)" },
    { re: /\b(bottom[- ]?up|underneath|from below|upward)\b/, mode: "bottom-up", axis: [0, 0, 1], label: "Bottom-up (+Z)" },
    { re: /\b(any orientation|unconstrained|position only|no orientation|free angle)\b/, mode: "any", axis: [0, 0, -1], label: "Any orientation" },
  ];
  for (const item of approachMap) {
    if (item.re.test(text)) {
      next.approach.mode = item.mode;
      next.approach.axis = item.axis;
      signals.push(`Approach: ${item.label}`);
      detectedFields.add("approach");
      break;
    }
  }

  const degMatch = text.match(/(?:±|\+\/-|within|tilt|cone|angle|tolerance)\s*(\d+(?:\.\d+)?)\s*(?:°|deg|degrees?)/);
  if (degMatch) {
    next.approach.maxTiltDeg = Math.max(5, Math.min(180, Number(degMatch[1])));
    signals.push(`Max tilt tolerance: ±${next.approach.maxTiltDeg}°`);
    detectedFields.add("approach");
  } else if (/\b(strict|exact|precise|perpendicular|tight)\b/.test(text)) {
    next.approach.maxTiltDeg = 18;
    signals.push("Strict approach cone (±18°)");
    detectedFields.add("approach");
  } else if (/\b(flexible|relaxed|loose|generous)\b/.test(text)) {
    next.approach.maxTiltDeg = 45;
    signals.push("Flexible approach cone (±45°)");
    detectedFields.add("approach");
  }

  // 6. Obstacles: rear wall, side wall, ceiling/enclosure, open table, remove obstacles
  if (/\b(no obstacle|clear space|open air|remove obstacle)\b/.test(text)) {
    next.obstacles = [];
    signals.push("Cleared all scene obstacles");
    detectedFields.add("obstacles");
  } else if (/\b(open table|tabletop only|just a table|workbench only)\b/.test(text)) {
    next.obstacles = [
      {
        id: "worktable",
        label: "Workbench Surface",
        kind: "table",
        center: [0.25, 0, -0.025],
        size: [1.4, 1.2, 0.05],
      },
    ];
    signals.push("Scene: Open workbench surface");
    detectedFields.add("obstacles");
  }

  if (/\b(rear wall|back wall|wall behind|against a wall|bulkhead)\b/.test(text)) {
    if (!next.obstacles.some((o) => o.id === "rear-wall")) {
      next.obstacles.push({
        id: "rear-wall",
        label: "Rear Safety Wall",
        kind: "wall",
        center: [-0.28, 0, 0.5],
        size: [0.06, 1.4, 1.1],
      });
    }
    signals.push("Added rear wall keep-out (28 cm behind base)");
    detectedFields.add("obstacles");
  }

  if (/\b(side wall|partition|divider|guard|barrier|glass|screen)\b/.test(text)) {
    if (!next.obstacles.some((o) => o.id === "side-partition")) {
      next.obstacles.push({
        id: "side-partition",
        label: "Side Partition Guard",
        kind: "wall",
        center: [0.35, 0.34, 0.28],
        size: [0.65, 0.04, 0.56],
      });
    }
    signals.push("Added side partition keep-out (+Y = 0.34 m)");
    detectedFields.add("obstacles");
  }

  if (/\b(ceiling|low roof|enclosure|hood|fume hood|cage|overhead limit)\b/.test(text)) {
    if (!next.obstacles.some((o) => o.id === "overhead-hood")) {
      next.obstacles.push({
        id: "overhead-hood",
        label: "Overhead Enclosure / Hood",
        kind: "ceiling",
        center: [0.3, 0, 0.85],
        size: [1.2, 1.1, 0.05],
      });
    }
    signals.push("Added overhead enclosure limit (Z = 0.85 m)");
    detectedFields.add("obstacles");
  }

  // 7. Dexterity / manipulability preference
  if (/\b(high dexterity|avoid singularit|smooth|surgical|precision)\b/.test(text)) {
    next.minManipulability = 0.22;
    signals.push("Raised manipulability threshold (0.22) to avoid singularities");
    detectedFields.add("dexterity");
  } else if (/\b(max reach|maximize reach|edge reach|allow low manip)\b/.test(text)) {
    next.minManipulability = 0.05;
    signals.push("Relaxed manipulability threshold (0.05) to prioritize raw reach");
    detectedFields.add("dexterity");
  }

  // Update summary cleanly
  next.summary =
    message.trim().length > 14
      ? message.trim().slice(0, 140)
      : `${next.targetZone.label} (${(next.targetZone.size[0] * 100).toFixed(0)}×${(next.targetZone.size[1] * 100).toFixed(0)} cm, ${next.approach.mode}, ${next.payloadKg} kg)`;

  // 8. Generate smart clarifying questions for unspecified critical constraints!
  const questions: ClarifyingQuestion[] = [];

  if (!detectedFields.has("approach")) {
    questions.push({
      id: "q-approach",
      field: "approach",
      question: "What tool approach orientation does the task require?",
      options: [
        { label: "Top-down vertical (±20°)", answerText: "Use a strict top-down vertical approach within ±20 degrees.", badge: "Pick & Place" },
        { label: "Flexible top-down (±40°)", answerText: "Use a flexible top-down approach within ±40 degrees.", badge: "General" },
        { label: "Horizontal insertion (+X ±25°)", answerText: "Use a horizontal forward approach within ±25 degrees.", badge: "Shelf / CNC" },
        { label: "Any orientation (position only)", answerText: "Allow any orientation — position reachability only." },
      ],
    });
  }

  if (!detectedFields.has("payload")) {
    questions.push({
      id: "q-payload",
      field: "payload",
      question: "What is the combined gripper + object payload weight?",
      options: [
        { label: "0.35 kg (Light / Camera / Hobby)", answerText: "The total payload including gripper is 0.35 kg." },
        { label: "1.5 kg (Standard Gripper + Part)", answerText: "The total payload including gripper is 1.5 kg." },
        { label: "4.5 kg (Medium Industrial / Medical)", answerText: "The total payload including gripper is 4.5 kg." },
        { label: "9.0 kg (Heavy Payload)", answerText: "The total payload including gripper is 9 kg." },
      ],
    });
  }

  if (!detectedFields.has("obstacles")) {
    questions.push({
      id: "q-obstacles",
      field: "obstacles",
      question: "Are there surrounding walls, bin rims, or an overhead enclosure to stay clear of?",
      options: [
        { label: "Open workbench only", answerText: "Open tabletop workbench only with no surrounding walls." },
        { label: "Workbench + rear safety wall", answerText: "Include a rear wall behind the robot base." },
        { label: "Deep bin rim + side partition", answerText: "Add a bin rim wall and a side partition guard." },
        { label: "Fume hood / enclosure ceiling (85 cm)", answerText: "Add an overhead enclosure ceiling at 85 cm height." },
      ],
    });
  }

  if (questions.length < 2 && !detectedFields.has("dimensions")) {
    questions.push({
      id: "q-dimensions",
      field: "dimensions",
      question: "Roughly how large is the active task zone the end-effector must cover?",
      options: [
        { label: "Compact desktop (25 × 20 × 10 cm)", answerText: "Target zone is 25x20x10 cm at distance 30 cm." },
        { label: "Medium worktray (45 × 35 × 16 cm)", answerText: "Target zone is 45x35x16 cm at distance 45 cm." },
        { label: "Large workcell (70 × 55 × 30 cm)", answerText: "Target zone is 70x55x30 cm at distance 60 cm." },
      ],
    });
  }

  const trimmedQuestions = questions.slice(0, 3);

  const summaryBits =
    signals.length > 0
      ? `Updated constraints for **${robotInfo.name}**: ${signals.join("; ")}.`
      : `Configured workspace evaluation for **${robotInfo.name}** on "${next.targetZone.label}" (${(next.targetZone.size[0] * 100).toFixed(0)}×${(next.targetZone.size[1] * 100).toFixed(0)}×${(next.targetZone.size[2] * 100).toFixed(0)} cm, ${next.approach.mode}, ${next.payloadKg} kg).`;

  const followUpPrompt =
    trimmedQuestions.length > 0
      ? " Answer the clarifying questions below so I can tighten the useful workspace envelope and envision the highest-coverage mount & arm configurations:"
      : " All core task constraints are locked in — check the 3D useful workspace and the **Envision Configs** tab to compare optimal mounts and alternative arms!";

  return {
    reply: summaryBits + followUpPrompt,
    updatedTask: next,
    parsedSignals: signals,
    clarifyingQuestions: trimmedQuestions,
    shouldEnvisionConfigs: true,
    mode: "deterministic",
    provider: "MagicReach Robotics NLP Engine",
  };
}
