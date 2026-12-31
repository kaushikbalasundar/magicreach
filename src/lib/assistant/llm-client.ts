import type { TaskConstraintSpec } from "../kinematics/types";
import type { AssistantApiRequest, AssistantApiResponse, ClarifyingQuestion } from "./types";
import { parseTaskDeterministic } from "./fallback-parser";

const SYSTEM_PROMPT = `You are MagicReach AI, an expert robotics kinematics and workcell engineer.
Your job is to translate a user's natural-language robotic manipulation task into structured workspace constraints (world Z-up meters, ROS convention) AND ask 1–3 concise, high-value clarifying questions about missing or ambiguous task requirements (approach angle, payload, obstacle clearance, target volume dimensions, or dexterity/singularity margin).

Return ONLY valid JSON matching this exact schema (no markdown fences):
{
  "reply": "Concise 1-2 sentence robotics engineering summary of what you updated and why.",
  "parsedSignals": ["Short bullet 1", "Short bullet 2"],
  "taskPatch": {
    "summary": "string",
    "targetZone": { "label": "string", "shape": "box|surface|cylinder", "center": [x, y, z], "size": [dx, dy, dz] },
    "approach": { "mode": "any|top-down|horizontal-x|horizontal-y|bottom-up|custom", "axis": [ax, ay, az], "maxTiltDeg": 30 },
    "obstacles": [{ "id": "string", "label": "string", "kind": "table|wall|ceiling|fixture|keepout", "center": [x, y, z], "size": [dx, dy, dz] }],
    "payloadKg": 1.2,
    "minManipulability": 0.12,
    "torqueSafetyFactor": 1.15
  },
  "clarifyingQuestions": [
    {
      "id": "q-1",
      "field": "approach|payload|obstacles|dimensions|dexterity|mounting",
      "question": "Short direct clarifying question?",
      "options": [
        { "label": "Short choice label", "answerText": "Natural language sentence applying this choice", "badge": "Optional tag" }
      ]
    }
  ]
}
Only include fields in taskPatch that should change or be refined. Keep coordinates realistic for the active robot's reach (in meters, Z-up, base defaults near [0,0,0]).`;

function extractJsonObject(raw: string): Record<string, unknown> | null {
  const cleaned = raw.replace(/```json\s*/gi, "").replace(/```\s*/g, "").trim();
  const start = cleaned.indexOf("{");
  const end = cleaned.lastIndexOf("}");
  if (start === -1 || end <= start) return null;
  try {
    return JSON.parse(cleaned.slice(start, end + 1)) as Record<string, unknown>;
  } catch {
    return null;
  }
}

function mergeTaskPatch(
  base: TaskConstraintSpec,
  patch: Record<string, unknown> | undefined
): TaskConstraintSpec {
  const out = structuredClone(base);
  if (!patch) return out;
  if (typeof patch.summary === "string" && patch.summary.trim()) {
    out.summary = patch.summary.trim();
  }
  if (typeof patch.payloadKg === "number" && Number.isFinite(patch.payloadKg)) {
    out.payloadKg = Math.max(0, Math.min(60, patch.payloadKg));
  }
  if (typeof patch.minManipulability === "number" && Number.isFinite(patch.minManipulability)) {
    out.minManipulability = Math.max(0, Math.min(0.6, patch.minManipulability));
  }
  if (typeof patch.torqueSafetyFactor === "number" && Number.isFinite(patch.torqueSafetyFactor)) {
    out.torqueSafetyFactor = Math.max(0.8, Math.min(3.0, patch.torqueSafetyFactor));
  }
  if (patch.targetZone && typeof patch.targetZone === "object") {
    const tz = patch.targetZone as Record<string, unknown>;
    if (typeof tz.label === "string") out.targetZone.label = tz.label;
    if (tz.shape === "box" || tz.shape === "surface" || tz.shape === "cylinder") {
      out.targetZone.shape = tz.shape;
    }
    if (Array.isArray(tz.center) && tz.center.length === 3 && tz.center.every((n) => typeof n === "number")) {
      out.targetZone.center = tz.center as [number, number, number];
    }
    if (Array.isArray(tz.size) && tz.size.length === 3 && tz.size.every((n) => typeof n === "number")) {
      out.targetZone.size = tz.size.map((v) => Math.max(0.03, Math.min(2.5, v))) as [number, number, number];
    }
  }
  if (patch.approach && typeof patch.approach === "object") {
    const ap = patch.approach as Record<string, unknown>;
    if (
      ap.mode === "any" ||
      ap.mode === "top-down" ||
      ap.mode === "horizontal-x" ||
      ap.mode === "horizontal-neg-x" ||
      ap.mode === "horizontal-y" ||
      ap.mode === "horizontal-neg-y" ||
      ap.mode === "bottom-up" ||
      ap.mode === "custom"
    ) {
      out.approach.mode = ap.mode;
    }
    if (Array.isArray(ap.axis) && ap.axis.length === 3 && ap.axis.every((n) => typeof n === "number")) {
      out.approach.axis = ap.axis as [number, number, number];
    }
    if (typeof ap.maxTiltDeg === "number" && Number.isFinite(ap.maxTiltDeg)) {
      out.approach.maxTiltDeg = Math.max(5, Math.min(180, ap.maxTiltDeg));
    }
  }
  if (Array.isArray(patch.obstacles)) {
    const valid = patch.obstacles.filter(
      (o): o is TaskConstraintSpec["obstacles"][number] =>
        Boolean(o) &&
        typeof o === "object" &&
        Array.isArray((o as Record<string, unknown>).center) &&
        Array.isArray((o as Record<string, unknown>).size)
    );
    if (valid.length > 0 || patch.obstacles.length === 0) {
      out.obstacles = valid.map((o, idx) => ({
        id: o.id || `obs-${idx}`,
        label: o.label || `Obstacle ${idx + 1}`,
        kind: o.kind || "keepout",
        center: o.center,
        size: o.size,
      }));
    }
  }
  return out;
}

async function callGemini(apiKey: string, model: string, userPrompt: string): Promise<string> {
  const url = `https://generativelanguage.googleapis.com/v1beta/models/${encodeURIComponent(model)}:generateContent?key=${encodeURIComponent(apiKey)}`;
  const res = await fetch(url, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({
      systemInstruction: { parts: [{ text: SYSTEM_PROMPT }] },
      contents: [{ role: "user", parts: [{ text: userPrompt }] }],
      generationConfig: {
        temperature: 0.2,
        responseMimeType: "application/json",
      },
    }),
  });
  if (!res.ok) throw new Error(`Gemini HTTP ${res.status}`);
  const data = (await res.json()) as {
    candidates?: Array<{ content?: { parts?: Array<{ text?: string }> } }>;
  };
  return data.candidates?.[0]?.content?.parts?.[0]?.text ?? "";
}

async function callOpenAI(apiKey: string, model: string, userPrompt: string): Promise<string> {
  const res = await fetch("https://api.openai.com/v1/chat/completions", {
    method: "POST",
    headers: {
      "Content-Type": "application/json",
      Authorization: `Bearer ${apiKey}`,
    },
    body: JSON.stringify({
      model,
      temperature: 0.2,
      response_format: { type: "json_object" },
      messages: [
        { role: "system", content: SYSTEM_PROMPT },
        { role: "user", content: userPrompt },
      ],
    }),
  });
  if (!res.ok) throw new Error(`OpenAI HTTP ${res.status}`);
  const data = (await res.json()) as {
    choices?: Array<{ message?: { content?: string } }>;
  };
  return data.choices?.[0]?.message?.content ?? "";
}

async function callAnthropic(apiKey: string, model: string, userPrompt: string): Promise<string> {
  const res = await fetch("https://api.anthropic.com/v1/messages", {
    method: "POST",
    headers: {
      "Content-Type": "application/json",
      "x-api-key": apiKey,
      "anthropic-version": "2023-06-01",
    },
    body: JSON.stringify({
      model,
      max_tokens: 1200,
      temperature: 0.2,
      system: SYSTEM_PROMPT,
      messages: [{ role: "user", content: userPrompt }],
    }),
  });
  if (!res.ok) throw new Error(`Anthropic HTTP ${res.status}`);
  const data = (await res.json()) as {
    content?: Array<{ text?: string }>;
  };
  return data.content?.[0]?.text ?? "";
}

export async function runTaskAssistant(
  req: AssistantApiRequest
): Promise<AssistantApiResponse> {
  const requestedProvider = req.llmConfig?.provider || "auto";

  // Determine active LLM provider + key
  let provider: "gemini" | "openai" | "anthropic" | "local" = "local";
  let apiKey = req.llmConfig?.apiKey?.trim() || "";
  let model = req.llmConfig?.model?.trim() || "";

  if (requestedProvider === "local") {
    provider = "local";
  } else if (requestedProvider !== "auto") {
    provider = requestedProvider;
    if (!apiKey) {
      if (provider === "gemini") apiKey = process.env.GEMINI_API_KEY || "";
      if (provider === "openai") apiKey = process.env.OPENAI_API_KEY || "";
      if (provider === "anthropic") apiKey = process.env.ANTHROPIC_API_KEY || "";
    }
  } else {
    const envPref = (process.env.MAGICREACH_LLM_PROVIDER || "gemini").toLowerCase();
    if (envPref === "gemini" && process.env.GEMINI_API_KEY) {
      provider = "gemini";
      apiKey = process.env.GEMINI_API_KEY;
    } else if (envPref === "openai" && process.env.OPENAI_API_KEY) {
      provider = "openai";
      apiKey = process.env.OPENAI_API_KEY;
    } else if (envPref === "anthropic" && process.env.ANTHROPIC_API_KEY) {
      provider = "anthropic";
      apiKey = process.env.ANTHROPIC_API_KEY;
    } else if (process.env.GEMINI_API_KEY) {
      provider = "gemini";
      apiKey = process.env.GEMINI_API_KEY;
    } else if (process.env.OPENAI_API_KEY) {
      provider = "openai";
      apiKey = process.env.OPENAI_API_KEY;
    } else if (process.env.ANTHROPIC_API_KEY) {
      provider = "anthropic";
      apiKey = process.env.ANTHROPIC_API_KEY;
    }
  }

  if (provider !== "local" && apiKey) {
    try {
      const prompt = JSON.stringify({
        activeRobot: req.robotSummary,
        currentTask: req.currentTask,
        recentHistory: req.history.slice(-6),
        latestUserMessage: req.message,
      });

      let raw = "";
      if (provider === "gemini") {
        raw = await callGemini(apiKey, model || process.env.GEMINI_MODEL || "gemini-2.5-flash", prompt);
      } else if (provider === "openai") {
        raw = await callOpenAI(apiKey, model || process.env.OPENAI_MODEL || "gpt-4o-mini", prompt);
      } else if (provider === "anthropic") {
        raw = await callAnthropic(
          apiKey,
          model || process.env.ANTHROPIC_MODEL || "claude-3-5-haiku-latest",
          prompt
        );
      }

      const parsed = extractJsonObject(raw);
      if (parsed && typeof parsed.reply === "string") {
        const updatedTask = mergeTaskPatch(
          req.currentTask,
          parsed.taskPatch as Record<string, unknown> | undefined
        );
        const clarifyingQuestions = Array.isArray(parsed.clarifyingQuestions)
          ? (parsed.clarifyingQuestions as ClarifyingQuestion[]).slice(0, 3)
          : [];
        const parsedSignals = Array.isArray(parsed.parsedSignals)
          ? parsed.parsedSignals.map(String)
          : [];

        return {
          reply: parsed.reply,
          updatedTask,
          parsedSignals,
          clarifyingQuestions,
          shouldEnvisionConfigs: true,
          mode: "llm",
          provider:
            provider === "gemini"
              ? "Google Gemini"
              : provider === "openai"
              ? "OpenAI"
              : "Anthropic Claude",
        };
      }
    } catch {
      // Gracefully fall back to deterministic engine
    }
  }

  // Track fields already provided by the user in history so clarifying questions progress smoothly
  const answeredFields = new Set<string>();
  const combinedHistory = req.history
    .filter((h) => h.role === "user")
    .map((h) => h.content.toLowerCase())
    .join(" ");
  if (/\bkg\b|\bgram\b|\bpayload\b/.test(combinedHistory)) answeredFields.add("payload");
  if (/\btop-down\b|\bhorizontal\b|\bvertical\b|\bany orientation\b|\bapproach\b/.test(combinedHistory))
    answeredFields.add("approach");
  if (/\bwall\b|\bworkbench\b|\bobsta|\bhood\b|\bbin\b/.test(combinedHistory))
    answeredFields.add("obstacles");
  if (/\d+\s*(?:x|×|by)\s*\d+/.test(combinedHistory)) answeredFields.add("dimensions");

  return parseTaskDeterministic(req.message, req.currentTask, req.robotSummary, answeredFields);
}
