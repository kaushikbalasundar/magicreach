"use client";

import React, { useRef, useState } from "react";
import {
  Bot,
  Check,
  ChevronDown,
  ChevronUp,
  Eye,
  MessageSquareText,
  Plus,
  Send,
  Sparkles,
  Trash2,
  Upload,
} from "lucide-react";
import type {
  ApproachMode,
  ConfigCandidate,
  MountConfig,
  MountType,
  RobotCategory,
  RobotModel,
  TaskConstraintSpec,
  Vec3,
} from "@/lib/kinematics";
import { DEG2RAD } from "@/lib/kinematics";
import type { AssistantChatMessage } from "@/lib/assistant/types";

export type SidebarTab = "assistant" | "robots" | "envision";

interface LeftSidebarProps {
  activeTab: SidebarTab;
  onTabChange: (t: SidebarTab) => void;
  // Robots
  robots: RobotModel[];
  activeRobot: RobotModel;
  onSelectRobot: (r: RobotModel) => void;
  onUploadFile: (file: File) => Promise<void>;
  uploadError: string | null;
  // Mount
  mount: MountConfig;
  onMountChange: (m: MountConfig) => void;
  // Task & AI Chat
  task: TaskConstraintSpec;
  onTaskChange: (t: TaskConstraintSpec) => void;
  messages: AssistantChatMessage[];
  onSendMessage: (text: string) => Promise<void>;
  isAssistantThinking: boolean;
  // Envision Configs
  candidates: ConfigCandidate[];
  isEnvisioning: boolean;
  ghostCandidateId: string | null;
  onHoverGhost: (candidate: ConfigCandidate | null) => void;
  onApplyCandidate: (candidate: ConfigCandidate) => void;
  onRunEnvision: () => void;
}

const EXAMPLE_PROMPTS = [
  "Pick & place parts from a 45×35 cm worktray with top-down approach",
  "Surgical ultrasound probe scanning a 35×30 cm patient torso with high dexterity",
  "Desktop LeRobot PCB inspection over a 25×20 cm board using a lightweight camera",
  "CNC shelf loading at 55 cm distance and 40 cm height with horizontal insertion",
];

function renderFormattedText(text: string) {
  const parts = text.split(/(\*\*[^*]+\*\*)/g);
  return parts.map((part, i) =>
    part.startsWith("**") && part.endsWith("**") ? (
      <strong key={i} className="font-semibold text-white">
        {part.slice(2, -2)}
      </strong>
    ) : (
      <React.Fragment key={i}>{part}</React.Fragment>
    )
  );
}

export function LeftSidebar({
  activeTab,
  onTabChange,
  robots,
  activeRobot,
  onSelectRobot,
  onUploadFile,
  uploadError,
  mount,
  onMountChange,
  task,
  onTaskChange,
  messages,
  onSendMessage,
  isAssistantThinking,
  candidates,
  isEnvisioning,
  ghostCandidateId,
  onHoverGhost,
  onApplyCandidate,
  onRunEnvision,
}: LeftSidebarProps) {
  const [chatInput, setChatInput] = useState("");
  const [categoryFilter, setCategoryFilter] = useState<"all" | RobotCategory>("all");
  const [showConstraintsEditor, setShowConstraintsEditor] = useState(false);
  const [envisionFilter, setEnvisionFilter] = useState<"all" | "current-arm" | "other-arms">("all");
  const fileInputRef = useRef<HTMLInputElement | null>(null);

  const handleChatSubmit = async (e: React.FormEvent) => {
    e.preventDefault();
    const trimmed = chatInput.trim();
    if (!trimmed || isAssistantThinking) return;
    setChatInput("");
    await onSendMessage(trimmed);
  };

  const applyMountPreset = (type: MountType) => {
    const presets: Record<MountType, MountConfig> = {
      tabletop: {
        ...mount,
        type: "tabletop",
        label: "Standard Tabletop",
        basePosition: [0, 0, 0],
        baseRpy: [0, 0, 0],
      },
      pedestal: {
        ...mount,
        type: "pedestal",
        label: "Elevated Pedestal (+25cm)",
        basePosition: [0, 0, 0.25],
        baseRpy: [0, 0, 0],
      },
      ceiling: {
        ...mount,
        type: "ceiling",
        label: "Overhead Ceiling Inverted",
        basePosition: [task.targetZone.center[0] * 0.5, 0, 0.82],
        baseRpy: [Math.PI, 0, 0],
      },
      wall: {
        ...mount,
        type: "wall",
        label: "Rear Wall Mount",
        basePosition: [-0.08, 0, 0.42],
        baseRpy: [0, 90 * DEG2RAD, 0],
      },
      tilted: {
        ...mount,
        type: "tilted",
        label: "35° Forward Tilted",
        basePosition: [0, 0, 0.18],
        baseRpy: [0, 35 * DEG2RAD, 0],
      },
    };
    onMountChange(presets[type]);
  };

  const filteredRobots = robots.filter(
    (r) => categoryFilter === "all" || r.category === categoryFilter
  );

  const filteredCandidates = candidates.filter((c) => {
    if (envisionFilter === "current-arm") return c.isCurrentArm;
    if (envisionFilter === "other-arms") return !c.isCurrentArm;
    return true;
  });

  return (
    <aside className="flex h-full w-[390px] shrink-0 flex-col border-r border-slate-800/90 bg-[#0b101d]">
      {/* Tab Bar */}
      <div className="grid grid-cols-3 border-b border-slate-800/90 bg-slate-950/60 p-1.5">
        <button
          onClick={() => onTabChange("assistant")}
          className={`flex items-center justify-center gap-1.5 rounded-lg py-2 text-xs font-semibold transition ${
            activeTab === "assistant"
              ? "bg-sky-500/20 text-sky-300 ring-1 ring-sky-500/40"
              : "text-slate-400 hover:text-slate-200"
          }`}
        >
          <MessageSquareText className="h-3.5 w-3.5" />
          Task AI
        </button>
        <button
          onClick={() => onTabChange("robots")}
          className={`flex items-center justify-center gap-1.5 rounded-lg py-2 text-xs font-semibold transition ${
            activeTab === "robots"
              ? "bg-sky-500/20 text-sky-300 ring-1 ring-sky-500/40"
              : "text-slate-400 hover:text-slate-200"
          }`}
        >
          <Bot className="h-3.5 w-3.5" />
          Arms &amp; URDF
        </button>
        <button
          onClick={() => onTabChange("envision")}
          className={`flex items-center justify-center gap-1.5 rounded-lg py-2 text-xs font-semibold transition ${
            activeTab === "envision"
              ? "bg-purple-500/20 text-purple-300 ring-1 ring-purple-500/40"
              : "text-slate-400 hover:text-slate-200"
          }`}
        >
          <Sparkles className="h-3.5 w-3.5" />
          Envision
        </button>
      </div>

      {/* ==================== TAB 1: NATURAL LANGUAGE TASK AI ==================== */}
      {activeTab === "assistant" && (
        <div className="flex min-h-0 flex-1 flex-col">
          {/* Chat Messages */}
          <div className="flex-1 space-y-3 overflow-y-auto p-3.5">
            {messages.length === 1 && (
              <div className="space-y-1.5">
                <div className="text-[10px] font-semibold uppercase tracking-wider text-slate-500">
                  Try describing a task or pick a scenario
                </div>
                {EXAMPLE_PROMPTS.map((prompt, idx) => (
                  <button
                    key={idx}
                    onClick={() => onSendMessage(prompt)}
                    className="block w-full rounded-xl border border-slate-800 bg-slate-900/60 px-3 py-2 text-left text-[11px] text-slate-300 transition hover:border-sky-500/40 hover:bg-slate-900 hover:text-white"
                  >
                    &ldquo;{prompt}&rdquo;
                  </button>
                ))}
              </div>
            )}

            {messages.map((msg) => (
              <div
                key={msg.id}
                className={`flex flex-col ${
                  msg.role === "user" ? "items-end" : "items-start"
                }`}
              >
                <div
                  className={`max-w-[94%] rounded-2xl px-3.5 py-2.5 text-xs leading-relaxed ${
                    msg.role === "user"
                      ? "bg-sky-500/20 text-sky-100 ring-1 ring-sky-500/35"
                      : "border border-slate-800 bg-slate-900/80 text-slate-200"
                  }`}
                >
                  <div>{renderFormattedText(msg.content)}</div>

                  {msg.parsedSignals && msg.parsedSignals.length > 0 && (
                    <div className="mt-2 flex flex-wrap gap-1">
                      {msg.parsedSignals.map((sig, i) => (
                        <span
                          key={i}
                          className="rounded-md bg-emerald-500/15 px-1.5 py-0.5 text-[10px] font-medium text-emerald-300 ring-1 ring-emerald-500/30"
                        >
                          ✓ {sig}
                        </span>
                      ))}
                    </div>
                  )}

                  {/* Clarifying Questions */}
                  {msg.clarifyingQuestions && msg.clarifyingQuestions.length > 0 && (
                    <div className="mt-3 space-y-2.5 border-t border-slate-800 pt-2.5">
                      {msg.clarifyingQuestions.map((q) => (
                        <div key={q.id} className="space-y-1.5">
                          <div className="text-[11px] font-semibold text-sky-300">
                            {q.question}
                          </div>
                          <div className="flex flex-wrap gap-1.5">
                            {q.options.map((opt, oIdx) => (
                              <button
                                key={oIdx}
                                disabled={isAssistantThinking}
                                onClick={() => onSendMessage(opt.answerText)}
                                className="rounded-lg border border-slate-700/90 bg-slate-950/90 px-2.5 py-1 text-left text-[11px] text-slate-200 transition hover:border-sky-500/60 hover:bg-sky-500/15 hover:text-white disabled:opacity-50"
                              >
                                {opt.label}
                                {opt.badge && (
                                  <span className="ml-1.5 rounded bg-slate-800 px-1 py-0.5 text-[9px] text-slate-400">
                                    {opt.badge}
                                  </span>
                                )}
                              </button>
                            ))}
                          </div>
                        </div>
                      ))}
                    </div>
                  )}
                </div>
              </div>
            ))}

            {isAssistantThinking && (
              <div className="inline-flex items-center gap-2 rounded-xl border border-slate-800 bg-slate-900/80 px-3 py-2 text-xs text-sky-300">
                <span className="h-2 w-2 animate-pulse rounded-full bg-sky-400" />
                Analyzing constraints &amp; clarifying ambiguities...
              </div>
            )}
          </div>

          {/* Collapsible Live Constraint Parameters */}
          <div className="border-t border-slate-800/90 bg-slate-950/70">
            <button
              onClick={() => setShowConstraintsEditor((v) => !v)}
              className="flex w-full items-center justify-between px-3.5 py-2 text-[11px] font-semibold text-slate-300 hover:bg-slate-900/70"
            >
              <span>
                Active Task Constraints • {task.approach.mode} (±{task.approach.maxTiltDeg}°) •{" "}
                {task.payloadKg} kg
              </span>
              {showConstraintsEditor ? (
                <ChevronDown className="h-3.5 w-3.5" />
              ) : (
                <ChevronUp className="h-3.5 w-3.5" />
              )}
            </button>

            {showConstraintsEditor && (
              <div className="max-h-56 space-y-2.5 overflow-y-auto border-t border-slate-800/80 px-3.5 py-3 text-xs">
                <div className="grid grid-cols-2 gap-2">
                  <div>
                    <label className="text-[10px] text-slate-400">Approach Mode</label>
                    <select
                      value={task.approach.mode}
                      onChange={(e) => {
                        const mode = e.target.value as ApproachMode;
                        const axes: Record<ApproachMode, Vec3> = {
                          any: [0, 0, -1],
                          "top-down": [0, 0, -1],
                          "bottom-up": [0, 0, 1],
                          "horizontal-x": [1, 0, 0],
                          "horizontal-y": [0, 1, 0],
                          custom: [0, 0, -1],
                        };
                        onTaskChange({
                          ...task,
                          approach: { ...task.approach, mode, axis: axes[mode] },
                        });
                      }}
                      className="mt-0.5 w-full rounded-md border border-slate-700 bg-slate-900 px-2 py-1 text-[11px] text-slate-100"
                    >
                      <option value="top-down">Top-Down (-Z)</option>
                      <option value="horizontal-x">Horizontal (+X)</option>
                      <option value="horizontal-y">Lateral (+Y)</option>
                      <option value="bottom-up">Bottom-Up (+Z)</option>
                      <option value="any">Any Orientation</option>
                    </select>
                  </div>
                  <div>
                    <label className="text-[10px] text-slate-400">
                      Max Tilt: ±{task.approach.maxTiltDeg}°
                    </label>
                    <input
                      type="range"
                      min={10}
                      max={90}
                      step={5}
                      value={task.approach.maxTiltDeg}
                      onChange={(e) =>
                        onTaskChange({
                          ...task,
                          approach: { ...task.approach, maxTiltDeg: Number(e.target.value) },
                        })
                      }
                      className="mt-1.5 w-full"
                    />
                  </div>
                </div>

                <div className="grid grid-cols-2 gap-2">
                  <div>
                    <label className="text-[10px] text-slate-400">
                      Payload: {task.payloadKg.toFixed(1)} kg
                    </label>
                    <input
                      type="range"
                      min={0}
                      max={15}
                      step={0.2}
                      value={task.payloadKg}
                      onChange={(e) =>
                        onTaskChange({ ...task, payloadKg: Number(e.target.value) })
                      }
                      className="mt-1 w-full"
                    />
                  </div>
                  <div>
                    <label className="text-[10px] text-slate-400">
                      Target Distance X: {task.targetZone.center[0].toFixed(2)} m
                    </label>
                    <input
                      type="range"
                      min={0.15}
                      max={1.15}
                      step={0.02}
                      value={task.targetZone.center[0]}
                      onChange={(e) =>
                        onTaskChange({
                          ...task,
                          targetZone: {
                            ...task.targetZone,
                            center: [
                              Number(e.target.value),
                              task.targetZone.center[1],
                              task.targetZone.center[2],
                            ],
                          },
                        })
                      }
                      className="mt-1 w-full"
                    />
                  </div>
                </div>

                <div className="grid grid-cols-3 gap-1.5">
                  {(["X", "Y", "Z"] as const).map((axis, idx) => (
                    <div key={axis}>
                      <label className="text-[10px] text-slate-400">
                        Size {axis}: {(task.targetZone.size[idx] * 100).toFixed(0)}cm
                      </label>
                      <input
                        type="range"
                        min={0.08}
                        max={0.9}
                        step={0.02}
                        value={task.targetZone.size[idx]}
                        onChange={(e) => {
                          const sz: Vec3 = [...task.targetZone.size];
                          sz[idx] = Number(e.target.value);
                          onTaskChange({
                            ...task,
                            targetZone: { ...task.targetZone, size: sz },
                          });
                        }}
                        className="w-full"
                      />
                    </div>
                  ))}
                </div>

                {/* Obstacles quick list */}
                <div className="space-y-1">
                  <div className="flex items-center justify-between">
                    <span className="text-[10px] font-semibold uppercase text-slate-400">
                      Obstacles ({task.obstacles.length})
                    </span>
                    <button
                      onClick={() =>
                        onTaskChange({
                          ...task,
                          obstacles: [
                            ...task.obstacles,
                            {
                              id: `obs-${Date.now()}`,
                              label: "Keep-out Fixture",
                              kind: "keepout",
                              center: [task.targetZone.center[0], 0.28, 0.2],
                              size: [0.25, 0.05, 0.32],
                            },
                          ],
                        })
                      }
                      className="flex items-center gap-0.5 text-[10px] text-sky-400 hover:text-sky-300"
                    >
                      <Plus className="h-3 w-3" /> Add Wall
                    </button>
                  </div>
                  {task.obstacles.map((obs) => (
                    <div
                      key={obs.id}
                      className="flex items-center justify-between rounded-md bg-slate-900 px-2 py-1 text-[11px]"
                    >
                      <span className="truncate text-slate-300">{obs.label}</span>
                      <button
                        onClick={() =>
                          onTaskChange({
                            ...task,
                            obstacles: task.obstacles.filter((o) => o.id !== obs.id),
                          })
                        }
                        className="text-slate-500 hover:text-rose-400"
                      >
                        <Trash2 className="h-3 w-3" />
                      </button>
                    </div>
                  ))}
                </div>
              </div>
            )}
          </div>

          {/* Chat Input */}
          <form
            onSubmit={handleChatSubmit}
            className="flex items-center gap-2 border-t border-slate-800 bg-slate-950 p-3"
          >
            <input
              type="text"
              value={chatInput}
              onChange={(e) => setChatInput(e.target.value)}
              placeholder="Describe task constraints (reach, payload, angle, walls)..."
              className="flex-1 rounded-xl border border-slate-800 bg-slate-900/90 px-3 py-2 text-xs text-slate-100 placeholder-slate-500 outline-none focus:border-sky-500"
            />
            <button
              type="submit"
              disabled={!chatInput.trim() || isAssistantThinking}
              className="flex h-8 w-8 items-center justify-center rounded-xl bg-sky-500 text-slate-950 transition hover:bg-sky-400 disabled:opacity-40"
            >
              <Send className="h-3.5 w-3.5" />
            </button>
          </form>
        </div>
      )}

      {/* ==================== TAB 2: ROBOTS & URDF UPLOAD ==================== */}
      {activeTab === "robots" && (
        <div className="flex min-h-0 flex-1 flex-col overflow-y-auto p-3.5 space-y-4">
          {/* URDF / ZIP Upload Dropzone */}
          <div>
            <input
              ref={fileInputRef}
              type="file"
              accept=".urdf,.xml,.zip"
              className="hidden"
              onChange={(e) => {
                const file = e.target.files?.[0];
                if (file) onUploadFile(file);
                e.target.value = "";
              }}
            />
            <button
              onClick={() => fileInputRef.current?.click()}
              className="group flex w-full flex-col items-center justify-center gap-1.5 rounded-xl border border-dashed border-slate-700 bg-slate-900/40 px-4 py-4 text-center transition hover:border-sky-500/60 hover:bg-sky-500/5"
            >
              <Upload className="h-5 w-5 text-sky-400 transition group-hover:-translate-y-0.5" />
              <div className="text-xs font-semibold text-slate-200">
                Upload Custom <span className="text-sky-400">.URDF</span> or{" "}
                <span className="text-sky-400">.ZIP</span> (URDF + STL/OBJ/DAE)
              </div>
              <div className="text-[10px] text-slate-500">
                Missing meshes automatically render with clean procedural link geometry
              </div>
            </button>
            {uploadError && (
              <div className="mt-1.5 rounded-lg border border-rose-500/40 bg-rose-500/10 px-2.5 py-1.5 text-[11px] text-rose-300">
                {uploadError}
              </div>
            )}
          </div>

          {/* Category Filter Pills */}
          <div className="flex flex-wrap gap-1.5">
            {(
              [
                { id: "all", label: `All (${robots.length})` },
                { id: "industrial", label: "Industrial" },
                { id: "medical", label: "Medical" },
                { id: "hobbyist", label: "Hobbyist / AI" },
              ] as const
            ).map((cat) => (
              <button
                key={cat.id}
                onClick={() => setCategoryFilter(cat.id)}
                className={`rounded-full px-2.5 py-1 text-[11px] font-medium transition ${
                  categoryFilter === cat.id
                    ? "bg-sky-500/20 text-sky-300 ring-1 ring-sky-500/40"
                    : "bg-slate-900 text-slate-400 hover:text-slate-200"
                }`}
              >
                {cat.label}
              </button>
            ))}
          </div>

          {/* Robot Arm Cards */}
          <div className="space-y-2">
            {filteredRobots.map((r) => {
              const selected = r.id === activeRobot.id;
              return (
                <button
                  key={r.id}
                  onClick={() => onSelectRobot(r)}
                  className={`w-full rounded-xl border p-3 text-left transition ${
                    selected
                      ? "border-sky-500/60 bg-sky-500/10 shadow-lg shadow-sky-500/5"
                      : "border-slate-800/90 bg-slate-900/50 hover:border-slate-700 hover:bg-slate-900"
                  }`}
                >
                  <div className="flex items-start justify-between gap-2">
                    <div className="flex items-center gap-2">
                      <span
                        className="h-2.5 w-2.5 shrink-0 rounded-full"
                        style={{ backgroundColor: r.accentColor }}
                      />
                      <span className="text-xs font-bold text-slate-100">{r.name}</span>
                    </div>
                    <span className="rounded bg-slate-800 px-1.5 py-0.5 text-[9px] font-semibold uppercase tracking-wider text-slate-300">
                      {r.category}
                    </span>
                  </div>
                  <p className="mt-1 line-clamp-2 text-[11px] leading-snug text-slate-400">
                    {r.description}
                  </p>
                  <div className="mt-2 flex flex-wrap items-center gap-2 font-mono text-[10px] text-slate-300">
                    <span className="rounded bg-slate-950/80 px-1.5 py-0.5">{r.dof}-DOF</span>
                    <span className="rounded bg-slate-950/80 px-1.5 py-0.5">
                      {(r.maxReachM * 1000).toFixed(0)} mm reach
                    </span>
                    <span className="rounded bg-slate-950/80 px-1.5 py-0.5">
                      {r.payloadKg} kg payload
                    </span>
                  </div>
                </button>
              );
            })}
          </div>

          {/* Quick Mount & Base Placement Fine-Tuner */}
          <div className="rounded-xl border border-slate-800 bg-slate-900/50 p-3 space-y-2.5">
            <div className="text-[11px] font-bold uppercase tracking-wider text-slate-300">
              Base Mount &amp; TCP Placement
            </div>
            <div className="grid grid-cols-5 gap-1">
              {(["tabletop", "pedestal", "ceiling", "wall", "tilted"] as MountType[]).map((mt) => (
                <button
                  key={mt}
                  onClick={() => applyMountPreset(mt)}
                  className={`rounded-md py-1.5 text-[10px] font-semibold capitalize transition ${
                    mount.type === mt
                      ? "bg-sky-500/20 text-sky-300 ring-1 ring-sky-500/40"
                      : "bg-slate-950 text-slate-400 hover:text-slate-200"
                  }`}
                >
                  {mt}
                </button>
              ))}
            </div>
            <div className="grid grid-cols-3 gap-2">
              {(["X", "Y", "Z"] as const).map((axis, idx) => (
                <div key={axis}>
                  <label className="text-[10px] text-slate-400">
                    Base {axis}: {mount.basePosition[idx].toFixed(2)}m
                  </label>
                  <input
                    type="range"
                    min={idx === 2 ? 0 : -0.6}
                    max={idx === 2 ? 1.1 : 0.6}
                    step={0.02}
                    value={mount.basePosition[idx]}
                    onChange={(e) => {
                      const pos: Vec3 = [...mount.basePosition];
                      pos[idx] = Number(e.target.value);
                      onMountChange({ ...mount, basePosition: pos });
                    }}
                    className="w-full"
                  />
                </div>
              ))}
            </div>
            <div>
              <label className="text-[10px] text-slate-400">
                TCP Tool Extension Z: {(mount.tcpOffset[2] * 1000).toFixed(0)} mm
              </label>
              <input
                type="range"
                min={0}
                max={0.25}
                step={0.01}
                value={mount.tcpOffset[2]}
                onChange={(e) =>
                  onMountChange({
                    ...mount,
                    tcpOffset: [mount.tcpOffset[0], mount.tcpOffset[1], Number(e.target.value)],
                  })
                }
                className="w-full"
              />
            </div>
          </div>
        </div>
      )}

      {/* ==================== TAB 3: ENVISION CONFIGS ==================== */}
      {activeTab === "envision" && (
        <div className="flex min-h-0 flex-1 flex-col overflow-y-auto p-3.5 space-y-3">
          <div className="rounded-xl border border-purple-500/30 bg-purple-500/10 p-3">
            <div className="flex items-center justify-between">
              <div className="text-xs font-bold text-purple-200">
                Configuration Optimizer
              </div>
              <button
                onClick={onRunEnvision}
                disabled={isEnvisioning}
                className="rounded-lg bg-purple-500 px-2.5 py-1 text-[11px] font-semibold text-white transition hover:bg-purple-400 disabled:opacity-50"
              >
                {isEnvisioning ? "Scanning..." : "Re-Envision"}
              </button>
            </div>
            <p className="mt-1 text-[11px] leading-relaxed text-purple-200/80">
              Explores tabletop, pedestal, overhead ceiling, rear-wall, tilted mounts, angled TCP
              brackets, and alternative arms to maximize useful workspace. Hover or click{" "}
              <strong>Ghost</strong> to preview in 3D!
            </p>
          </div>

          <div className="flex gap-1.5">
            {(
              [
                { id: "all", label: "All Candidates" },
                { id: "current-arm", label: "Current Arm Mounts" },
                { id: "other-arms", label: "Alternative Arms" },
              ] as const
            ).map((f) => (
              <button
                key={f.id}
                onClick={() => setEnvisionFilter(f.id)}
                className={`rounded-full px-2.5 py-1 text-[11px] font-medium transition ${
                  envisionFilter === f.id
                    ? "bg-purple-500/20 text-purple-200 ring-1 ring-purple-500/40"
                    : "bg-slate-900 text-slate-400 hover:text-slate-200"
                }`}
              >
                {f.label}
              </button>
            ))}
          </div>

          {isEnvisioning && candidates.length === 0 ? (
            <div className="py-10 text-center text-xs text-slate-400">
              Benchmarking mounts &amp; 12 library arms against your task constraints...
            </div>
          ) : (
            <div className="space-y-2.5">
              {filteredCandidates.map((c, idx) => {
                const isGhosting = ghostCandidateId === c.id;
                return (
                  <div
                    key={c.id}
                    onMouseEnter={() => onHoverGhost(c)}
                    onMouseLeave={() => {
                      if (!isGhosting) onHoverGhost(null);
                    }}
                    className={`rounded-xl border p-3 transition ${
                      isGhosting
                        ? "border-purple-400 bg-purple-500/15"
                        : "border-slate-800 bg-slate-900/60 hover:border-purple-500/40"
                    }`}
                  >
                    <div className="flex items-start justify-between gap-2">
                      <div>
                        <div className="flex items-center gap-1.5">
                          <span className="font-mono text-[10px] font-bold text-purple-300">
                            #{idx + 1}
                          </span>
                          <span className="text-xs font-bold text-white">{c.title}</span>
                        </div>
                        <div className="mt-0.5 text-[10px] text-slate-400">{c.subtitle}</div>
                      </div>
                      <div className="text-right shrink-0">
                        <div className="font-mono text-sm font-bold text-emerald-400">
                          {c.targetCoveragePct}%
                        </div>
                        {c.deltaCoveragePct !== 0 && (
                          <div
                            className={`font-mono text-[10px] font-semibold ${
                              c.deltaCoveragePct > 0 ? "text-emerald-300" : "text-slate-500"
                            }`}
                          >
                            {c.deltaCoveragePct > 0 ? "+" : ""}
                            {c.deltaCoveragePct}%
                          </div>
                        )}
                      </div>
                    </div>

                    <p className="mt-1.5 text-[11px] leading-snug text-slate-400">
                      {c.rationale}
                    </p>

                    <div className="mt-2.5 flex items-center justify-between gap-2">
                      <div className="flex flex-wrap items-center gap-1.5 font-mono text-[10px] text-slate-400">
                        <span className="whitespace-nowrap">Dex {(c.meanManipulabilityNorm * 100).toFixed(0)}%</span>
                        <span>•</span>
                        <span
                          className={`whitespace-nowrap ${
                            c.maxTorqueUtilizationPct > 100 ? "text-rose-400" : "text-slate-300"
                          }`}
                        >
                          Torque {c.maxTorqueUtilizationPct}%
                        </span>
                        <span>•</span>
                        <span className="whitespace-nowrap">Score {c.score}</span>
                      </div>

                      <div className="flex items-center gap-1.5">
                        <button
                          onClick={() => onHoverGhost(isGhosting ? null : c)}
                          className={`flex items-center gap-1 rounded-md px-2 py-1 text-[10px] font-semibold transition ${
                            isGhosting
                              ? "bg-purple-500 text-white"
                              : "bg-slate-800 text-slate-300 hover:bg-slate-700"
                          }`}
                        >
                          <Eye className="h-3 w-3" />
                          {isGhosting ? "Pinned" : "Ghost"}
                        </button>
                        <button
                          onClick={() => onApplyCandidate(c)}
                          className="flex items-center gap-1 rounded-md bg-sky-500/20 px-2.5 py-1 text-[10px] font-semibold text-sky-300 transition hover:bg-sky-500/35"
                        >
                          <Check className="h-3 w-3" />
                          Apply
                        </button>
                      </div>
                    </div>
                  </div>
                );
              })}
            </div>
          )}
        </div>
      )}
    </aside>
  );
}
