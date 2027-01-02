"use client";

import React, { useRef, useState } from "react";
import JSZip from "jszip";
import {
  ArrowRight,
  Box,
  Check,
  CheckCircle2,
  ChevronDown,
  ChevronRight,
  Crosshair,
  Eye,
  FileArchive,
  HelpCircle,
  MapPin,
  Move,
  Play,
  Plus,
  RefreshCw,
  RotateCw,
  Sliders,
  Square,
  Trash2,
  Upload,
  X,
} from "lucide-react";
import type {
  RosBasePlacementResult,
  RosReplayStatus,
  RosSolveProgress,
  RosVolumeTourInfo,
  RosWorkpieceResult,
} from "@/lib/ros/client";
import type {
  ApproachMode,
  BubbleShape,
  ConfigCandidate,
  MountConfig,
  MountType,
  RobotCategory,
  RobotModel,
  SolvedWorkspaceVolume,
  TaskConstraintSpec,
  Vec3,
} from "@/lib/kinematics";
import { DEG2RAD, RAD2DEG } from "@/lib/kinematics";
import type { InteractionMode, PinnedWaypoint } from "./ZenohViewport";

export type SidebarStep = "motion" | "scene" | "workspace";

interface LeftSidebarProps {
  activeStep: SidebarStep;
  onStepChange: (s: SidebarStep) => void;
  robots: RobotModel[];
  activeRobot: RobotModel;
  onSelectRobot: (r: RobotModel) => void;
  onUploadFile: (file: File) => Promise<void>;
  uploadError: string | null;
  mount: MountConfig;
  onMountChange: (m: MountConfig) => void;
  task: TaskConstraintSpec;
  onTaskChange: (t: TaskConstraintSpec) => void;
  solvedVolume: SolvedWorkspaceVolume | null;
  minReachabilityPct: number;
  onMinReachabilityChange: (pct: number) => void;
  bubbleShape: BubbleShape;
  onBubbleShapeChange: (s: BubbleShape) => void;
  sampleCount: number;
  solvedSampleCount: number;
  onSampleCountChange: (count: number) => void;
  onSelectPresetViz?: (viz: "bubbles" | "useful" | "roll") => void;
  interactionMode: InteractionMode;
  onInteractionModeChange: (m: InteractionMode) => void;
  waypoints: PinnedWaypoint[];
  waypointDatum: "base" | "world";
  onWaypointDatumChange: (d: "base" | "world") => void;
  onPoseToWaypoint: (wp: PinnedWaypoint) => void;
  onDeleteWaypoint: (id: string) => void;
  onClearWaypoints: () => void;
  selectedObstacleId: string | null;
  onSelectObstacle: (id: string | null) => void;
  candidates: ConfigCandidate[];
  isEnvisioning: boolean;
  ghostCandidateId: string | null;
  onHoverGhost: (candidate: ConfigCandidate | null) => void;
  onApplyCandidate: (candidate: ConfigCandidate) => void;
  onRunEnvision: () => void;
  workspaceSolved: boolean;
  isComputing: boolean;
  solveProgress: RosSolveProgress | null;
  bottleneck?: string;
  lastSolveMs: number | null;
  onSolveWorkspace: () => void;
  volumeTours: RosVolumeTourInfo[];
  replayStatus: RosReplayStatus | null;
  selectedReplayVolume: number;
  onSelectReplayVolume: (idx: number) => void;
  onToggleReplay: () => void;
  workpieceResult: RosWorkpieceResult | null;
  workpiecePose: { position: Vec3; rpy: Vec3; scale: number; presetId: string };
  isAnalyzingWorkpiece: boolean;
  onAnalyzeWorkpiece: (spec: {
    preset_id?: string;
    custom_mesh_bytes?: string;
    filename?: string;
    position?: [number, number, number];
    rpy?: [number, number, number];
    scale?: number;
    target_count?: number;
    clear?: boolean;
  }) => Promise<void>;
  onExportWorkpiecePly: () => Promise<void>;
  basePlacementResult: RosBasePlacementResult | null;
  isComputingBaseMap: boolean;
  onComputeBasePlacement: (clear?: boolean) => Promise<void>;
  onApplyOptimalBase: () => void;
}

const WORKTABLE_OBS = {
  id: "worktable",
  label: "Workbench Surface",
  kind: "table" as const,
  center: [0.25, 0, -0.025] as Vec3,
  size: [1.4, 1.2, 0.05] as Vec3,
};

const SAMPLE_ASCII_STL = `solid link_box
  facet normal 0 0 1
    outer loop
      vertex -0.025 -0.025 0.12
      vertex 0.025 -0.025 0.12
      vertex 0.025 0.025 0.12
    endloop
  endfacet
  facet normal 0 0 -1
    outer loop
      vertex -0.025 -0.025 0.0
      vertex 0.025 0.025 0.0
      vertex 0.025 -0.025 0.0
    endloop
  endfacet
endsolid link_box`;

async function downloadSampleZip() {
  const zip = new JSZip();
  const urdf = `<?xml version="1.0"?>
<robot name="sample_4dof_arm">
  <link name="base_link"><visual><origin xyz="0 0 0.06" rpy="0 0 0"/><geometry><cylinder radius="0.06" length="0.12"/></geometry><material name="dark"><color rgba="0.2 0.22 0.27 1"/></material></visual><inertial><mass value="1.5"/></inertial></link>
  <joint name="joint_1" type="revolute"><parent link="base_link"/><child link="link_1"/><origin xyz="0 0 0.12" rpy="0 0 0"/><axis xyz="0 0 1"/><limit lower="-2.8" upper="2.8" effort="25" velocity="2.5"/></joint>
  <link name="link_1"><visual><origin xyz="0 0 0" rpy="0 0 0"/><geometry><mesh filename="package://sample_arm/meshes/link_box.stl" scale="1 1 1.6"/></geometry><material name="silver"><color rgba="0.78 0.82 0.88 1"/></material></visual><inertial><origin xyz="0 0 0.1" rpy="0 0 0"/><mass value="0.9"/></inertial></link>
  <joint name="joint_2" type="revolute"><parent link="link_1"/><child link="link_2"/><origin xyz="0 0 0.20" rpy="0 0 0"/><axis xyz="0 1 0"/><limit lower="-1.9" upper="1.9" effort="25" velocity="2.5"/></joint>
  <link name="link_2"><visual><origin xyz="0 0 0" rpy="0 0 0"/><geometry><mesh filename="package://sample_arm/meshes/link_box.stl" scale="0.85 0.85 2.0"/></geometry><material name="accent"><color rgba="0.23 0.51 0.96 1"/></material></visual><inertial><origin xyz="0 0 0.12" rpy="0 0 0"/><mass value="0.7"/></inertial></link>
  <joint name="joint_3" type="revolute"><parent link="link_2"/><child link="link_3"/><origin xyz="0 0 0.24" rpy="0 0 0"/><axis xyz="0 1 0"/><limit lower="-2.2" upper="2.2" effort="15" velocity="3.0"/></joint>
  <link name="link_3"><visual><origin xyz="0 0 0" rpy="0 0 0"/><geometry><mesh filename="package://sample_arm/meshes/link_box.stl" scale="0.7 0.7 1.6"/></geometry><material name="silver2"><color rgba="0.85 0.88 0.92 1"/></material></visual><inertial><origin xyz="0 0 0.09" rpy="0 0 0"/><mass value="0.5"/></inertial></link>
  <joint name="joint_4" type="revolute"><parent link="link_3"/><child link="tool0"/><origin xyz="0 0 0.19" rpy="0 0 0"/><axis xyz="0 1 0"/><limit lower="-2.0" upper="2.0" effort="8" velocity="3.5"/></joint>
  <link name="tool0"><visual><origin xyz="0 0 0.02" rpy="0 0 0"/><geometry><cylinder radius="0.022" length="0.04"/></geometry><material name="tip"><color rgba="0.96 0.62 0.04 1"/></material></visual><inertial><mass value="0.2"/></inertial></link>
</robot>`;
  zip.file("urdf/sample_4dof_arm.urdf", urdf);
  zip.file("meshes/link_box.stl", SAMPLE_ASCII_STL);
  const blob = await zip.generateAsync({ type: "blob" });
  const url = URL.createObjectURL(blob);
  const a = document.createElement("a");
  a.href = url;
  a.download = "sample_4dof_arm.zip";
  a.click();
  URL.revokeObjectURL(url);
}

export function LeftSidebar({
  activeStep,
  onStepChange,
  robots,
  activeRobot,
  onSelectRobot,
  onUploadFile,
  uploadError,
  mount,
  onMountChange,
  task,
  onTaskChange,
  solvedVolume,
  minReachabilityPct,
  onMinReachabilityChange,
  bubbleShape,
  onBubbleShapeChange,
  sampleCount,
  solvedSampleCount,
  onSampleCountChange,
  onSelectPresetViz,
  interactionMode,
  onInteractionModeChange,
  waypoints,
  waypointDatum,
  onWaypointDatumChange,
  onPoseToWaypoint,
  onDeleteWaypoint,
  onClearWaypoints,
  selectedObstacleId,
  onSelectObstacle,
  candidates,
  isEnvisioning,
  ghostCandidateId,
  onHoverGhost,
  onApplyCandidate,
  onRunEnvision,
  workspaceSolved,
  isComputing,
  solveProgress,
  bottleneck,
  lastSolveMs,
  onSolveWorkspace,
  volumeTours,
  replayStatus,
  selectedReplayVolume,
  onSelectReplayVolume,
  onToggleReplay,
  workpieceResult,
  workpiecePose,
  isAnalyzingWorkpiece,
  onAnalyzeWorkpiece,
  onExportWorkpiecePly,
  basePlacementResult,
  isComputingBaseMap,
  onComputeBasePlacement,
  onApplyOptimalBase,
}: LeftSidebarProps) {
  const [showArmPicker, setShowArmPicker] = useState(false);
  const [categoryFilter, setCategoryFilter] = useState<"all" | RobotCategory>("all");
  const [showZipHelp, setShowZipHelp] = useState(false);
  const [isDraggingFile, setIsDraggingFile] = useState(false);
  const [showMathDetails, setShowMathDetails] = useState(false);
  const [showOptimizer, setShowOptimizer] = useState(false);
  const [envisionFilter, setEnvisionFilter] = useState<"all" | "current-arm" | "other-arms">("all");
  const fileInputRef = useRef<HTMLInputElement | null>(null);
  const workpieceFileRef = useRef<HTMLInputElement | null>(null);
  const [wpPreset, setWpPreset] = useState<"curved-panel" | "l-bracket" | "dome" | "custom">("curved-panel");
  const [wpScale, setWpScale] = useState<number>(1.0);

  const requiredRzDeg = task.requiredEeRollDeg ?? 0;

  const setApproachMode = (mode: ApproachMode) => {
    const axes: Record<ApproachMode, Vec3> = {
      any: [0, 0, -1],
      "top-down": [0, 0, -1],
      "bottom-up": [0, 0, 1],
      "horizontal-x": [1, 0, 0],
      "horizontal-neg-x": [-1, 0, 0],
      "horizontal-y": [0, 1, 0],
      "horizontal-neg-y": [0, -1, 0],
      custom: task.approach.axis,
    };
    onTaskChange({
      ...task,
      approach: { ...task.approach, mode, axis: axes[mode] },
    });
  };

  // Spherical coordinates for Custom approach vector â_d = [cos(el)*cos(az), cos(el)*sin(az), sin(el)]
  const customAzDeg = Math.round(
    Math.atan2(task.approach.axis[1], task.approach.axis[0]) * RAD2DEG
  );
  const customElDeg = Math.round(
    Math.asin(Math.max(-1, Math.min(1, task.approach.axis[2]))) * RAD2DEG
  );
  const updateCustomAxis = (azDeg: number, elDeg: number) => {
    const az = azDeg * DEG2RAD;
    const el = elDeg * DEG2RAD;
    const cEl = Math.cos(el);
    const axis: Vec3 = [
      Number((cEl * Math.cos(az)).toFixed(4)),
      Number((cEl * Math.sin(az)).toFixed(4)),
      Number(Math.sin(el).toFixed(4)),
    ];
    onTaskChange({
      ...task,
      approach: { ...task.approach, mode: "custom", axis },
    });
  };

  const applyMountPreset = (type: MountType) => {
    const presets: Record<MountType, MountConfig> = {
      tabletop: { ...mount, type: "tabletop", label: "Tabletop", basePosition: [0, 0, 0], baseRpy: [0, 0, 0] },
      pedestal: { ...mount, type: "pedestal", label: "Pedestal (+25cm)", basePosition: [0, 0, 0.25], baseRpy: [0, 0, 0] },
      ceiling: { ...mount, type: "ceiling", label: "Ceiling Inverted", basePosition: [0.25, 0, 0.85], baseRpy: [Math.PI, 0, 0] },
      wall: { ...mount, type: "wall", label: "Wall Mount", basePosition: [-0.08, 0, 0.42], baseRpy: [0, 90 * DEG2RAD, 0] },
      tilted: { ...mount, type: "tilted", label: "35° Tilted", basePosition: [0, 0, 0.18], baseRpy: [0, 35 * DEG2RAD, 0] },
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

  const lastJoint = activeRobot.activeJoints[activeRobot.activeJoints.length - 1];
  const flangeLimitText =
    activeRobot.dof < 5
      ? `${activeRobot.dof}-DOF arm (no independent tool-Z spin)`
      : lastJoint?.type === "continuous"
      ? `${lastJoint.name}: continuous (±360°+)`
      : lastJoint
      ? `${lastJoint.name}: ${Math.round(lastJoint.limit.lower * RAD2DEG)}°..+${Math.round(lastJoint.limit.upper * RAD2DEG)}°`
      : "";

  const feasibleWpCount = waypoints.filter((w) => w.feasible).length;

  return (
    <aside className="flex h-full w-[364px] shrink-0 flex-col border-r border-[#252830] bg-[#13151a] text-xs">
      {/* 3-Step Visual Workflow Stepper */}
      <div className="grid grid-cols-3 border-b border-[#252830] bg-[#101216] p-1 gap-1">
        {(
          [
            { id: "motion", num: "1", label: "Arm & Motion" },
            { id: "scene", num: "2", label: "Scene" },
            { id: "workspace", num: "3", label: "Workspace" },
          ] as const
        ).map((st) => {
          const active = activeStep === st.id;
          return (
            <button
              key={st.id}
              onClick={() => onStepChange(st.id)}
              className={`flex items-center justify-center gap-1.5 rounded-sm py-1.5 text-[11px] font-medium transition ${
                active
                  ? "bg-[#222630] text-white"
                  : "text-zinc-400 hover:text-zinc-200"
              }`}
            >
              <span
                className={`flex h-4 w-4 items-center justify-center rounded-full font-mono text-[9px] ${
                  active
                    ? "bg-blue-500 text-white"
                    : "bg-[#1c2028] text-zinc-400"
                }`}
              >
                {st.num}
              </span>
              <span>{st.label}</span>
            </button>
          );
        })}
      </div>

      {/* ==================== STEP 1: ARM & TOOL MOTION ==================== */}
      {activeStep === "motion" && (
        <div className="flex min-h-0 flex-1 flex-col overflow-y-auto divide-y divide-[#222630]">
          {/* Active Arm Card + Collapsible Switcher / URDF Import */}
          <div className="p-3 space-y-2.5">
            <div className="flex items-center justify-between">
              <span className="text-[11px] font-semibold text-zinc-200">Robot Arm</span>
              <button
                onClick={() => setShowArmPicker((v) => !v)}
                className="flex items-center gap-1 text-[10px] font-medium text-blue-400 hover:text-blue-300"
              >
                {showArmPicker ? "Done" : "Change / Upload URDF"}
                {showArmPicker ? <ChevronDown className="h-3 w-3" /> : <ChevronRight className="h-3 w-3" />}
              </button>
            </div>

            <div className="flex items-center justify-between rounded border border-[#272b34] bg-[#101216] px-2.5 py-2">
              <div className="min-w-0">
                <div className="flex items-center gap-2">
                  <span
                    className="h-2.5 w-2.5 shrink-0 rounded-full"
                    style={{ backgroundColor: activeRobot.accentColor }}
                  />
                  <span className="truncate font-medium text-zinc-100">{activeRobot.name}</span>
                </div>
                <div className="mt-0.5 pl-4.5 font-mono text-[10px] text-zinc-400">
                  {activeRobot.dof} DOF · {(activeRobot.maxReachM * 1000).toFixed(0)} mm · {activeRobot.payloadKg} kg
                </div>
              </div>
              <span className="rounded bg-[#1a1e26] px-1.5 py-0.5 text-[9px] uppercase text-zinc-400">
                {activeRobot.category}
              </span>
            </div>

            {showArmPicker && (
              <div className="space-y-2.5 pt-1">
                {/* URDF / ZIP Import */}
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
                <div
                  onDragOver={(e) => {
                    e.preventDefault();
                    setIsDraggingFile(true);
                  }}
                  onDragLeave={() => setIsDraggingFile(false)}
                  onDrop={(e) => {
                    e.preventDefault();
                    setIsDraggingFile(false);
                    const file = e.dataTransfer.files?.[0];
                    if (file) onUploadFile(file);
                  }}
                  onClick={() => fileInputRef.current?.click()}
                  className={`cursor-pointer rounded border border-dashed p-2.5 text-center transition ${
                    isDraggingFile
                      ? "border-blue-500 bg-blue-500/10"
                      : "border-[#323846] bg-[#101216] hover:border-zinc-500"
                  }`}
                >
                  <div className="flex items-center justify-center gap-1.5 text-[11px] text-zinc-200">
                    <Upload className="h-3.5 w-3.5 text-zinc-400" />
                    <span>Upload .URDF or .ZIP bundle</span>
                  </div>
                </div>

                <div className="flex items-center justify-between text-[10px]">
                  <button
                    type="button"
                    onClick={() => setShowZipHelp((v) => !v)}
                    className="flex items-center gap-1 text-zinc-400 hover:text-zinc-200"
                  >
                    <HelpCircle className="h-3 w-3" />
                    .ZIP layout
                  </button>
                  <button
                    type="button"
                    onClick={() => downloadSampleZip()}
                    className="flex items-center gap-1 text-blue-400 hover:text-blue-300"
                  >
                    <FileArchive className="h-3 w-3" />
                    Sample .ZIP
                  </button>
                </div>

                {showZipHelp && (
                  <pre className="rounded border border-[#272b34] bg-[#0e1014] p-2 font-mono text-[10px] leading-snug text-zinc-300">{`my_robot.zip
├── urdf/my_robot.urdf
└── meshes/*.stl|.obj|.dae`}</pre>
                )}

                {uploadError && (
                  <div className="rounded border border-red-500/40 bg-red-500/10 px-2 py-1 text-[10px] text-red-300">
                    {uploadError}
                  </div>
                )}

                <div className="flex items-center justify-between">
                  <span className="text-[10px] font-medium uppercase tracking-wider text-zinc-500">
                    Library ({robots.length})
                  </span>
                  <div className="flex gap-1">
                    {(
                      [
                        { id: "all", label: "All" },
                        { id: "medical", label: "Med" },
                        { id: "industrial", label: "Ind" },
                        { id: "hobbyist", label: "Hobby" },
                      ] as const
                    ).map((cat) => (
                      <button
                        key={cat.id}
                        onClick={() => setCategoryFilter(cat.id)}
                        className={`rounded-sm px-1.5 py-0.5 text-[10px] ${
                          categoryFilter === cat.id
                            ? "bg-[#252a35] text-white"
                            : "text-zinc-500 hover:text-zinc-300"
                        }`}
                      >
                        {cat.label}
                      </button>
                    ))}
                  </div>
                </div>

                <div className="max-h-48 overflow-y-auto divide-y divide-[#20232c] rounded border border-[#252830] bg-[#101216]">
                  {filteredRobots.map((r) => (
                    <button
                      key={r.id}
                      onClick={() => {
                        onSelectRobot(r);
                        setShowArmPicker(false);
                      }}
                      className={`flex w-full items-center justify-between gap-2 px-2.5 py-1.5 text-left transition ${
                        r.id === activeRobot.id
                          ? "bg-blue-500/15 text-white"
                          : "hover:bg-[#171a21] text-zinc-300"
                      }`}
                    >
                      <div className="flex items-center gap-2 min-w-0">
                        <span
                          className="h-2 w-2 shrink-0 rounded-full"
                          style={{ backgroundColor: r.accentColor }}
                        />
                        <span className="truncate text-[11px]">{r.name}</span>
                      </div>
                      <span className="shrink-0 font-mono text-[10px] text-zinc-400">
                        {r.dof}D · {(r.maxReachM * 1000).toFixed(0)}mm
                      </span>
                    </button>
                  ))}
                </div>
              </div>
            )}
          </div>

          {/* General SE(3) Tool Orientation Controls (Approach Axis + Continuous Tool-Z Rotation) */}
          <div className="p-3 space-y-2.5">
            <div>
              <div className="text-[11px] font-semibold text-zinc-200">
                Tool Orientation (SE(3))
              </div>
              <div className="text-[10px] text-zinc-500">
                Approach cone &amp; axial rotation gizmos update live on tool0 in 3D
              </div>
            </div>

            {/* Approach Direction & Cone */}
            <div className="space-y-2 rounded border border-[#272b34] bg-[#101216] p-2.5">
              <div className="flex items-center justify-between text-[10px]">
                <span className="font-medium text-amber-300">Approach Axis (ẑ_TCP)</span>
                <span className="font-mono text-zinc-400">
                  {task.approach.mode === "any" ? "Unconstrained" : `±${task.approach.maxTiltDeg}° cone`}
                </span>
              </div>

              <div className="grid grid-cols-4 gap-1">
                {(
                  [
                    { id: "any", label: "Any" },
                    { id: "top-down", label: "-Z" },
                    { id: "bottom-up", label: "+Z" },
                    { id: "custom", label: "Custom" },
                    { id: "horizontal-x", label: "+X" },
                    { id: "horizontal-neg-x", label: "-X" },
                    { id: "horizontal-y", label: "+Y" },
                    { id: "horizontal-neg-y", label: "-Y" },
                  ] as const
                ).map((m) => (
                  <button
                    key={m.id}
                    onClick={() => {
                      setApproachMode(m.id);
                      onSelectPresetViz?.("bubbles");
                    }}
                    className={`rounded border py-1 font-mono text-[10px] transition ${
                      task.approach.mode === m.id
                        ? "border-amber-500 bg-amber-500/15 font-semibold text-amber-200"
                        : "border-[#272b34] bg-[#151820] text-zinc-400 hover:text-zinc-200"
                    }`}
                  >
                    {m.label}
                  </button>
                ))}
              </div>

              {task.approach.mode === "custom" && (
                <div className="grid grid-cols-2 gap-2.5 pt-1 border-t border-[#20232c]">
                  <label className="space-y-0.5">
                    <div className="flex justify-between font-mono text-[9px] text-zinc-400">
                      <span>Azimuth φ</span>
                      <span className="text-zinc-200 tabular">{customAzDeg}°</span>
                    </div>
                    <input
                      type="range"
                      min={-180}
                      max={180}
                      step={5}
                      value={customAzDeg}
                      onChange={(e) => updateCustomAxis(Number(e.target.value), customElDeg)}
                      className="w-full"
                    />
                  </label>
                  <label className="space-y-0.5">
                    <div className="flex justify-between font-mono text-[9px] text-zinc-400">
                      <span>Elevation θ</span>
                      <span className="text-zinc-200 tabular">{customElDeg}°</span>
                    </div>
                    <input
                      type="range"
                      min={-90}
                      max={90}
                      step={5}
                      value={customElDeg}
                      onChange={(e) => updateCustomAxis(customAzDeg, Number(e.target.value))}
                      className="w-full"
                    />
                  </label>
                  <div className="col-span-2 font-mono text-[9px] text-zinc-500">
                    â_d = [{task.approach.axis.map((v) => v.toFixed(2)).join(", ")}]
                  </div>
                </div>
              )}

              {task.approach.mode !== "any" && (
                <div className="space-y-1 pt-0.5">
                  <div className="flex justify-between font-mono text-[10px]">
                    <span
                      className="text-zinc-400"
                      title="Maximum allowed angle ∠(ẑ_TCP, â_d) between the tool axis and desired approach vector"
                    >
                      Cone half-angle
                    </span>
                    <span className="text-zinc-200 tabular">±{task.approach.maxTiltDeg}°</span>
                  </div>
                  <input
                    type="range"
                    min={5}
                    max={80}
                    step={5}
                    value={task.approach.maxTiltDeg}
                    onChange={(e) =>
                      onTaskChange({
                        ...task,
                        approach: { ...task.approach, maxTiltDeg: Number(e.target.value) },
                      })
                    }
                    className="w-full"
                  />
                </div>
              )}
            </div>

            {/* Continuous Tool-Z Rotation Rz(Δθz) */}
            <div className="space-y-2 rounded border border-[#272b34] bg-[#101216] p-2.5">
              <div className="flex items-center justify-between font-mono text-[10px]">
                <span
                  className="flex items-center gap-1.5 text-sky-300"
                  title="Continuous uninterrupted rotation Rz(θz) about the tool0 +Z axis with TCP position & axis fixed"
                >
                  <RotateCw className="h-3 w-3" />
                  Continuous Tool-Z Spin (Δθz)
                </span>
                <label className="flex items-center gap-1 text-emerald-400">
                  <span>±</span>
                  <input
                    type="number"
                    min={0}
                    max={360}
                    step={5}
                    value={requiredRzDeg}
                    onChange={(e) => {
                      const v = Math.max(0, Math.min(360, Number(e.target.value) || 0));
                      onTaskChange({ ...task, requiredEeRollDeg: v });
                    }}
                    className="w-12 rounded border border-[#2d323e] bg-[#151820] px-1 py-0.5 text-right font-mono text-[10px] font-semibold text-emerald-300 focus:border-sky-500 focus:outline-none"
                  />
                  <span>°</span>
                </label>
              </div>

              <div className="grid grid-cols-4 gap-1">
                {[0, 90, 180, 360].map((deg) => (
                  <button
                    key={deg}
                    onClick={() => {
                      onTaskChange({ ...task, requiredEeRollDeg: deg });
                      onSelectPresetViz?.("bubbles");
                    }}
                    className={`rounded border py-1 font-mono text-[10px] transition ${
                      requiredRzDeg === deg
                        ? "border-emerald-500 bg-emerald-500/15 font-semibold text-emerald-300"
                        : "border-[#272b34] bg-[#151820] text-zinc-400 hover:text-zinc-200"
                    }`}
                  >
                    {deg === 0 ? "Off" : `±${deg}°`}
                  </button>
                ))}
              </div>

              <input
                type="range"
                min={0}
                max={360}
                step={15}
                value={requiredRzDeg}
                onChange={(e) =>
                  onTaskChange({ ...task, requiredEeRollDeg: Number(e.target.value) })
                }
                className="w-full"
              />

              {flangeLimitText && (
                <div className="font-mono text-[9px] text-zinc-500">
                  {flangeLimitText}
                </div>
              )}
            </div>
          </div>

          {/* Tool Payload & Length */}
          <div className="p-3 space-y-2.5">
            <span className="block text-[11px] font-semibold text-zinc-200">
              End-Effector Tool
            </span>
            <div className="grid grid-cols-2 gap-3">
              <label
                className="space-y-1"
                title="Combined tool + object mass used for rated payload and static gravity torque check τ_g = -Jv^T f_g"
              >
                <div className="flex justify-between font-mono text-[10px] text-zinc-400">
                  <span>Payload</span>
                  <span
                    className={`tabular ${
                      activeRobot.payloadKg > 0 && task.payloadKg > activeRobot.payloadKg
                        ? "font-semibold text-red-400"
                        : "text-zinc-200"
                    }`}
                  >
                    {task.payloadKg.toFixed(1)}
                    {activeRobot.payloadKg > 0 ? ` / ${activeRobot.payloadKg} kg` : " kg"}
                  </span>
                </div>
                <input
                  type="range"
                  min={0}
                  max={15}
                  step={0.1}
                  value={task.payloadKg}
                  onChange={(e) =>
                    onTaskChange({ ...task, payloadKg: Number(e.target.value) })
                  }
                  className="w-full"
                />
              </label>

              <label
                className="space-y-1"
                title="Axial offset along tool0 +Z from mounting flange to TCP"
              >
                <div className="flex justify-between font-mono text-[10px] text-zinc-400">
                  <span>Tool Length</span>
                  <span className="text-zinc-200 tabular">
                    {(mount.tcpOffset[2] * 1000).toFixed(0)} mm
                  </span>
                </div>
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
              </label>
            </div>
            {activeRobot.payloadKg > 0 && task.payloadKg > activeRobot.payloadKg && (
              <div className="rounded border border-red-500/40 bg-red-500/10 px-2 py-1 text-[10px] text-red-300">
                Exceeds {activeRobot.name} rated max payload ({activeRobot.payloadKg} kg) — feasible workspace will be 0 L.
              </div>
            )}
          </div>

          {/* TCP Speed Limits (Independent of 1-Branch) */}
          <div className="p-3 space-y-2.5">
            {(() => {
              const maxJointDegS = activeRobot.activeJoints.reduce(
                (mx, j) => Math.max(mx, Math.round((j.limit?.velocity ?? 2) * RAD2DEG)),
                0
              );
              const reqLin = task.maxCartesianSpeedMs ?? 0;
              const reqAng = task.maxAngularSpeedDegS ?? 0;
              const hasSpeed = reqLin > 0 || reqAng > 0;
              const angOverLimit = maxJointDegS > 0 && reqAng > maxJointDegS;
              return (
                <>
                  <div className="flex items-center justify-between">
                    <div>
                      <div className="text-[11px] font-semibold text-zinc-200">
                        TCP Speed Limits
                      </div>
                      <div className="font-mono text-[9px] text-zinc-500">
                        {maxJointDegS > 0 ? `Arm max joint ω: ${maxJointDegS}°/s` : "Isotropic velocity polytope"}
                      </div>
                    </div>
                    {hasSpeed ? (
                      <button
                        type="button"
                        onClick={() =>
                          onTaskChange({
                            ...task,
                            maxCartesianSpeedMs: 0,
                            maxAngularSpeedDegS: 0,
                          })
                        }
                        className="rounded border border-amber-500/40 bg-amber-500/10 px-2 py-0.5 text-[10px] font-medium text-amber-300 transition hover:bg-amber-500/20"
                      >
                        Reset Off
                      </button>
                    ) : (
                      <span className="rounded border border-[#272b34] bg-[#101216] px-2 py-0.5 text-[10px] text-zinc-500">
                        Off
                      </span>
                    )}
                  </div>

                  <div className="grid grid-cols-2 gap-3">
                    <label
                      className="space-y-1"
                      title="Guaranteed minimum linear TCP speed v_TCP (m/s) achievable in every 3D direction within URDF joint velocity limits"
                    >
                      <div className="flex justify-between font-mono text-[10px] text-zinc-400">
                        <span>Linear v</span>
                        <span className={`tabular ${reqLin > 0 ? "text-amber-300 font-medium" : "text-zinc-200"}`}>
                          {reqLin > 0 ? `${reqLin.toFixed(2)} m/s` : "Off"}
                        </span>
                      </div>
                      <input
                        type="range"
                        min={0}
                        max={2.0}
                        step={0.05}
                        value={reqLin}
                        onChange={(e) =>
                          onTaskChange({
                            ...task,
                            maxCartesianSpeedMs: Number(e.target.value),
                          })
                        }
                        className="w-full"
                      />
                    </label>

                    <label
                      className="space-y-1"
                      title="Guaranteed minimum rotational TCP speed ω_TCP (°/s) achievable in every orientation direction within URDF joint velocity limits"
                    >
                      <div className="flex justify-between font-mono text-[10px] text-zinc-400">
                        <span>Angular ω</span>
                        <span
                          className={`tabular ${
                            angOverLimit
                              ? "font-semibold text-red-400"
                              : reqAng > 0
                              ? "text-amber-300 font-medium"
                              : "text-zinc-200"
                          }`}
                        >
                          {reqAng > 0 ? `${Math.round(reqAng)}°/s` : "Off"}
                        </span>
                      </div>
                      <input
                        type="range"
                        min={0}
                        max={360}
                        step={15}
                        value={reqAng}
                        onChange={(e) =>
                          onTaskChange({
                            ...task,
                            maxAngularSpeedDegS: Number(e.target.value),
                          })
                        }
                        className="w-full"
                      />
                    </label>
                  </div>

                  {angOverLimit && (
                    <div className="rounded border border-red-500/40 bg-red-500/10 px-2 py-1 text-[10px] text-red-300">
                      Requested {Math.round(reqAng)}°/s exceeds {activeRobot.name} max joint speed ({maxJointDegS}°/s) — workspace will be 0 L.
                    </div>
                  )}
                </>
              );
            })()}
          </div>

          {/* Branch Continuity (Single-Branch BFS) */}
          <div className="p-3 space-y-2">
            <div className="flex items-center justify-between">
              <span className="text-[11px] font-semibold text-zinc-200">
                Branch Continuity
              </span>
              <button
                type="button"
                onClick={() => {
                  onTaskChange({
                    ...task,
                    enforceSingleBranch: !task.enforceSingleBranch,
                  });
                  onSelectPresetViz?.("bubbles");
                }}
                title="Grow the feasible volume from one seed configuration via warm-started 6-connected BFS so adjacent points stay on a single continuous IK branch without joint-space discontinuities (shoulder, elbow, wrist, or redundant-joint jumps) or velocity spikes"
                className={`rounded border px-2 py-0.5 text-[10px] font-medium transition ${
                  task.enforceSingleBranch
                    ? "border-emerald-500 bg-emerald-500/15 text-emerald-300"
                    : "border-[#2d323e] bg-[#101216] text-zinc-400 hover:text-zinc-200"
                }`}
              >
                {task.enforceSingleBranch ? "1-Branch: ON" : "1-Branch: OFF"}
              </button>
            </div>

            <div className="text-[10px] leading-snug text-zinc-500">
              {task.enforceSingleBranch
                ? "Single-branch BFS active: enforces joint-space continuity across all joints without configuration jumps or velocity spikes."
                : "Enable 1-Branch to enforce continuous joint-space transitions without branch flips (shoulder, elbow, wrist, or redundant-joint jumps)."}
            </div>
          </div>

          {/* Next Step CTA */}
          <div className="mt-auto p-3">
            <button
              onClick={() => onStepChange("scene")}
              className="flex w-full items-center justify-center gap-1.5 rounded bg-blue-600 py-2 text-[11px] font-medium text-white transition hover:bg-blue-500"
            >
              <span>Next: Target Grid &amp; Scene</span>
              <ArrowRight className="h-3.5 w-3.5" />
            </button>
          </div>
        </div>
      )}

      {/* ==================== STEP 2: SCENE (TARGET GRID, MOUNT & OBSTACLES) ==================== */}
      {activeStep === "scene" && (
        <div className="flex min-h-0 flex-1 flex-col overflow-y-auto divide-y divide-[#222630]">
          {/* Optional Target Grid (Work Zone) — OFF by default; enable to probe a specific box/surface/cylinder */}
          <div className="p-3 space-y-2.5">
            <div className="flex items-center justify-between">
              <div>
                <div className="text-[11px] font-semibold text-zinc-200">
                  Target Grid (Optional)
                </div>
                <div className="text-[10px] text-zinc-500">
                  {task.targetZone.shape === "none"
                    ? "Off — discovering full feasible volume"
                    : "Position, size & orient a specific work zone"}
                </div>
              </div>
              <button
                type="button"
                onClick={() =>
                  onTaskChange({
                    ...task,
                    targetZone: {
                      ...task.targetZone,
                      shape: task.targetZone.shape === "none" ? "box" : "none",
                    },
                  })
                }
                className={`rounded border px-2 py-0.5 text-[10px] font-medium transition ${
                  task.targetZone.shape !== "none"
                    ? "border-sky-500 bg-sky-500/15 text-sky-200"
                    : "border-[#2d323e] bg-[#101216] text-zinc-400 hover:text-zinc-200"
                }`}
              >
                {task.targetZone.shape !== "none" ? "ON" : "OFF"}
              </button>
            </div>

            {task.targetZone.shape !== "none" && (
              <>
                <div className="grid grid-cols-3 gap-1">
                  {(
                    [
                      { id: "box", label: "3D Box" },
                      { id: "surface", label: "2D Surface" },
                      { id: "cylinder", label: "Cylinder" },
                    ] as const
                  ).map((sh) => (
                    <button
                      key={sh.id}
                      type="button"
                      onClick={() => {
                        const prev = task.targetZone.size;
                        const nextSize: Vec3 =
                          sh.id === "cylinder"
                            ? [prev[0], prev[0], Math.max(0.12, prev[2])]
                            : sh.id === "surface"
                            ? [prev[0], prev[1], 0.02]
                            : [prev[0], prev[1], Math.max(0.12, prev[2])];
                        const prevRpy = task.targetZone.rpy ?? [0, 0, 0];
                        const nextRpy: Vec3 =
                          sh.id === "cylinder" ? [prevRpy[0], prevRpy[1], 0] : prevRpy;
                        onTaskChange({
                          ...task,
                          targetZone: {
                            ...task.targetZone,
                            shape: sh.id,
                            size: nextSize,
                            rpy: nextRpy,
                          },
                        });
                      }}
                      className={`rounded border py-1 text-[10px] font-medium transition ${
                        task.targetZone.shape === sh.id
                          ? "border-sky-500 bg-sky-500/15 text-sky-200"
                          : "border-[#272b34] bg-[#101216] text-zinc-400 hover:text-zinc-200"
                      }`}
                    >
                      {sh.label}
                    </button>
                  ))}
                </div>

                {/* Center Position X, Y, Z */}
                <div className="grid grid-cols-3 gap-2">
                  {(["X", "Y", "Z"] as const).map((axis, idx) => (
                    <label key={axis} className="space-y-0.5">
                      <div className="flex justify-between font-mono text-[9px] text-zinc-400">
                        <span>Pos {axis}</span>
                        <span className="text-zinc-200 tabular">{task.targetZone.center[idx].toFixed(2)}m</span>
                      </div>
                      <input
                        type="range"
                        min={idx === 2 ? -0.2 : -0.9}
                        max={idx === 2 ? 1.1 : 0.9}
                        step={0.02}
                        value={task.targetZone.center[idx]}
                        onChange={(e) => {
                          const next: Vec3 = [...task.targetZone.center];
                          next[idx] = Number(e.target.value);
                          onTaskChange({ ...task, targetZone: { ...task.targetZone, center: next } });
                        }}
                        className="w-full"
                      />
                    </label>
                  ))}
                </div>

                {/* Shape-Specific Dimensions */}
                {task.targetZone.shape === "box" && (
                  <div className="grid grid-cols-3 gap-2">
                    {(["Width X", "Depth Y", "Height Z"] as const).map((label, idx) => (
                      <label key={label} className="space-y-0.5">
                        <div className="flex justify-between font-mono text-[9px] text-zinc-400">
                          <span>{label}</span>
                          <span className="text-zinc-200 tabular">
                            {(task.targetZone.size[idx] * 100).toFixed(0)}cm
                          </span>
                        </div>
                        <input
                          type="range"
                          min={0.06}
                          max={1.0}
                          step={0.02}
                          value={task.targetZone.size[idx]}
                          onChange={(e) => {
                            const next: Vec3 = [...task.targetZone.size];
                            next[idx] = Number(e.target.value);
                            onTaskChange({ ...task, targetZone: { ...task.targetZone, size: next } });
                          }}
                          className="w-full"
                        />
                      </label>
                    ))}
                  </div>
                )}

                {task.targetZone.shape === "surface" && (
                  <div className="grid grid-cols-2 gap-2">
                    {(
                      [
                        { label: "Width (X)", idx: 0 },
                        { label: "Depth (Y)", idx: 1 },
                      ] as const
                    ).map(({ label, idx }) => (
                      <label key={label} className="space-y-0.5">
                        <div className="flex justify-between font-mono text-[9px] text-zinc-400">
                          <span>{label}</span>
                          <span className="text-zinc-200 tabular">
                            {(task.targetZone.size[idx] * 100).toFixed(0)}cm
                          </span>
                        </div>
                        <input
                          type="range"
                          min={0.08}
                          max={1.0}
                          step={0.02}
                          value={task.targetZone.size[idx]}
                          onChange={(e) => {
                            const next: Vec3 = [...task.targetZone.size];
                            next[idx] = Number(e.target.value);
                            next[2] = 0.02;
                            onTaskChange({ ...task, targetZone: { ...task.targetZone, size: next } });
                          }}
                          className="w-full"
                        />
                      </label>
                    ))}
                  </div>
                )}

                {task.targetZone.shape === "cylinder" && (
                  <div className="grid grid-cols-2 gap-2">
                    <label className="space-y-0.5">
                      <div className="flex justify-between font-mono text-[9px] text-zinc-400">
                        <span>Diameter Ø</span>
                        <span className="text-zinc-200 tabular">
                          {(task.targetZone.size[0] * 100).toFixed(0)}cm
                        </span>
                      </div>
                      <input
                        type="range"
                        min={0.08}
                        max={1.0}
                        step={0.02}
                        value={task.targetZone.size[0]}
                        onChange={(e) => {
                          const d = Number(e.target.value);
                          onTaskChange({
                            ...task,
                            targetZone: {
                              ...task.targetZone,
                              size: [d, d, task.targetZone.size[2]],
                            },
                          });
                        }}
                        className="w-full"
                      />
                    </label>
                    <label className="space-y-0.5">
                      <div className="flex justify-between font-mono text-[9px] text-zinc-400">
                        <span>Height H</span>
                        <span className="text-zinc-200 tabular">
                          {(task.targetZone.size[2] * 100).toFixed(0)}cm
                        </span>
                      </div>
                      <input
                        type="range"
                        min={0.06}
                        max={1.0}
                        step={0.02}
                        value={task.targetZone.size[2]}
                        onChange={(e) => {
                          const next: Vec3 = [...task.targetZone.size];
                          next[2] = Number(e.target.value);
                          onTaskChange({ ...task, targetZone: { ...task.targetZone, size: next } });
                        }}
                        className="w-full"
                      />
                    </label>
                  </div>
                )}

                {/* Shape-Specific Orientation (Axisymmetric Cylinder uses Tilt X / Tilt Y; Box & Surface use Roll / Pitch / Yaw) */}
                {task.targetZone.shape === "cylinder" ? (
                  <div className="grid grid-cols-2 gap-2">
                    {(["Tilt X", "Tilt Y"] as const).map((ang, idx) => {
                      const rpy = task.targetZone.rpy ?? [0, 0, 0];
                      const deg = Math.round(rpy[idx] * RAD2DEG);
                      return (
                        <label key={ang} className="space-y-0.5">
                          <div className="flex justify-between font-mono text-[9px] text-zinc-400">
                            <span>{ang}</span>
                            <span className="text-sky-300 tabular">{deg}°</span>
                          </div>
                          <input
                            type="range"
                            min={-180}
                            max={180}
                            step={5}
                            value={deg}
                            onChange={(e) => {
                              const next: Vec3 = [...rpy];
                              next[idx] = Number(e.target.value) * DEG2RAD;
                              next[2] = 0;
                              onTaskChange({ ...task, targetZone: { ...task.targetZone, rpy: next } });
                            }}
                            className="w-full"
                          />
                        </label>
                      );
                    })}
                  </div>
                ) : (
                  <div className="grid grid-cols-3 gap-2">
                    {(["Roll", "Pitch", "Yaw"] as const).map((ang, idx) => {
                      const rpy = task.targetZone.rpy ?? [0, 0, 0];
                      const deg = Math.round(rpy[idx] * RAD2DEG);
                      return (
                        <label key={ang} className="space-y-0.5">
                          <div className="flex justify-between font-mono text-[9px] text-zinc-400">
                            <span>{ang}</span>
                            <span className="text-sky-300 tabular">{deg}°</span>
                          </div>
                          <input
                            type="range"
                            min={-180}
                            max={180}
                            step={5}
                            value={deg}
                            onChange={(e) => {
                              const next: Vec3 = [...rpy];
                              next[idx] = Number(e.target.value) * DEG2RAD;
                              onTaskChange({ ...task, targetZone: { ...task.targetZone, rpy: next } });
                            }}
                            className="w-full"
                          />
                        </label>
                      );
                    })}
                  </div>
                )}
              </>
            )}
          </div>

          {/* Workpiece Surface Reach Study (ros-industrial/reach style) */}
          <div className="p-3 space-y-2.5">
            <div className="flex items-center justify-between">
              <div>
                <div className="text-[11px] font-semibold text-zinc-200">
                  Workpiece Reach Study
                </div>
                <div className="text-[10px] text-zinc-500">
                  Score surface normals &amp; vertex heatmap (STL / OBJ)
                </div>
              </div>
              {workpieceResult && (
                <button
                  type="button"
                  onClick={() => onAnalyzeWorkpiece({ clear: true })}
                  className="text-[10px] text-zinc-500 hover:text-red-400"
                >
                  Clear
                </button>
              )}
            </div>

            <div className="grid grid-cols-3 gap-1">
              {(
                [
                  { id: "curved-panel", label: "Curved Panel" },
                  { id: "l-bracket", label: "L-Bracket" },
                  { id: "dome", label: "Scan Dome" },
                ] as const
              ).map((p) => (
                <button
                  key={p.id}
                  type="button"
                  onClick={() => {
                    setWpPreset(p.id);
                    void onAnalyzeWorkpiece({
                      preset_id: p.id,
                      position: [0.48, 0.0, 0.26],
                      rpy: [0, 0, 0],
                      scale: wpScale,
                      target_count: 140,
                    });
                  }}
                  className={`rounded border py-1 text-[10px] font-medium transition ${
                    wpPreset === p.id
                      ? "border-cyan-500 bg-cyan-500/15 text-cyan-200"
                      : "border-[#272b34] bg-[#101216] text-zinc-400 hover:text-zinc-200"
                  }`}
                >
                  {p.label}
                </button>
              ))}
            </div>

            <div className="flex items-start justify-between gap-2 rounded border border-cyan-500/25 bg-[#101216] px-2.5 py-2 text-[10px]">
              <div className="space-y-0.5">
                <div className="flex items-center gap-1.5 font-medium text-cyan-200">
                  <Move className="h-3 w-3 shrink-0" />
                  <span>Drag 3D arrows or rings to place</span>
                </div>
                <div className="font-mono text-[9px] text-zinc-400 tabular">
                  XYZ ({workpiecePose.position[0].toFixed(2)}, {workpiecePose.position[1].toFixed(2)},{" "}
                  {workpiecePose.position[2].toFixed(2)}) m
                </div>
              </div>
              {workpieceResult && (
                <button
                  type="button"
                  onClick={() =>
                    onAnalyzeWorkpiece({
                      preset_id: workpiecePose.presetId || wpPreset,
                      position: [0.48, 0.0, 0.26],
                      rpy: [0, 0, 0],
                      scale: wpScale,
                      target_count: 140,
                    })
                  }
                  className="shrink-0 rounded border border-[#2d323e] bg-[#181b22] px-1.5 py-0.5 text-[9px] text-zinc-300 hover:border-cyan-500/60 hover:text-white"
                >
                  Reset Pose
                </button>
              )}
            </div>

            <label className="block space-y-0.5">
              <div className="flex justify-between font-mono text-[9px] text-zinc-400">
                <span>Scale</span>
                <span className="text-zinc-200 tabular">{wpScale.toFixed(2)}×</span>
              </div>
              <input
                type="range"
                min={0.5}
                max={2.0}
                step={0.05}
                value={wpScale}
                onChange={(e) => setWpScale(Number(e.target.value))}
                onMouseUp={() => {
                  if (workpieceResult) {
                    void onAnalyzeWorkpiece({
                      preset_id: workpiecePose.presetId || wpPreset,
                      position: workpiecePose.position,
                      rpy: workpiecePose.rpy,
                      scale: wpScale,
                      target_count: 140,
                    });
                  }
                }}
                className="w-full"
              />
            </label>

            <input
              ref={workpieceFileRef}
              type="file"
              accept=".stl,.obj"
              className="hidden"
              onChange={async (e) => {
                const file = e.target.files?.[0];
                if (!file) return;
                const buf = await file.arrayBuffer();
                const bytes = new TextDecoder("latin1").decode(buf);
                setWpPreset("custom");
                await onAnalyzeWorkpiece({
                  preset_id: "custom",
                  custom_mesh_bytes: bytes,
                  filename: file.name,
                  position: workpiecePose.position,
                  rpy: workpiecePose.rpy,
                  scale: wpScale,
                  target_count: 140,
                });
                e.target.value = "";
              }}
            />

            <div className="grid grid-cols-2 gap-1.5">
              <button
                type="button"
                disabled={isAnalyzingWorkpiece}
                onClick={() =>
                  onAnalyzeWorkpiece({
                    preset_id: workpieceResult ? workpiecePose.presetId || wpPreset : wpPreset,
                    position: workpiecePose.position,
                    rpy: workpiecePose.rpy,
                    scale: wpScale,
                    target_count: 140,
                  })
                }
                className="flex items-center justify-center gap-1 rounded bg-cyan-600 py-1.5 text-[10px] font-medium text-white transition hover:bg-cyan-500 disabled:opacity-50"
              >
                <RefreshCw className={`h-3 w-3 ${isAnalyzingWorkpiece ? "animate-spin" : ""}`} />
                {isAnalyzingWorkpiece
                  ? "Studying..."
                  : workpieceResult
                  ? "Re-run Study"
                  : "Run Reach Study"}
              </button>
              <button
                type="button"
                disabled={isAnalyzingWorkpiece}
                onClick={() => workpieceFileRef.current?.click()}
                className="flex items-center justify-center gap-1 rounded border border-[#2d323e] bg-[#181b22] py-1.5 text-[10px] text-zinc-200 hover:border-zinc-500 disabled:opacity-50"
              >
                <Upload className="h-3 w-3" /> Upload STL/OBJ
              </button>
            </div>

            {workpieceResult && (
              <div className="space-y-1.5 rounded border border-cyan-500/35 bg-[#101216] p-2 font-mono text-[10px]">
                <div className="flex items-center justify-between">
                  <span className="text-cyan-300 font-semibold">{workpieceResult.name}</span>
                  <span className="text-emerald-400 tabular">
                    {workpieceResult.coverage_pct.toFixed(1)}% covered
                  </span>
                </div>
                <div className="flex items-center justify-between text-[9px] text-zinc-400">
                  <span>Score {workpieceResult.mean_reach_score.toFixed(2)}</span>
                  <span>Clr {(workpieceResult.mean_clearance_m * 1000).toFixed(0)} mm</span>
                  <button
                    type="button"
                    onClick={onExportWorkpiecePly}
                    className="text-cyan-400 hover:text-cyan-300"
                  >
                    Export .PLY
                  </button>
                </div>
              </div>
            )}
          </div>

          {/* Draggable 3D Obstacles */}
          <div className="p-3 space-y-2.5">
            <div className="flex items-center justify-between">
              <div>
                <div className="text-[11px] font-semibold text-zinc-200">
                  Scene Obstacles ({task.obstacles.length})
                </div>
                <div className="text-[10px] text-zinc-500">
                  Add keep-out zones and drag them in 3D
                </div>
              </div>
              {task.obstacles.length > 0 && (
                <button
                  onClick={() => {
                    onSelectObstacle(null);
                    onTaskChange({ ...task, obstacles: [] });
                  }}
                  className="text-[10px] text-zinc-500 hover:text-red-400"
                >
                  Clear all
                </button>
              )}
            </div>

            <label
              className="block space-y-1 rounded border border-[#252830] bg-[#101216] p-2"
              title="Minimum signed Coal surface distance margin required between robot links and scene obstacles"
            >
              <div className="flex justify-between font-mono text-[10px]">
                <span className="text-zinc-300">Clearance Margin</span>
                <span className="text-cyan-300 tabular">
                  {Math.round((task.minClearanceM ?? 0) * 1000)} mm
                </span>
              </div>
              <input
                type="range"
                min={0}
                max={0.15}
                step={0.01}
                value={task.minClearanceM ?? 0}
                onChange={(e) =>
                  onTaskChange({ ...task, minClearanceM: Number(e.target.value) })
                }
                className="w-full"
              />
            </label>

            <div className="grid grid-cols-2 gap-1.5">
              <button
                onClick={() => {
                  const id = "worktable";
                  onTaskChange({
                    ...task,
                    obstacles: [...task.obstacles.filter((o) => o.id !== id), WORKTABLE_OBS],
                  });
                  onSelectObstacle(id);
                }}
                className="flex items-center justify-center gap-1 rounded border border-[#2d323e] bg-[#181b22] py-1.5 text-[10px] text-zinc-200 hover:border-zinc-500"
              >
                <Plus className="h-3 w-3" /> Workbench
              </button>
              <button
                onClick={() => {
                  const id = `wall-${Date.now()}`;
                  onTaskChange({
                    ...task,
                    obstacles: [
                      ...task.obstacles,
                      { id, label: "Rear Wall", kind: "wall", center: [-0.28, 0, 0.5], size: [0.06, 1.4, 1.1] },
                    ],
                  });
                  onSelectObstacle(id);
                }}
                className="flex items-center justify-center gap-1 rounded border border-[#2d323e] bg-[#181b22] py-1.5 text-[10px] text-zinc-200 hover:border-zinc-500"
              >
                <Plus className="h-3 w-3" /> Rear Wall
              </button>
              <button
                onClick={() => {
                  const id = `guard-${Date.now()}`;
                  onTaskChange({
                    ...task,
                    obstacles: [
                      ...task.obstacles,
                      { id, label: "Side Guard", kind: "wall", center: [0.35, 0.34, 0.28], size: [0.65, 0.04, 0.56] },
                    ],
                  });
                  onSelectObstacle(id);
                }}
                className="flex items-center justify-center gap-1 rounded border border-[#2d323e] bg-[#181b22] py-1.5 text-[10px] text-zinc-200 hover:border-zinc-500"
              >
                <Plus className="h-3 w-3" /> Side Guard
              </button>
              <button
                onClick={() => {
                  const id = `hood-${Date.now()}`;
                  onTaskChange({
                    ...task,
                    obstacles: [
                      ...task.obstacles,
                      { id, label: "Overhead Hood", kind: "ceiling", center: [0.35, 0, 0.85], size: [1.1, 1.0, 0.05] },
                    ],
                  });
                  onSelectObstacle(id);
                }}
                className="flex items-center justify-center gap-1 rounded border border-[#2d323e] bg-[#181b22] py-1.5 text-[10px] text-zinc-200 hover:border-zinc-500"
              >
                <Plus className="h-3 w-3" /> Overhead Hood
              </button>
            </div>

            {task.obstacles.length > 0 && (
              <div className="space-y-1">
                {task.obstacles.map((obs) => {
                  const selected = obs.id === selectedObstacleId;
                  return (
                    <div
                      key={obs.id}
                      onClick={() => onSelectObstacle(selected ? null : obs.id)}
                      className={`flex cursor-pointer items-center justify-between rounded border px-2.5 py-1.5 text-[11px] transition ${
                        selected
                          ? "border-blue-500 bg-blue-500/15 text-white"
                          : "border-[#252830] bg-[#101216] text-zinc-300 hover:border-zinc-600"
                      }`}
                    >
                      <div className="flex items-center gap-1.5 min-w-0">
                        <Move className={`h-3 w-3 shrink-0 ${selected ? "text-blue-400" : "text-zinc-500"}`} />
                        <span className="truncate">{obs.label}</span>
                        <span className="font-mono text-[9px] text-zinc-500">
                          ({obs.center[0].toFixed(2)}, {obs.center[1].toFixed(2)}, {obs.center[2].toFixed(2)})
                        </span>
                      </div>
                      <button
                        onClick={(e) => {
                          e.stopPropagation();
                          if (selected) onSelectObstacle(null);
                          onTaskChange({
                            ...task,
                            obstacles: task.obstacles.filter((o) => o.id !== obs.id),
                          });
                        }}
                        className="text-zinc-500 hover:text-red-400"
                      >
                        <Trash2 className="h-3.5 w-3.5" />
                      </button>
                    </div>
                  );
                })}
              </div>
            )}
          </div>

          {/* Robot Base Mount */}
          <div className="p-3 space-y-2.5">
            <span className="block text-[11px] font-semibold text-zinc-200">
              Robot Base Mount
            </span>
            <div className="grid grid-cols-5 gap-1">
              {(["tabletop", "pedestal", "ceiling", "wall", "tilted"] as MountType[]).map((mt) => (
                <button
                  key={mt}
                  onClick={() => applyMountPreset(mt)}
                  className={`rounded border py-1 text-[10px] font-medium capitalize transition ${
                    mount.type === mt
                      ? "border-blue-500 bg-blue-500/15 text-blue-200"
                      : "border-[#272b34] bg-[#101216] text-zinc-400 hover:text-zinc-200"
                  }`}
                >
                  {mt === "tabletop" ? "Table" : mt}
                </button>
              ))}
            </div>
            <div className="grid grid-cols-3 gap-2">
              {(["X", "Y", "Z"] as const).map((axis, idx) => (
                <label key={axis} className="space-y-1">
                  <div className="flex justify-between font-mono text-[10px] text-zinc-400">
                    <span>Base {axis}</span>
                    <span className="text-zinc-200 tabular">{mount.basePosition[idx].toFixed(2)}</span>
                  </div>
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
                </label>
              ))}
            </div>
          </div>

          <div className="mt-auto p-3">
            <button
              onClick={() => {
                onInteractionModeChange("ik");
                onSelectObstacle(null);
                onStepChange("workspace");
              }}
              className="flex w-full items-center justify-center gap-1.5 rounded bg-blue-600 py-2 text-[11px] font-medium text-white transition hover:bg-blue-500"
            >
              <span>Next: Solve &amp; Inspect Workspace</span>
              <ArrowRight className="h-3.5 w-3.5" />
            </button>
          </div>
        </div>
      )}

      {/* ==================== STEP 3: SOLVED WORKSPACE & OPTIMIZER ==================== */}
      {activeStep === "workspace" && (
        <div className="flex min-h-0 flex-1 flex-col overflow-y-auto divide-y divide-[#222630]">
          {/* Hero Feasible Volume Card + Explicit Solve Progress & Completion Status */}
          <div className="p-3 space-y-2.5 bg-[#151820]">
            <div className="flex items-start justify-between gap-2">
              <div className="min-w-0">
                <div className="flex items-center gap-1.5 text-[11px] font-semibold text-zinc-100">
                  <span>Solved Feasible Workspace</span>
                  {workspaceSolved && !isComputing && (
                    <span className="inline-flex items-center gap-1 rounded bg-emerald-500/15 px-1.5 py-0.5 font-mono text-[9px] font-medium text-emerald-300">
                      <CheckCircle2 className="h-2.5 w-2.5" />
                      Done{lastSolveMs !== null ? ` · ${(lastSolveMs / 1000).toFixed(2)}s` : ""}
                    </span>
                  )}
                </div>
                <div className="text-[10px] text-zinc-500">
                  {isComputing
                    ? solveProgress?.phase || "Solving workspace..."
                    : workspaceSolved && solvedVolume
                    ? solvedVolume.shapes[bubbleShape].dimensionsLabel
                    : "Not solved yet for current configuration"}
                </div>
              </div>
              <div
                className={`shrink-0 font-mono text-lg font-semibold tabular ${
                  workspaceSolved && solvedVolume && solvedVolume.shapes[bubbleShape].volumeLiters <= 0
                    ? "text-red-400"
                    : "text-emerald-400"
                }`}
              >
                {workspaceSolved && solvedVolume
                  ? `${solvedVolume.shapes[bubbleShape].volumeLiters} L`
                  : "—"}
              </div>
            </div>

            {workspaceSolved &&
              !isComputing &&
              solvedVolume &&
              solvedVolume.shapes[bubbleShape].volumeLiters <= 0 &&
              bottleneck && (
                <div className="rounded border border-red-500/40 bg-red-500/10 px-2.5 py-1.5 text-[10px] leading-snug text-red-300">
                  {bottleneck}
                </div>
              )}

            {/* Instant What-If Sensitivity: Removable Active Constraint Chips */}
            {(() => {
              const approachShort: Record<ApproachMode, string> = {
                any: "Any",
                "top-down": "-Z",
                "bottom-up": "+Z",
                "horizontal-x": "+X",
                "horizontal-neg-x": "-X",
                "horizontal-y": "+Y",
                "horizontal-neg-y": "-Y",
                custom: "Custom",
              };
              const chips: Array<{
                id: string;
                label: string;
                danger?: boolean;
                onRemove: () => void;
              }> = [];
              if (task.approach.mode !== "any") {
                chips.push({
                  id: "approach",
                  label: `${approachShort[task.approach.mode]} ±${Math.round(task.approach.maxTiltDeg)}°`,
                  onRemove: () =>
                    onTaskChange({
                      ...task,
                      approach: { ...task.approach, mode: "any", axis: [0, 0, -1] },
                    }),
                });
              }
              if (requiredRzDeg > 0) {
                chips.push({
                  id: "spin",
                  label: `Rz ±${Math.round(requiredRzDeg)}°`,
                  onRemove: () => onTaskChange({ ...task, requiredEeRollDeg: 0 }),
                });
              }
              if (task.payloadKg > 0.01) {
                chips.push({
                  id: "payload",
                  label: `${task.payloadKg.toFixed(1)} kg`,
                  danger: activeRobot.payloadKg > 0 && task.payloadKg > activeRobot.payloadKg,
                  onRemove: () => onTaskChange({ ...task, payloadKg: 0 }),
                });
              }
              if ((task.maxCartesianSpeedMs ?? 0) > 0) {
                chips.push({
                  id: "lin-speed",
                  label: `v ≥ ${(task.maxCartesianSpeedMs ?? 0).toFixed(2)} m/s`,
                  onRemove: () => onTaskChange({ ...task, maxCartesianSpeedMs: 0 }),
                });
              }
              if ((task.maxAngularSpeedDegS ?? 0) > 0) {
                chips.push({
                  id: "ang-speed",
                  label: `ω ≥ ${Math.round(task.maxAngularSpeedDegS ?? 0)}°/s`,
                  onRemove: () => onTaskChange({ ...task, maxAngularSpeedDegS: 0 }),
                });
              }
              if (task.enforceSingleBranch) {
                chips.push({
                  id: "branch",
                  label: "1-Branch",
                  onRemove: () => onTaskChange({ ...task, enforceSingleBranch: false }),
                });
              }
              if (task.obstacles.length > 0) {
                chips.push({
                  id: "obstacles",
                  label: `${task.obstacles.length} ${task.obstacles.length === 1 ? "Obstacle" : "Obstacles"}`,
                  onRemove: () => onTaskChange({ ...task, obstacles: [] }),
                });
              }
              if (task.targetZone.shape !== "none") {
                chips.push({
                  id: "target-zone",
                  label: `Target ${task.targetZone.shape}`,
                  onRemove: () =>
                    onTaskChange({
                      ...task,
                      targetZone: { ...task.targetZone, shape: "none" },
                    }),
                });
              }
              return (
                <div className="flex flex-wrap items-center gap-1">
                  {chips.length === 0 ? (
                    <span className="rounded border border-[#252830] bg-[#101216] px-1.5 py-0.5 font-mono text-[9px] text-zinc-500">
                      Unconstrained nominal reach
                    </span>
                  ) : (
                    chips.map((ch) => (
                      <button
                        key={ch.id}
                        type="button"
                        onClick={ch.onRemove}
                        title={`Remove ${ch.label} constraint and re-solve`}
                        className={`inline-flex items-center gap-1 rounded border px-1.5 py-0.5 font-mono text-[9px] transition ${
                          ch.danger
                            ? "border-red-500/60 bg-red-500/15 text-red-200 hover:bg-red-500/25"
                            : "border-[#2e3442] bg-[#101216] text-zinc-300 hover:border-amber-500/60 hover:text-white"
                        }`}
                      >
                        <span>{ch.label}</span>
                        <X className="h-2.5 w-2.5 text-zinc-500" />
                      </button>
                    ))
                  )}
                </div>
              );
            })()}

            {/* Sampling Granularity Selector (Coarse / Standard / Fine / Ultra) */}
            <div className="space-y-1.5 rounded border border-[#272b34] bg-[#101216] p-2">
              <div className="flex items-center justify-between text-[10px]">
                <span
                  className="text-zinc-300"
                  title="Controls 3D Task-Space IK grid spacing, 1-Branch BFS step size, and Surface Nets voxel resolution"
                >
                  Sampling Granularity
                </span>
                <span className="font-mono text-[10px] text-zinc-400 tabular">
                  {workspaceSolved && solvedSampleCount > 0
                    ? `${solvedSampleCount.toLocaleString()} pts`
                    : `~${sampleCount.toLocaleString()} target`}
                </span>
              </div>
              <div className="grid grid-cols-4 gap-1">
                {(
                  [
                    { count: 500, label: "Coarse", hint: "Fast preview (~400-550 pts, ~0.2s)" },
                    { count: 1400, label: "Standard", hint: "Balanced default (~1.2k-1.5k pts, ~0.6s)" },
                    { count: 3000, label: "Fine", hint: "High detail (~2.5k-3.2k pts, ~1.4s)" },
                    { count: 5000, label: "Ultra", hint: "Dense CAD surface (~4.5k-5.5k pts, ~2.5s)" },
                  ] as const
                ).map((opt) => (
                  <button
                    key={opt.count}
                    type="button"
                    disabled={isComputing}
                    title={opt.hint}
                    onClick={() => onSampleCountChange(opt.count)}
                    className={`rounded border py-1 text-[10px] font-medium transition disabled:opacity-50 ${
                      sampleCount === opt.count
                        ? "border-sky-500 bg-sky-500/15 text-sky-200"
                        : "border-[#272b34] bg-[#151820] text-zinc-400 hover:border-zinc-500 hover:text-zinc-200"
                    }`}
                  >
                    {opt.label}
                  </button>
                ))}
              </div>
            </div>

            {/* Live Solve Progress Bar OR Re-Solve Action */}
            {isComputing ? (
              <div className="space-y-1.5 rounded border border-sky-500/40 bg-[#101216] p-2.5">
                <div className="flex items-center justify-between font-mono text-[10px]">
                  <span className="text-sky-300">Solving kinematics &amp; volume...</span>
                  <span className="font-semibold text-white tabular">
                    {Math.round(solveProgress?.progress_pct ?? 5)}%
                  </span>
                </div>
                <div className="h-2 w-full overflow-hidden rounded-full bg-[#222630]">
                  <div
                    className="h-full rounded-full bg-gradient-to-r from-sky-500 to-emerald-400 transition-all duration-150"
                    style={{
                      width: `${Math.max(5, Math.min(100, solveProgress?.progress_pct ?? 8))}%`,
                    }}
                  />
                </div>
                <div className="flex items-center justify-between font-mono text-[9px] text-zinc-400">
                  <span className="truncate">{solveProgress?.phase || "Running Pinocchio + TRAC-IK"}</span>
                  {solveProgress && solveProgress.samples_total > 0 && (
                    <span className="shrink-0 tabular">
                      {solveProgress.samples_done}/{solveProgress.samples_total}
                    </span>
                  )}
                </div>
              </div>
            ) : (
              <button
                type="button"
                onClick={onSolveWorkspace}
                className={`flex w-full items-center justify-center gap-1.5 rounded py-1.5 text-[11px] font-medium transition ${
                  workspaceSolved
                    ? "border border-[#2d323e] bg-[#1a1d24] text-zinc-200 hover:border-zinc-500"
                    : "bg-blue-600 text-white hover:bg-blue-500"
                }`}
              >
                <RefreshCw className="h-3.5 w-3.5" />
                <span>{workspaceSolved ? "Re-Solve Workspace" : "Solve Workspace Now"}</span>
              </button>
            )}

            {/* Continuous Reachable Volume Solution Replay */}
            <div className="space-y-2 rounded border border-[#272b34] bg-[#101216] p-2.5">
              <div className="flex items-center justify-between">
                <div>
                  <div className="text-[10px] font-semibold text-zinc-200">
                    Solution Replay ({volumeTours.length}{" "}
                    {volumeTours.length === 1 ? "Continuous Volume" : "Continuous Volumes"})
                  </div>
                  <div className="text-[9px] text-zinc-500">
                    Animate the arm reaching sampled points in each continuous volume
                  </div>
                </div>
              </div>

              {volumeTours.length > 1 && (
                <div className="flex flex-wrap gap-1">
                  <button
                    type="button"
                    onClick={() => onSelectReplayVolume(-1)}
                    className={`rounded-sm px-1.5 py-0.5 font-mono text-[9px] transition ${
                      selectedReplayVolume === -1
                        ? "bg-emerald-500/20 font-semibold text-emerald-300"
                        : "bg-[#181b22] text-zinc-400 hover:text-zinc-200"
                    }`}
                  >
                    All ({volumeTours.length})
                  </button>
                  {volumeTours.map((vt, idx) => (
                    <button
                      key={vt.volume_id}
                      type="button"
                      onClick={() => onSelectReplayVolume(idx)}
                      className={`rounded-sm px-1.5 py-0.5 font-mono text-[9px] transition ${
                        selectedReplayVolume === idx
                          ? "bg-emerald-500/20 font-semibold text-emerald-300"
                          : "bg-[#181b22] text-zinc-400 hover:text-zinc-200"
                      }`}
                    >
                      Vol #{vt.volume_id} ({vt.tour_points}p)
                    </button>
                  ))}
                </div>
              )}

              <button
                type="button"
                disabled={!workspaceSolved || isComputing || volumeTours.length === 0}
                onClick={onToggleReplay}
                className={`flex w-full items-center justify-center gap-1.5 rounded border py-1.5 text-[11px] font-medium transition disabled:cursor-not-allowed disabled:opacity-40 ${
                  replayStatus?.playing
                    ? "border-red-500/70 bg-red-500/15 text-red-200 hover:bg-red-500/25"
                    : "border-emerald-500/60 bg-emerald-500/15 text-emerald-200 hover:bg-emerald-500/25"
                }`}
              >
                {replayStatus?.playing ? (
                  <>
                    <Square className="h-3 w-3 fill-current" />
                    <span>
                      Stop Replay ({replayStatus.volume_label || "Playing"} ·{" "}
                      {replayStatus.current_point}/{replayStatus.total_points})
                    </span>
                  </>
                ) : (
                  <>
                    <Play className="h-3.5 w-3.5 fill-current" />
                    <span>Replay Robot Solutions</span>
                  </>
                )}
              </button>
            </div>

            {/* Single Clean Reliability Slider (0-100%) */}
            <div
              className="space-y-1.5 rounded border border-[#272b34] bg-[#101216] p-2.5"
              title="Iso-reachability density ρ(p): minimum percentage of local SE(3) task poses that must pass all constraints"
            >
              <div className="flex items-center justify-between text-[10px]">
                <span className="text-zinc-300">Reliability Threshold</span>
                <span className="font-mono font-semibold text-sky-300 tabular">
                  ≥ {minReachabilityPct}% feasible
                </span>
              </div>

              <input
                type="range"
                min={0}
                max={100}
                step={5}
                value={minReachabilityPct}
                onChange={(e) => {
                  onMinReachabilityChange(Number(e.target.value));
                  onSelectPresetViz?.("bubbles");
                }}
                className="w-full"
              />

              <div className="flex justify-between text-[9px] text-zinc-500">
                <span>Loose (0%)</span>
                <span>Balanced (50%)</span>
                <span>Core (80%)</span>
                <span>Guaranteed (100%)</span>
              </div>

              {/* Volume vs Reliability Sparkline */}
              {solvedVolume && solvedVolume.volumeCurve.length > 0 && (() => {
                const maxV = Math.max(1, ...solvedVolume.volumeCurve.map((c) => c.volumeLiters));
                return (
                  <div className="pt-1.5 grid grid-cols-7 items-end gap-1 h-9">
                    {solvedVolume.volumeCurve.map((pt) => {
                      const hPct = Math.max(8, Math.round((pt.volumeLiters / maxV) * 100));
                      const active = Math.abs(pt.thresholdPct - minReachabilityPct) <= 5;
                      return (
                        <button
                          key={pt.thresholdPct}
                          onClick={() => {
                            onMinReachabilityChange(pt.thresholdPct);
                            onSelectPresetViz?.("bubbles");
                          }}
                          title={`ρ(p) ≥ ${pt.thresholdPct}% → ${pt.volumeLiters} L`}
                          className="flex h-full flex-col items-center justify-end gap-0.5"
                        >
                          <div
                            style={{ height: `${hPct}%` }}
                            className={`w-full rounded-t-xs transition ${
                              active ? "bg-emerald-400" : "bg-sky-500/45 hover:bg-sky-400/70"
                            }`}
                          />
                          <span className="font-mono text-[8px] text-zinc-500">
                            {pt.thresholdPct}%
                          </span>
                        </button>
                      );
                    })}
                  </div>
                );
              })()}
            </div>

            {/* Envelope Geometry Selector */}
            <div className="space-y-1.5">
              <span className="block text-[10px] font-medium uppercase tracking-wider text-zinc-500">
                Envelope Shape
              </span>
              <div className="grid grid-cols-5 gap-1">
                {(
                  [
                    { id: "organic", label: "Iso-Surf" },
                    { id: "sphere", label: "Sphere" },
                    { id: "ellipsoid", label: "Ellips." },
                    { id: "cylinder", label: "Cyl." },
                    { id: "cuboid", label: "Cuboid" },
                  ] as const
                ).map((sh) => {
                  const vol = solvedVolume?.shapes[sh.id]?.volumeLiters;
                  return (
                    <button
                      key={sh.id}
                      onClick={() => {
                        onBubbleShapeChange(sh.id);
                        onSelectPresetViz?.("bubbles");
                      }}
                      className={`rounded border px-1 py-1 text-center transition ${
                        bubbleShape === sh.id
                          ? "border-emerald-500 bg-emerald-500/15 text-emerald-200"
                          : "border-[#272b34] bg-[#101216] text-zinc-400 hover:text-zinc-200"
                      }`}
                    >
                      <div className="text-[10px] font-medium">{sh.label}</div>
                      {typeof vol === "number" && (
                        <div className="font-mono text-[9px] text-zinc-400 tabular">{vol}L</div>
                      )}
                    </button>
                  );
                })}
              </div>
            </div>
          </div>

          {/* Progressive Disclosure: Formal Engineering & Math Parameters */}
          <div className="p-3 space-y-2">
            <button
              type="button"
              onClick={() => setShowMathDetails((v) => !v)}
              className="flex w-full items-center justify-between text-left text-[11px] font-medium text-zinc-300 hover:text-white"
            >
              <span className="flex items-center gap-1.5">
                <Sliders className="h-3.5 w-3.5 text-zinc-500" />
                Engineering &amp; SE(3) Math Controls
              </span>
              {showMathDetails ? <ChevronDown className="h-3.5 w-3.5" /> : <ChevronRight className="h-3.5 w-3.5" />}
            </button>

            {showMathDetails && (
              <div className="space-y-2.5 rounded border border-[#252830] bg-[#101216] p-2.5 text-[10px]">
                <label className="block space-y-1">
                  <div className="flex justify-between font-mono text-zinc-400">
                    <span>Min Yoshikawa w / w_max</span>
                    <span className="text-zinc-200">{Math.round(task.minManipulability * 100)}%</span>
                  </div>
                  <input
                    type="range"
                    min={0.04}
                    max={0.35}
                    step={0.02}
                    value={task.minManipulability}
                    onChange={(e) =>
                      onTaskChange({ ...task, minManipulability: Number(e.target.value) })
                    }
                    className="w-full"
                  />
                </label>

                <label className="block space-y-1">
                  <div className="flex justify-between font-mono text-zinc-400">
                    <span>Gravity Torque Safety Factor</span>
                    <span className="text-zinc-200">{task.torqueSafetyFactor.toFixed(2)}×</span>
                  </div>
                  <input
                    type="range"
                    min={1.0}
                    max={2.0}
                    step={0.05}
                    value={task.torqueSafetyFactor}
                    onChange={(e) =>
                      onTaskChange({ ...task, torqueSafetyFactor: Number(e.target.value) })
                    }
                    className="w-full"
                  />
                </label>

                <div className="border-t border-[#222630] pt-2 font-mono text-[9px] leading-relaxed text-zinc-500">
                  <div>Frame: ROS Z-up world · tool0 approach axis ẑ_TCP</div>
                  <div>Axial spin: Rz(Δθz) = ±{requiredRzDeg}° about ẑ_TCP</div>
                  <div>Envelope: {"{ p ∈ ℝ³ | ρ(p) ≥ "}{minReachabilityPct}%{" }"}</div>
                  <div>Torque: τ_g = −Jv(q)ᵀ f_g · w = √det(Jv Jvᵀ)</div>
                  <div>
                    Velocity: q̇ = J_W⁺ ẋ · v≥{(task.maxCartesianSpeedMs ?? 0).toFixed(2)} m/s, ω≥
                    {Math.round(task.maxAngularSpeedDegS ?? 0)}°/s
                    {task.enforceSingleBranch ? " · 1-Branch BFS" : ""}
                  </div>
                </div>
              </div>
            )}
          </div>

          {/* Inverse Reachability Map (RM4D-inspired Base Placement Heatmap) */}
          {(() => {
            const targetLabel = workpieceResult
              ? workpieceResult.name
              : task.targetZone.shape !== "none"
              ? "Target Grid"
              : "default front work zone";
            return (
              <div className="p-3 space-y-2">
                <div className="flex items-center justify-between">
                  <div>
                    <div className="text-[11px] font-semibold text-zinc-200">
                      Base Placement Map (IRM)
                    </div>
                    <div className="text-[10px] text-zinc-500">
                      Finds the best floor (X, Y) spot to mount the robot base for{" "}
                      <span className="text-zinc-300">{targetLabel}</span>.
                    </div>
                  </div>
                  {basePlacementResult && (
                    <button
                      type="button"
                      onClick={() => onComputeBasePlacement(true)}
                      className="text-[10px] text-zinc-500 hover:text-red-400"
                    >
                      Hide
                    </button>
                  )}
                </div>

                <button
                  type="button"
                  disabled={isComputingBaseMap}
                  onClick={() => onComputeBasePlacement(false)}
                  className="flex w-full items-center justify-center gap-1.5 rounded border border-cyan-500/50 bg-cyan-500/15 py-1.5 text-[11px] font-medium text-cyan-200 transition hover:bg-cyan-500/25 disabled:opacity-50"
                >
                  <MapPin className={`h-3.5 w-3.5 ${isComputingBaseMap ? "animate-pulse" : ""}`} />
                  <span>{isComputingBaseMap ? "Computing IRM..." : "Compute Base Heatmap"}</span>
                </button>

                {basePlacementResult && (
                  <div className="space-y-1.5 rounded border border-cyan-500/35 bg-[#101216] p-2.5 text-[10px]">
                    <div className="flex items-center justify-between font-mono">
                      <span className="font-semibold text-cyan-200">
                        Optimal Robot Base: ({Number(basePlacementResult.best_position[0]).toFixed(2)},{" "}
                        {Number(basePlacementResult.best_position[1]).toFixed(2)}) m
                      </span>
                      <span className="text-emerald-400 tabular">
                        {basePlacementResult.best_coverage_pct.toFixed(0)}%
                        {basePlacementResult.gain_pct > 0.5
                          ? ` (+${basePlacementResult.gain_pct.toFixed(0)}%)`
                          : ""}
                      </span>
                    </div>
                    <p className="text-[10px] leading-snug text-zinc-400">
                      {basePlacementResult.gain_pct > 0.5
                        ? `Improves reach over ${targetLabel} from ${basePlacementResult.current_coverage_pct.toFixed(0)}% → ${basePlacementResult.best_coverage_pct.toFixed(0)}% (quality ${basePlacementResult.best_score.toFixed(0)}/100).`
                        : `Reaches ${basePlacementResult.best_coverage_pct.toFixed(0)}% of ${targetLabel} with higher dexterity/torque margin (quality ${basePlacementResult.best_score.toFixed(0)}/100; current base: ${basePlacementResult.current_coverage_pct.toFixed(0)}%).`}
                    </p>
                    <button
                      type="button"
                      onClick={onApplyOptimalBase}
                      className="w-full rounded bg-cyan-600 py-1 font-sans text-[10px] font-medium text-white transition hover:bg-cyan-500"
                    >
                      Move Robot Base Here
                    </button>
                  </div>
                )}
              </div>
            );
          })()}

          {/* Collapsible Mount & Arm Optimizer */}
          <div className="p-3 space-y-2">
            <button
              type="button"
              onClick={() => setShowOptimizer((v) => !v)}
              className="flex w-full items-center justify-between text-left text-[11px] font-medium text-zinc-300 hover:text-white"
            >
              <span className="flex items-center gap-1.5">
                <RefreshCw className={`h-3.5 w-3.5 text-zinc-500 ${isEnvisioning ? "animate-spin" : ""}`} />
                Better Mounts &amp; Arms
              </span>
              {showOptimizer ? <ChevronDown className="h-3.5 w-3.5" /> : <ChevronRight className="h-3.5 w-3.5" />}
            </button>

            {showOptimizer && (
              <div className="space-y-2 pt-1">
                <div className="flex items-center justify-between gap-2">
                  <div className="grid flex-1 grid-cols-3 gap-1 rounded bg-[#101216] p-0.5">
                    {(
                      [
                        { id: "all", label: "All" },
                        { id: "current-arm", label: "This Arm" },
                        { id: "other-arms", label: "Other" },
                      ] as const
                    ).map((f) => (
                      <button
                        key={f.id}
                        onClick={() => setEnvisionFilter(f.id)}
                        className={`rounded-sm py-1 text-[10px] font-medium transition ${
                          envisionFilter === f.id
                            ? "bg-[#252a35] text-white"
                            : "text-zinc-500 hover:text-zinc-300"
                        }`}
                      >
                        {f.label}
                      </button>
                    ))}
                  </div>
                  <button
                    onClick={onRunEnvision}
                    disabled={isEnvisioning}
                    className="rounded border border-[#2d323e] bg-[#1a1d24] px-2 py-1 text-[10px] text-zinc-200 hover:border-zinc-500 disabled:opacity-50"
                  >
                    {isEnvisioning ? "..." : "Run"}
                  </button>
                </div>

                <div className="divide-y divide-[#222630] rounded border border-[#252830] bg-[#101216]">
                  {filteredCandidates.length === 0 ? (
                    <div className="p-3 text-center">
                      <button
                        type="button"
                        disabled={isEnvisioning}
                        onClick={onRunEnvision}
                        className="inline-flex items-center gap-1.5 rounded bg-[#222630] px-2.5 py-1 text-[10px] font-medium text-zinc-100 hover:bg-blue-600 disabled:opacity-50"
                      >
                        <RefreshCw className={`h-3 w-3 ${isEnvisioning ? "animate-spin" : ""}`} />
                        {isEnvisioning ? "Evaluating..." : "Find Better Mounts & Arms"}
                      </button>
                    </div>
                  ) : (
                    filteredCandidates.slice(0, 6).map((c, idx) => {
                      const isGhosting = ghostCandidateId === c.id;
                      return (
                        <div
                          key={c.id}
                          className={`p-2 transition ${isGhosting ? "bg-blue-500/10" : "hover:bg-[#171a21]"}`}
                        >
                          <div className="flex items-start justify-between gap-2">
                            <div className="min-w-0">
                              <div className="truncate text-[11px] font-medium text-zinc-100">
                                <span className="mr-1 font-mono text-[10px] text-zinc-500">#{idx + 1}</span>
                                {c.title}
                              </div>
                              <div className="truncate text-[9px] text-zinc-500">{c.subtitle}</div>
                            </div>
                            <div className="shrink-0 font-mono text-[11px] font-semibold text-emerald-400 tabular">
                              {c.targetCoveragePct}%
                            </div>
                          </div>

                          <div className="mt-1.5 flex items-center justify-end gap-1">
                            <button
                              onClick={() => onApplyCandidate(c)}
                              className="flex items-center gap-1 rounded bg-[#252a35] px-2 py-0.5 text-[10px] font-medium text-white hover:bg-blue-600"
                            >
                              <Check className="h-3 w-3" />
                              Apply
                            </button>
                          </div>
                        </div>
                      );
                    })
                  )}
                </div>
              </div>
            )}
          </div>
        </div>
      )}
    </aside>
  );
}
