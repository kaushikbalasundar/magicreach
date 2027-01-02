"use client";

import React, { useState } from "react";
import {
  AlertTriangle,
  Box,
  Camera,
  Check,
  CheckCircle2,
  ChevronDown,
  Crosshair,
  Grid3x3,
  Keyboard,
  Layers,
  Orbit,
  Play,
  RotateCcw,
  ScatterChart,
  Sliders,
  Square,
  X,
} from "lucide-react";
import type { RosReplayStatus, RosSolveProgress } from "@/lib/ros/client";
import type { SidebarStep } from "./LeftSidebar";
import {
  RAD2DEG,
  type BubbleShape,
  type IKSolution,
  type RobotModel,
  type SolvedWorkspaceVolume,
  type WorkspaceAnalysisResult,
} from "@/lib/kinematics";
import type { CameraPreset, InteractionMode, PointColorMode, SliceAxis } from "./ZenohViewport";

interface ViewportOverlayProps {
  robot: RobotModel;
  jointAngles: number[];
  onJointChange: (index: number, valueRad: number) => void;
  onResetPose: () => void;
  showIsoSurface: boolean;
  onToggleIsoSurface: () => void;
  showReachEnvelope: boolean;
  onToggleReachEnvelope: () => void;
  showPoints: boolean;
  onTogglePoints: () => void;
  pointColorMode: PointColorMode;
  onPointColorModeChange: (m: PointColorMode) => void;
  showFloorGrid: boolean;
  onToggleFloorGrid: () => void;
  showTargetGrid: boolean;
  onToggleTargetGrid: () => void;
  hasTargetGrid: boolean;
  showBaseGrid: boolean;
  onToggleBaseGrid: () => void;
  hasBaseGrid: boolean;
  showWorkpiece: boolean;
  onToggleWorkpiece: () => void;
  hasWorkpiece: boolean;
  showGizmos: boolean;
  onToggleGizmos: () => void;
  showSingularities: boolean;
  onToggleSingularities: () => void;
  showObstacles: boolean;
  onToggleObstacles: () => void;
  onShowAllLayers: () => void;
  onRobotOnlyLayers: () => void;
  bubbleShape: BubbleShape;
  onBubbleShapeChange: (s: BubbleShape) => void;
  solvedVolume: SolvedWorkspaceVolume | null;
  sliceAxis: SliceAxis;
  onSliceAxisChange: (a: SliceAxis) => void;
  slicePosition: number;
  onSlicePositionChange: (v: number) => void;
  clickToIkEnabled: boolean;
  onToggleClickToIk: () => void;
  interactionMode: InteractionMode;
  onInteractionModeChange: (m: InteractionMode) => void;
  lastIk: IKSolution | null;
  liveCollisionLabel?: string | null;
  analysis: WorkspaceAnalysisResult | null;
  isComputing: boolean;
  workspaceSolved: boolean;
  activeStep: SidebarStep;
  solveProgress: RosSolveProgress | null;
  showSolvedBanner: boolean;
  lastSolveMs: number | null;
  replayStatus: RosReplayStatus | null;
  waypointNotice?: string | null;
  onGoToSolveStep: () => void;
  onStopReplay: () => void;
  onCameraPreset: (preset: CameraPreset) => void;
  onCaptureSnapshot: () => Promise<boolean>;
  showShortcuts: boolean;
  onToggleShortcuts: () => void;
}

const POINT_COLOR_MODES: Array<{ id: PointColorMode; label: string }> = [
  { id: "useful", label: "Feasible" },
  { id: "reach_score", label: "Reach Score" },
  { id: "clearance", label: "Clearance" },
  { id: "manipulability", label: "Dexterity" },
  { id: "torque", label: "Torque" },
  { id: "velocity", label: "Speed" },
];

export function ViewportOverlay({
  robot,
  jointAngles,
  onJointChange,
  onResetPose,
  showIsoSurface,
  onToggleIsoSurface,
  showReachEnvelope,
  onToggleReachEnvelope,
  showPoints,
  onTogglePoints,
  pointColorMode,
  onPointColorModeChange,
  showFloorGrid,
  onToggleFloorGrid,
  showTargetGrid,
  onToggleTargetGrid,
  hasTargetGrid,
  showBaseGrid,
  onToggleBaseGrid,
  hasBaseGrid,
  showWorkpiece,
  onToggleWorkpiece,
  hasWorkpiece,
  showGizmos,
  onToggleGizmos,
  showSingularities,
  onToggleSingularities,
  showObstacles,
  onToggleObstacles,
  onShowAllLayers,
  onRobotOnlyLayers,
  bubbleShape,
  solvedVolume,
  sliceAxis,
  onSliceAxisChange,
  slicePosition,
  onSlicePositionChange,
  clickToIkEnabled,
  onToggleClickToIk,
  onInteractionModeChange,
  lastIk,
  liveCollisionLabel,
  analysis,
  isComputing,
  workspaceSolved,
  activeStep,
  solveProgress,
  showSolvedBanner,
  lastSolveMs,
  replayStatus,
  waypointNotice,
  onGoToSolveStep,
  onStopReplay,
  onCameraPreset,
  onCaptureSnapshot,
  showShortcuts,
  onToggleShortcuts,
}: ViewportOverlayProps) {
  const [showJoints, setShowJoints] = useState(false);
  const [showLayersMenu, setShowLayersMenu] = useState(false);
  const [savedSnap, setSavedSnap] = useState(false);

  const hasSpinConstraint = (analysis?.task.requiredEeRollDeg ?? 0) > 0;
  const activePointColorModes = hasSpinConstraint
    ? [...POINT_COLOR_MODES, { id: "roll" as PointColorMode, label: "Spin Δθz" }]
    : POINT_COLOR_MODES;

  const layerItems: Array<{
    key: string;
    label: string;
    checked: boolean;
    onToggle: () => void;
    dotColor: string;
  }> = [
    { key: "iso", label: "Iso-Surface", checked: showIsoSurface, onToggle: onToggleIsoSurface, dotColor: "bg-emerald-500" },
    { key: "reach", label: "Max Reach Shell", checked: showReachEnvelope, onToggle: onToggleReachEnvelope, dotColor: "bg-amber-400" },
    { key: "points", label: "Sampled Points", checked: showPoints, onToggle: onTogglePoints, dotColor: "bg-sky-400" },
    { key: "sing", label: "Singularities (Red/Orange Dots)", checked: showSingularities, onToggle: onToggleSingularities, dotColor: "bg-rose-500" },
    { key: "floor", label: "Floor Grid", checked: showFloorGrid, onToggle: onToggleFloorGrid, dotColor: "bg-zinc-400" },
    { key: "target", label: "Target Grid", checked: showTargetGrid, onToggle: onToggleTargetGrid, dotColor: "bg-blue-400" },
    { key: "irm", label: "Base Heatmap Grid (IRM)", checked: showBaseGrid, onToggle: onToggleBaseGrid, dotColor: "bg-teal-400" },
    { key: "wp", label: "Workpiece Reach Study", checked: showWorkpiece, onToggle: onToggleWorkpiece, dotColor: "bg-cyan-400" },
    { key: "gizmos", label: "Tool Gizmos", checked: showGizmos, onToggle: onToggleGizmos, dotColor: "bg-yellow-400" },
    { key: "obs", label: "Obstacles", checked: showObstacles, onToggle: onToggleObstacles, dotColor: "bg-orange-400" },
  ];

  return (
    <>
      {/* Top viewport independent layer controls */}
      <div className="pointer-events-none absolute top-3 left-3 right-3 z-10 flex flex-wrap items-center justify-between gap-2">
        <div className="pointer-events-auto relative flex flex-wrap items-center gap-1">
          <button
            onClick={onToggleIsoSurface}
            title="Show/hide feasible workspace iso-surface & inscribed shape"
            className={`flex items-center gap-1.5 rounded border px-2.5 py-1 text-[11px] font-medium transition ${
              showIsoSurface
                ? "border-emerald-500/70 bg-emerald-500/15 text-emerald-200"
                : "border-[#272b34] bg-[#13151a]/95 text-zinc-500 hover:text-zinc-200"
            }`}
          >
            <Box className="h-3.5 w-3.5" />
            Iso-Surface
          </button>

          <button
            onClick={onToggleReachEnvelope}
            title="Show/hide continuous outer maximum-reach shell (M)"
            className={`flex items-center gap-1.5 rounded border px-2.5 py-1 text-[11px] font-medium transition ${
              showReachEnvelope
                ? "border-amber-500/70 bg-amber-500/15 text-amber-200"
                : "border-[#272b34] bg-[#13151a]/95 text-zinc-500 hover:text-zinc-200"
            }`}
          >
            <Orbit className="h-3.5 w-3.5" />
            Max Reach
          </button>

          <button
            onClick={onTogglePoints}
            title="Show/hide raw sampled point cloud"
            className={`flex items-center gap-1.5 rounded border px-2.5 py-1 text-[11px] font-medium transition ${
              showPoints
                ? "border-sky-500/70 bg-sky-500/15 text-sky-200"
                : "border-[#272b34] bg-[#13151a]/95 text-zinc-500 hover:text-zinc-200"
            }`}
          >
            <ScatterChart className="h-3.5 w-3.5" />
            Points
          </button>

          <button
            onClick={onToggleFloorGrid}
            title="Show/hide floor reference grid"
            className={`flex items-center gap-1.5 rounded border px-2.5 py-1 text-[11px] font-medium transition ${
              showFloorGrid
                ? "border-zinc-500/70 bg-[#252a35] text-zinc-100"
                : "border-[#272b34] bg-[#13151a]/95 text-zinc-500 hover:text-zinc-200"
            }`}
          >
            <Grid3x3 className="h-3.5 w-3.5" />
            Grid
          </button>

          {hasTargetGrid && (
            <button
              onClick={onToggleTargetGrid}
              title="Show/hide Step 2 Target Grid zone"
              className={`flex items-center gap-1.5 rounded border px-2 py-1 text-[11px] font-medium transition ${
                showTargetGrid
                  ? "border-blue-500/70 bg-blue-500/15 text-blue-200"
                  : "border-[#272b34] bg-[#13151a]/95 text-zinc-500 hover:text-zinc-200"
              }`}
            >
              Target Grid
            </button>
          )}

          {hasBaseGrid && (
            <button
              onClick={onToggleBaseGrid}
              title="Show/hide RM4D base placement floor heatmap"
              className={`flex items-center gap-1.5 rounded border px-2 py-1 text-[11px] font-medium transition ${
                showBaseGrid
                  ? "border-teal-500/70 bg-teal-500/15 text-teal-200"
                  : "border-[#272b34] bg-[#13151a]/95 text-zinc-500 hover:text-zinc-200"
              }`}
            >
              IRM Grid
            </button>
          )}

          {hasWorkpiece && (
            <button
              onClick={onToggleWorkpiece}
              title="Show/hide workpiece heatmap and 3D drag gizmo"
              className={`flex items-center gap-1.5 rounded border px-2 py-1 text-[11px] font-medium transition ${
                showWorkpiece
                  ? "border-cyan-500/70 bg-cyan-500/15 text-cyan-200"
                  : "border-[#272b34] bg-[#13151a]/95 text-zinc-500 hover:text-zinc-200"
              }`}
            >
              Workpiece
            </button>
          )}

          <button
            onClick={() => setShowLayersMenu((v) => !v)}
            title="Toggle any 3D viewport layer independently"
            className={`flex items-center gap-1 rounded border px-2 py-1 text-[11px] font-medium transition ${
              showLayersMenu
                ? "border-blue-500/70 bg-blue-500/15 text-blue-200"
                : "border-[#272b34] bg-[#13151a]/95 text-zinc-300 hover:text-white"
            }`}
          >
            <Layers className="h-3.5 w-3.5" />
            Layers
            <ChevronDown className="h-3 w-3" />
          </button>

          {showLayersMenu && (
            <div className="absolute top-full left-0 mt-1.5 w-64 rounded border border-[#2d3340] bg-[#13151a]/98 p-2 shadow-2xl">
              <div className="mb-1.5 flex items-center justify-between border-b border-[#222630] px-1 pb-1.5 text-[10px]">
                <span className="font-semibold text-zinc-300">Viewport Layers</span>
                <div className="flex items-center gap-1.5">
                  <button
                    type="button"
                    onClick={onShowAllLayers}
                    className="text-sky-400 hover:text-sky-300"
                  >
                    Show All
                  </button>
                  <span className="text-zinc-600">·</span>
                  <button
                    type="button"
                    onClick={onRobotOnlyLayers}
                    className="text-zinc-400 hover:text-zinc-200"
                  >
                    Robot Only
                  </button>
                </div>
              </div>
              <div className="space-y-0.5">
                {layerItems.map((item) => (
                  <button
                    key={item.key}
                    type="button"
                    onClick={item.onToggle}
                    className="flex w-full items-center justify-between rounded px-2 py-1 text-left text-[11px] transition hover:bg-[#1e222b]"
                  >
                    <span className="flex items-center gap-2 text-zinc-200">
                      <span className={`h-2 w-2 rounded-full ${item.checked ? item.dotColor : "bg-zinc-700"}`} />
                      <span className={item.checked ? "text-zinc-100" : "text-zinc-500"}>{item.label}</span>
                    </span>
                    <span
                      className={`flex h-3.5 w-3.5 items-center justify-center rounded border ${
                        item.checked
                          ? "border-blue-500 bg-blue-500/20 text-blue-300"
                          : "border-[#323846] text-transparent"
                      }`}
                    >
                      <Check className="h-2.5 w-2.5" />
                    </span>
                  </button>
                ))}
              </div>
            </div>
          )}
        </div>

        <div className="pointer-events-auto flex items-center gap-1">
          <button
            onClick={() => {
              onInteractionModeChange("ik");
              onToggleClickToIk();
            }}
            title="Click anywhere in 3D to pose the arm via live IK and measure Δ(X, Y, Z) from Robot Base"
            className={`flex items-center gap-1.5 rounded border px-2.5 py-1 text-[11px] font-medium transition ${
              clickToIkEnabled
                ? "border-blue-500/70 bg-blue-500/15 text-blue-200"
                : "border-[#272b34] bg-[#13151a]/95 text-zinc-400 hover:text-zinc-200"
            }`}
          >
            <Crosshair className="h-3.5 w-3.5" />
            IK Probe
          </button>

          <button
            onClick={onToggleSingularities}
            title="Highlight kinematic singularity zones (6-DOF SVD shoulder, elbow & wrist singularities)"
            className={`flex items-center gap-1.5 rounded border px-2.5 py-1 text-[11px] font-medium transition ${
              showSingularities
                ? "border-rose-500/70 bg-rose-500/15 text-rose-200"
                : "border-[#272b34] bg-[#13151a]/95 text-zinc-500 hover:text-zinc-300"
            }`}
          >
            <AlertTriangle className="h-3.5 w-3.5" />
            Singularities
          </button>

          <button
            onClick={() => setShowJoints((v) => !v)}
            className={`flex items-center gap-1.5 rounded border px-2.5 py-1 text-[11px] font-medium transition ${
              showJoints
                ? "border-blue-500/70 bg-blue-500/15 text-blue-200"
                : "border-[#272b34] bg-[#13151a]/95 text-zinc-300 hover:text-white"
            }`}
          >
            <Sliders className="h-3.5 w-3.5" />
            Joints
          </button>

          <button
            onClick={async () => {
              const ok = await onCaptureSnapshot();
              if (ok) {
                setSavedSnap(true);
                setTimeout(() => setSavedSnap(false), 1800);
              }
            }}
            title="Export CAD Spec-Card PNG snapshot (S)"
            className={`flex items-center gap-1.5 rounded border px-2.5 py-1 text-[11px] font-medium transition ${
              savedSnap
                ? "border-emerald-500/70 bg-emerald-500/15 text-emerald-300"
                : "border-[#272b34] bg-[#13151a]/95 text-zinc-300 hover:text-white"
            }`}
          >
            {savedSnap ? <Check className="h-3.5 w-3.5" /> : <Camera className="h-3.5 w-3.5" />}
            {savedSnap ? "Saved" : "PNG"}
          </button>

          <button
            onClick={onToggleShortcuts}
            title="Keyboard shortcuts (?)"
            aria-label="Keyboard shortcuts"
            className={`flex items-center justify-center rounded border px-2 py-1 font-mono text-[11px] font-semibold transition ${
              showShortcuts
                ? "border-blue-500/70 bg-blue-500/15 text-blue-200"
                : "border-[#272b34] bg-[#13151a]/95 text-zinc-400 hover:text-white"
            }`}
          >
            ?
          </button>
        </div>
      </div>

      {/* Live Solve Progress Bar / Solved Confirmation / Replay Pill / Preview Notice */}
      {isComputing && (
        <div className="pointer-events-none absolute top-14 left-1/2 z-20 w-80 -translate-x-1/2 rounded border border-sky-500/50 bg-[#13151a]/95 px-3.5 py-2.5 shadow-xl">
          <div className="flex items-center justify-between font-mono text-[11px]">
            <span className="font-semibold text-sky-300">Solving Workspace</span>
            <span className="font-semibold text-white tabular">
              {Math.round(solveProgress?.progress_pct ?? 5)}%
            </span>
          </div>
          <div className="mt-1.5 h-2 w-full overflow-hidden rounded-full bg-[#222630]">
            <div
              className="h-full rounded-full bg-gradient-to-r from-sky-500 to-emerald-400 transition-all duration-150"
              style={{ width: `${Math.max(4, Math.min(100, solveProgress?.progress_pct ?? 8))}%` }}
            />
          </div>
          <div className="mt-1.5 flex items-center justify-between gap-2 font-mono text-[10px] text-zinc-400">
            <span className="truncate">
              {solveProgress?.phase || "Initializing Pinocchio + TRAC-IK + Coal..."}
            </span>
            {solveProgress && solveProgress.samples_total > 0 && (
              <span className="shrink-0 tabular text-zinc-300">
                {solveProgress.samples_done}/{solveProgress.samples_total}
              </span>
            )}
          </div>
        </div>
      )}

      {!isComputing && showSolvedBanner && workspaceSolved && (
        <div className="pointer-events-none absolute top-14 left-1/2 z-20 flex -translate-x-1/2 items-center gap-2 rounded border border-emerald-500/60 bg-emerald-950/95 px-3.5 py-1.5 font-mono text-[11px] font-medium text-emerald-200 shadow-lg">
          <CheckCircle2 className="h-3.5 w-3.5 text-emerald-400" />
          <span>
            Workspace Solved
            {lastSolveMs !== null ? ` in ${(lastSolveMs / 1000).toFixed(2)}s` : ""}
            {solvedVolume ? ` · ${solvedVolume.shapes[bubbleShape].volumeLiters} L` : ""}
          </span>
        </div>
      )}

      {!isComputing && !showSolvedBanner && replayStatus?.playing && (
        <div className="pointer-events-auto absolute top-14 left-1/2 z-20 flex -translate-x-1/2 items-center gap-2.5 rounded border border-emerald-500/60 bg-[#13151a]/95 px-3.5 py-1.5 font-mono text-[11px] text-emerald-200 shadow-lg">
          <Play className="h-3 w-3 fill-emerald-400 text-emerald-400" />
          <span>
            Replaying {replayStatus.volume_label || `Vol #${replayStatus.active_volume_index + 1}`} · Pose{" "}
            {replayStatus.current_point}/{replayStatus.total_points}
          </span>
          <button
            onClick={onStopReplay}
            className="flex items-center gap-1 rounded bg-red-500/20 px-1.5 py-0.5 text-[10px] font-semibold text-red-300 hover:bg-red-500/35"
          >
            <Square className="h-2.5 w-2.5 fill-current" />
            Stop
          </button>
        </div>
      )}

      {!isComputing && !workspaceSolved && activeStep !== "workspace" && !liveCollisionLabel && (
        <div className="pointer-events-auto absolute top-14 left-1/2 z-20 flex -translate-x-1/2 items-center gap-2.5 rounded border border-amber-500/40 bg-[#13151a]/95 px-3 py-1.5 font-mono text-[10px] text-amber-200/95 shadow-lg">
          <span>Preview mode — workspace solves in Step 3</span>
          <button
            onClick={onGoToSolveStep}
            className="rounded bg-blue-600 px-2 py-0.5 font-sans text-[10px] font-medium text-white hover:bg-blue-500"
          >
            Solve Now →
          </button>
        </div>
      )}

      {!isComputing && waypointNotice && (
        <div className="pointer-events-none absolute top-24 left-1/2 z-20 -translate-x-1/2 rounded border border-amber-500/60 bg-amber-950/95 px-3 py-1 font-mono text-[10px] text-amber-200 shadow-lg">
          {waypointNotice}
        </div>
      )}

      {!isComputing && liveCollisionLabel && (
        <div className="pointer-events-none absolute top-14 left-1/2 z-20 -translate-x-1/2 rounded border border-red-500/60 bg-red-950/90 px-3 py-1 font-mono text-[11px] font-medium text-red-200">
          Collision blocked: {liveCollisionLabel}
        </div>
      )}

      {/* Bottom-left Slice & Legend Bar */}
      <div className="pointer-events-auto absolute bottom-3 left-3 z-10 rounded border border-[#272b34] bg-[#13151a]/95 px-3 py-2 text-[11px]">
        <div className="flex items-center gap-3">
          <span className="flex items-center gap-1.5 font-medium text-zinc-400">
            <Layers className="h-3.5 w-3.5 text-zinc-500" />
            Slice
          </span>
          <div className="flex items-center gap-0.5 rounded bg-[#0e1014] p-0.5">
            {(["none", "xy", "xz", "yz"] as SliceAxis[]).map((ax) => (
              <button
                key={ax}
                onClick={() => onSliceAxisChange(ax)}
                className={`rounded-sm px-1.5 py-0.5 font-mono text-[10px] uppercase transition ${
                  sliceAxis === ax
                    ? "bg-[#252a35] font-semibold text-white"
                    : "text-zinc-500 hover:text-zinc-300"
                }`}
              >
                {ax === "none" ? "3D" : ax}
              </button>
            ))}
          </div>

          {sliceAxis !== "none" && (
            <div className="flex items-center gap-2">
              <input
                type="range"
                min={-1.0}
                max={1.2}
                step={0.02}
                value={slicePosition}
                onChange={(e) => onSlicePositionChange(Number(e.target.value))}
                className="w-28"
              />
              <span className="w-16 font-mono text-[10px] text-zinc-300 tabular">
                {sliceAxis === "xy" ? "Z" : sliceAxis === "xz" ? "Y" : "X"}={slicePosition.toFixed(2)}m
              </span>
            </div>
          )}

          <div className="h-3.5 w-px bg-[#252830]" />

          <div className="flex items-center gap-0.5 rounded bg-[#0e1014] p-0.5">
            {(
              [
                { id: "iso", label: "Iso", key: "R" },
                { id: "top", label: "Top", key: "T" },
                { id: "front", label: "Front", key: "F" },
                { id: "side", label: "Side", key: "V" },
              ] as const
            ).map((cam) => (
              <button
                key={cam.id}
                onClick={() => onCameraPreset(cam.id)}
                title={`${cam.label} view (${cam.key})`}
                className="rounded-sm px-1.5 py-0.5 font-mono text-[10px] text-zinc-400 transition hover:bg-[#252a35] hover:text-white"
              >
                {cam.label}
              </button>
            ))}
          </div>
        </div>

        <div className="mt-1.5 flex flex-wrap items-center gap-3 border-t border-[#222630] pt-1.5 text-[10px] text-zinc-400">
          {showIsoSurface && (
            <span className="flex items-center gap-1.5">
              <span className="h-2 w-2 rounded-full bg-emerald-500" />
              {solvedVolume && workspaceSolved
                ? `${solvedVolume.shapes[bubbleShape].label}: ${solvedVolume.shapes[bubbleShape].volumeLiters} L`
                : "Feasible envelope"}
            </span>
          )}
          {showReachEnvelope && analysis && analysis.metrics.totalReachableVolumeLiters > 0 && (
            <span className="flex items-center gap-1.5">
              <span className="h-2 w-2 rounded-full bg-amber-400" />
              Max Reach: {analysis.metrics.totalReachableVolumeLiters} L
            </span>
          )}
          {showSingularities && (
            <span className="flex items-center gap-1.5">
              <span className="h-2 w-2 rounded-full bg-rose-500" /> Singularities
            </span>
          )}
          {showPoints && (
            <div className="flex items-center gap-0.5 rounded bg-[#0e1014] p-0.5">
              {activePointColorModes.map((pm) => (
                <button
                  key={pm.id}
                  onClick={() => onPointColorModeChange(pm.id)}
                  className={`rounded-sm px-1.5 py-0.5 text-[10px] transition ${
                    pointColorMode === pm.id
                      ? "bg-[#252a35] font-semibold text-white"
                      : "text-zinc-500 hover:text-zinc-200"
                  }`}
                >
                  {pm.label}
                </button>
              ))}
            </div>
          )}
          {showPoints && pointColorMode === "useful" && (
            <>
              <span className="flex items-center gap-1.5">
                <span className="h-2 w-2 rounded-full bg-emerald-500" /> Feasible
              </span>
              <span className="flex items-center gap-1.5">
                <span className="h-2 w-2 rounded-full bg-blue-500" /> Reach only
              </span>
              <span className="flex items-center gap-1.5">
                <span className="h-2 w-2 rounded-full bg-zinc-600" /> Fail
              </span>
            </>
          )}
          {showPoints && pointColorMode === "roll" && (
            <>
              <span className="flex items-center gap-1.5">
                <span className="h-2 w-2 rounded-full bg-emerald-500" />
                ≥±{Math.max(180, analysis?.task.requiredEeRollDeg || 180)}°
              </span>
              <span className="flex items-center gap-1.5">
                <span className="h-2 w-2 rounded-full bg-amber-500" /> ±90–179°
              </span>
              <span className="flex items-center gap-1.5">
                <span className="h-2 w-2 rounded-full bg-red-500" /> &lt;±90°
              </span>
            </>
          )}
          {showPoints && pointColorMode === "velocity" && (
            <div className="flex items-center gap-2">
              <span>Slow</span>
              <div className="h-1.5 w-20 rounded-sm bg-gradient-to-r from-blue-500 via-emerald-400 to-yellow-300" />
              <span>Fast v_max</span>
            </div>
          )}
          {showPoints && pointColorMode === "manipulability" && (
            <div className="flex items-center gap-2">
              <span>Singular</span>
              <div className="h-1.5 w-20 rounded-sm bg-gradient-to-r from-blue-500 via-emerald-400 to-yellow-300" />
              <span>Isotropic</span>
            </div>
          )}
          {showPoints && pointColorMode === "reach_score" && (
            <div className="flex items-center gap-2">
              <span>Low (0.0)</span>
              <div className="h-1.5 w-20 rounded-sm bg-gradient-to-r from-red-500 via-amber-400 to-emerald-400" />
              <span>Optimal (1.0)</span>
            </div>
          )}
          {showPoints && pointColorMode === "clearance" && (
            <div className="flex items-center gap-2">
              <span>0 mm</span>
              <div className="h-1.5 w-20 rounded-sm bg-gradient-to-r from-blue-600 via-emerald-400 to-yellow-300" />
              <span>≥250 mm</span>
            </div>
          )}
          {showPoints && pointColorMode === "torque" && (
            <>
              <span className="flex items-center gap-1.5">
                <span className="h-2 w-2 rounded-full bg-emerald-500" /> &lt;65%
              </span>
              <span className="flex items-center gap-1.5">
                <span className="h-2 w-2 rounded-full bg-amber-500" /> 65–100%
              </span>
              <span className="flex items-center gap-1.5">
                <span className="h-2 w-2 rounded-full bg-red-500" /> Overload
              </span>
            </>
          )}
          {hasTargetGrid && showTargetGrid && (
            <span className="flex items-center gap-1.5">
              <span className="h-2 w-2 rounded-full bg-blue-400" /> Target Grid
            </span>
          )}
          <span className="ml-auto font-mono text-[10px] text-zinc-500">ROS Z-up (m)</span>
        </div>
      </div>

      {/* Bottom-right IK Telemetry & Joint Panel */}
      <div className="pointer-events-auto absolute right-3 bottom-3 z-10 flex flex-col items-end gap-2">
        {lastIk && (
          <div className="rounded border border-[#272b34] bg-[#13151a]/95 px-3 py-2 font-mono text-[11px] tabular">
            <div className="flex items-center gap-2">
              <span
                className={`h-2 w-2 rounded-full ${
                  lastIk.success && lastIk.collisionFree ? "bg-emerald-500" : "bg-amber-400"
                }`}
              />
              <span className="font-semibold text-zinc-100">
                IK {lastIk.success ? "Solved" : "Clamped"}
              </span>
              <span className="text-zinc-400">
                ‖e_p‖ {(lastIk.positionErrorM * 1000).toFixed(1)} mm · ∠(ẑ,â){" "}
                {lastIk.orientationErrorDeg.toFixed(1)}°
              </span>
            </div>
            <div className="mt-1 flex flex-wrap gap-3 text-[10px] text-zinc-400">
              <span>σ_min/σ_max {(lastIk.ellipsoid.isotropy * 100).toFixed(0)}%</span>
              <span>τ_max {(lastIk.maxTorqueRatio * 100).toFixed(0)}%</span>
              {typeof lastIk.maxLinearSpeedMs === "number" && (
                <span title="Guaranteed worst-case isotropic linear TCP speed within URDF joint velocity limits">
                  v_max {lastIk.maxLinearSpeedMs.toFixed(2)} m/s
                </span>
              )}
              {typeof lastIk.maxAngularSpeedDegS === "number" && (
                <span title="Guaranteed worst-case isotropic rotational TCP speed within URDF joint velocity limits">
                  ω_max {lastIk.maxAngularSpeedDegS.toFixed(0)}°/s
                </span>
              )}
              {typeof lastIk.achievableRollDeg === "number" && (
                <span className="text-sky-300" title="Continuous axial rotation Rz(θz) achievable about tool0 +Z axis">
                  Δθz ±{lastIk.achievableRollDeg.toFixed(0)}°
                </span>
              )}
              <span className={lastIk.collisionFree ? "text-emerald-400" : "text-red-400"}>
                {lastIk.collisionFree ? "Clear" : `Collision: ${lastIk.collidingObstacle}`}
              </span>
            </div>
          </div>
        )}

        {showJoints && (
          <div className="w-72 rounded border border-[#272b34] bg-[#13151a]/98 p-3">
            <div className="mb-2 flex items-center justify-between border-b border-[#222630] pb-1.5">
              <span className="text-[11px] font-semibold text-zinc-200">
                Joints ({robot.dof} DOF)
              </span>
              <button
                onClick={onResetPose}
                className="flex items-center gap-1 rounded border border-[#2d323e] bg-[#1a1d24] px-2 py-0.5 text-[10px] text-zinc-300 hover:bg-[#252a35]"
              >
                <RotateCcw className="h-3 w-3" /> Reset
              </button>
            </div>
            <div className="max-h-56 space-y-2 overflow-y-auto pr-1">
              {robot.activeJoints.map((j, idx) => {
                const lo = j.type === "continuous" ? -Math.PI : j.limit.lower;
                const hi = j.type === "continuous" ? Math.PI : j.limit.upper;
                const q = jointAngles[idx] ?? 0;
                return (
                  <div key={j.name} className="grid grid-cols-[1fr_48px] items-center gap-x-2 gap-y-0.5">
                    <span className="truncate font-mono text-[10px] text-zinc-400">{j.name}</span>
                    <span className="text-right font-mono text-[10px] text-zinc-200 tabular">
                      {(q * RAD2DEG).toFixed(1)}°
                    </span>
                    <input
                      type="range"
                      min={lo}
                      max={hi}
                      step={0.02}
                      value={q}
                      onChange={(e) => onJointChange(idx, Number(e.target.value))}
                      className="col-span-2 w-full"
                    />
                  </div>
                );
              })}
            </div>
          </div>
        )}
      </div>

      {/* Keyboard Shortcuts Cheat-Sheet Modal */}
      {showShortcuts && (
        <div
          onClick={onToggleShortcuts}
          className="pointer-events-auto absolute inset-0 z-40 flex items-center justify-center bg-black/50 backdrop-blur-[1px]"
        >
          <div
            onClick={(e) => e.stopPropagation()}
            className="w-80 rounded border border-[#2e3442] bg-[#13151a] p-4 shadow-2xl"
          >
            <div className="mb-3 flex items-center justify-between border-b border-[#222630] pb-2">
              <span className="flex items-center gap-2 text-xs font-semibold text-zinc-100">
                <Keyboard className="h-3.5 w-3.5 text-sky-400" />
                CAD Keyboard Shortcuts
              </span>
              <button
                onClick={onToggleShortcuts}
                className="rounded p-0.5 text-zinc-500 hover:bg-[#222630] hover:text-zinc-200"
                aria-label="Close shortcuts"
              >
                <X className="h-3.5 w-3.5" />
              </button>
            </div>
            <div className="space-y-1.5 text-[11px]">
              {[
                { key: "1 / 2 / 3", desc: "Switch Step 1, 2, or 3 (Solve)" },
                { key: "Space", desc: "Start / Stop Solution Replay" },
                { key: "R", desc: "Camera: Isometric view" },
                { key: "T / F / V", desc: "Camera: Top / Front / Side" },
                { key: "M", desc: "Toggle Max Reach surface" },
                { key: "S", desc: "Save PNG Spec-Card snapshot" },
                { key: "?", desc: "Toggle this shortcuts guide" },
                { key: "Esc", desc: "Close overlays" },
              ].map((item) => (
                <div key={item.key} className="flex items-center justify-between gap-3 py-0.5">
                  <span className="text-zinc-400">{item.desc}</span>
                  <kbd className="rounded border border-[#2d323e] bg-[#0e1014] px-1.5 py-0.5 font-mono text-[10px] font-semibold text-zinc-200">
                    {item.key}
                  </kbd>
                </div>
              ))}
            </div>
          </div>
        </div>
      )}
    </>
  );
}
