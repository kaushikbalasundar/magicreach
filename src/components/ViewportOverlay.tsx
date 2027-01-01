"use client";

import React, { useState } from "react";
import {
  AlertTriangle,
  CheckCircle2,
  Crosshair,
  Eye,
  EyeOff,
  Layers,
  MapPin,
  Orbit,
  Play,
  RotateCcw,
  Sliders,
  Square,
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
import type { InteractionMode, SliceAxis, VizMode } from "./ZenohViewport";

interface ViewportOverlayProps {
  robot: RobotModel;
  jointAngles: number[];
  onJointChange: (index: number, valueRad: number) => void;
  onResetPose: () => void;
  vizMode: VizMode;
  onVizModeChange: (m: VizMode) => void;
  bubbleShape: BubbleShape;
  onBubbleShapeChange: (s: BubbleShape) => void;
  solvedVolume: SolvedWorkspaceVolume | null;
  sliceAxis: SliceAxis;
  onSliceAxisChange: (a: SliceAxis) => void;
  slicePosition: number;
  onSlicePositionChange: (v: number) => void;
  showEllipsoid: boolean;
  onToggleEllipsoid: () => void;
  showSingularities: boolean;
  onToggleSingularities: () => void;
  showObstacles: boolean;
  onToggleObstacles: () => void;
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
}

const POINT_COLOR_MODES: Array<{ id: VizMode; label: string }> = [
  { id: "useful", label: "Feasible" },
  { id: "manipulability", label: "Dexterity" },
  { id: "torque", label: "Torque" },
  { id: "velocity", label: "Speed" },
];

const BUBBLE_SHAPES: Array<{ id: BubbleShape; label: string }> = [
  { id: "organic", label: "Iso-Surface" },
  { id: "sphere", label: "Sphere" },
  { id: "ellipsoid", label: "Ellipsoid" },
  { id: "cylinder", label: "Cylinder" },
  { id: "cuboid", label: "Cuboid" },
];

export function ViewportOverlay({
  robot,
  jointAngles,
  onJointChange,
  onResetPose,
  vizMode,
  onVizModeChange,
  bubbleShape,
  onBubbleShapeChange,
  solvedVolume,
  sliceAxis,
  onSliceAxisChange,
  slicePosition,
  onSlicePositionChange,
  showEllipsoid,
  onToggleEllipsoid,
  showSingularities,
  onToggleSingularities,
  showObstacles,
  onToggleObstacles,
  clickToIkEnabled,
  onToggleClickToIk,
  interactionMode,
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
}: ViewportOverlayProps) {
  const [showJoints, setShowJoints] = useState(false);
  const [lastPointMode, setLastPointMode] = useState<VizMode>("useful");

  const isPointCloud =
    vizMode === "useful" ||
    vizMode === "manipulability" ||
    vizMode === "torque" ||
    vizMode === "velocity" ||
    vizMode === "roll";
  const hasSpinConstraint = (analysis?.task.requiredEeRollDeg ?? 0) > 0;
  const activePointColorModes = hasSpinConstraint
    ? [...POINT_COLOR_MODES, { id: "roll" as VizMode, label: "Spin Δθz" }]
    : POINT_COLOR_MODES;

  return (
    <>
      {/* Top viewport CAD controls */}
      <div className="pointer-events-none absolute top-3 left-3 right-3 z-10 flex flex-wrap items-center justify-between gap-2">
        <div className="pointer-events-auto flex items-center rounded border border-[#272b34] bg-[#13151a]/95 p-0.5">
          <button
            onClick={() => onVizModeChange("bubbles")}
            className={`rounded-sm px-2.5 py-1 text-[11px] font-medium transition ${
              vizMode === "bubbles"
                ? "bg-[#252a35] text-white"
                : "text-zinc-400 hover:text-zinc-200"
            }`}
          >
            Envelope
          </button>
          <button
            onClick={() => {
              const target =
                lastPointMode === "roll" && !hasSpinConstraint ? "useful" : lastPointMode;
              onVizModeChange(target);
            }}
            className={`rounded-sm px-2.5 py-1 text-[11px] font-medium transition ${
              isPointCloud
                ? "bg-[#252a35] text-white"
                : "text-zinc-400 hover:text-zinc-200"
            }`}
          >
            Point Cloud
          </button>
          <button
            onClick={() => onVizModeChange("target-grid")}
            className={`rounded-sm px-2.5 py-1 text-[11px] font-medium transition ${
              vizMode === "target-grid"
                ? "bg-[#252a35] text-white"
                : "text-zinc-400 hover:text-zinc-200"
            }`}
          >
            Target Grid
          </button>
        </div>

        <div className="pointer-events-auto flex items-center gap-1">
          <button
            onClick={() => {
              onInteractionModeChange("ik");
              if (interactionMode === "ik") onToggleClickToIk();
            }}
            title="Click anywhere in 3D to pose the arm via live IK and inspect tool-Z spin Δθz"
            className={`flex items-center gap-1.5 rounded border px-2.5 py-1 text-[11px] font-medium transition ${
              interactionMode === "ik" && clickToIkEnabled
                ? "border-blue-500/70 bg-blue-500/15 text-blue-200"
                : "border-[#272b34] bg-[#13151a]/95 text-zinc-400 hover:text-zinc-200"
            }`}
          >
            <Crosshair className="h-3.5 w-3.5" />
            IK Probe
          </button>

          <button
            onClick={() =>
              onInteractionModeChange(interactionMode === "waypoint" ? "ik" : "waypoint")
            }
            title="Click in 3D to pin must-reach task waypoints"
            className={`flex items-center gap-1.5 rounded border px-2.5 py-1 text-[11px] font-medium transition ${
              interactionMode === "waypoint"
                ? "border-emerald-500/80 bg-emerald-500/20 text-emerald-200"
                : "border-[#272b34] bg-[#13151a]/95 text-zinc-400 hover:text-zinc-200"
            }`}
          >
            <MapPin className="h-3.5 w-3.5" />
            Pin Waypoint
          </button>

          <button
            onClick={onToggleEllipsoid}
            title="Toggle 3D manipulability ellipsoid at TCP"
            className={`flex items-center gap-1.5 rounded border px-2.5 py-1 text-[11px] font-medium transition ${
              showEllipsoid
                ? "border-[#3c4352] bg-[#222630] text-zinc-100"
                : "border-[#272b34] bg-[#13151a]/95 text-zinc-500 hover:text-zinc-300"
            }`}
          >
            <Orbit className="h-3.5 w-3.5" />
            Ellipsoid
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
            onClick={onToggleObstacles}
            title="Toggle scene obstacles"
            className={`flex items-center gap-1.5 rounded border px-2.5 py-1 text-[11px] font-medium transition ${
              showObstacles
                ? "border-[#3c4352] bg-[#222630] text-zinc-100"
                : "border-[#272b34] bg-[#13151a]/95 text-zinc-500 hover:text-zinc-300"
            }`}
          >
            {showObstacles ? <Eye className="h-3.5 w-3.5" /> : <EyeOff className="h-3.5 w-3.5" />}
            Obstacles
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
        </div>

        <div className="mt-1.5 flex flex-wrap items-center gap-3 border-t border-[#222630] pt-1.5 text-[10px] text-zinc-400">
          {vizMode === "bubbles" && (
            <>
              <div className="flex items-center gap-0.5 rounded bg-[#0e1014] p-0.5">
                {BUBBLE_SHAPES.map((s) => (
                  <button
                    key={s.id}
                    onClick={() => onBubbleShapeChange(s.id)}
                    className={`rounded-sm px-1.5 py-0.5 text-[10px] transition ${
                      bubbleShape === s.id
                        ? "bg-emerald-600/25 font-semibold text-emerald-300"
                        : "text-zinc-500 hover:text-zinc-200"
                    }`}
                  >
                    {s.label}
                  </button>
                ))}
              </div>
              {solvedVolume && (
                <span className="font-mono text-zinc-200 tabular">
                  Feasible: <strong className="text-emerald-400">{solvedVolume.shapes[bubbleShape].volumeLiters} L</strong>
                  {" · "}ρ(p) ≥ {solvedVolume.thresholdPct}% · {solvedVolume.shapes[bubbleShape].dimensionsLabel}
                </span>
              )}
            </>
          )}
          {isPointCloud && (
            <div className="flex items-center gap-0.5 rounded bg-[#0e1014] p-0.5">
              {activePointColorModes.map((pm) => (
                <button
                  key={pm.id}
                  onClick={() => {
                    setLastPointMode(pm.id);
                    onVizModeChange(pm.id);
                  }}
                  className={`rounded-sm px-1.5 py-0.5 text-[10px] transition ${
                    vizMode === pm.id
                      ? "bg-[#252a35] font-semibold text-white"
                      : "text-zinc-500 hover:text-zinc-200"
                  }`}
                >
                  {pm.label}
                </button>
              ))}
            </div>
          )}
          {vizMode === "useful" && (
            <>
              <span className="flex items-center gap-1.5">
                <span className="h-2 w-2 rounded-full bg-emerald-500" /> Feasible
              </span>
              <span className="flex items-center gap-1.5">
                <span className="h-2 w-2 rounded-full bg-blue-500" /> Reach only
              </span>
              <span className="flex items-center gap-1.5">
                <span className="h-2 w-2 rounded-full bg-zinc-600" /> Collision / torque fail
              </span>
            </>
          )}
          {vizMode === "roll" && (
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
          {vizMode === "velocity" && (
            <div className="flex items-center gap-2">
              <span>Slow / blocked</span>
              <div className="h-1.5 w-20 rounded-sm bg-gradient-to-r from-blue-500 via-emerald-400 to-yellow-300" />
              <span>Fast v_max</span>
            </div>
          )}
          {vizMode === "manipulability" && (
            <div className="flex items-center gap-2">
              <span>Singular (w→0)</span>
              <div className="h-1.5 w-20 rounded-sm bg-gradient-to-r from-blue-500 via-emerald-400 to-yellow-300" />
              <span>Isotropic (w→w_max)</span>
            </div>
          )}
          {vizMode === "torque" && (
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
          {vizMode === "target-grid" && (
            <>
              <span className="flex items-center gap-1.5">
                <span className="h-2 w-2 rounded-full bg-emerald-500" /> Pass
              </span>
              <span className="flex items-center gap-1.5">
                <span className="h-2 w-2 rounded-full bg-amber-500" /> Constraint fail
              </span>
              <span className="flex items-center gap-1.5">
                <span className="h-2 w-2 rounded-full bg-red-500" /> Out of reach
              </span>
            </>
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
    </>
  );
}
