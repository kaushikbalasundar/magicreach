"use client";

import React, { useState } from "react";
import {
  Box,
  Crosshair,
  Eye,
  EyeOff,
  Layers,
  RotateCcw,
  Sliders,
  Sparkles,
} from "lucide-react";
import {
  RAD2DEG,
  type IKSolution,
  type RobotModel,
  type WorkspaceAnalysisResult,
} from "@/lib/kinematics";
import type { SliceAxis, VizMode } from "./Viewport3D";

interface ViewportOverlayProps {
  robot: RobotModel;
  jointAngles: number[];
  onJointChange: (index: number, valueRad: number) => void;
  onResetPose: () => void;
  vizMode: VizMode;
  onVizModeChange: (m: VizMode) => void;
  sliceAxis: SliceAxis;
  onSliceAxisChange: (a: SliceAxis) => void;
  slicePosition: number;
  onSlicePositionChange: (v: number) => void;
  showEllipsoid: boolean;
  onToggleEllipsoid: () => void;
  showObstacles: boolean;
  onToggleObstacles: () => void;
  clickToIkEnabled: boolean;
  onToggleClickToIk: () => void;
  lastIk: IKSolution | null;
  analysis: WorkspaceAnalysisResult | null;
  isComputing: boolean;
}

const VIZ_OPTIONS: Array<{ id: VizMode; label: string }> = [
  { id: "useful", label: "Useful" },
  { id: "manipulability", label: "Dexterity" },
  { id: "torque", label: "Torque" },
  { id: "voxels", label: "Voxels" },
  { id: "target-grid", label: "Target Grid" },
];

export function ViewportOverlay({
  robot,
  jointAngles,
  onJointChange,
  onResetPose,
  vizMode,
  onVizModeChange,
  sliceAxis,
  onSliceAxisChange,
  slicePosition,
  onSlicePositionChange,
  showEllipsoid,
  onToggleEllipsoid,
  showObstacles,
  onToggleObstacles,
  clickToIkEnabled,
  onToggleClickToIk,
  lastIk,
  analysis,
  isComputing,
}: ViewportOverlayProps) {
  const [showJoints, setShowJoints] = useState(false);

  return (
    <>
      {/* Top-center floating visualization toolbar */}
      <div className="pointer-events-none absolute top-4 left-4 right-4 z-10 flex flex-wrap items-center justify-between gap-2">
        <div className="pointer-events-auto flex items-center gap-1 rounded-xl border border-slate-800/90 bg-slate-950/85 p-1 shadow-xl backdrop-blur-md">
          {VIZ_OPTIONS.map((opt) => (
            <button
              key={opt.id}
              onClick={() => onVizModeChange(opt.id)}
              className={`rounded-lg px-2.5 py-1.5 text-xs font-medium transition ${
                vizMode === opt.id
                  ? "bg-sky-500/20 text-sky-300 ring-1 ring-sky-500/50"
                  : "text-slate-400 hover:bg-slate-800/70 hover:text-slate-200"
              }`}
            >
              {opt.label}
            </button>
          ))}
        </div>

        <div className="pointer-events-auto flex items-center gap-1.5">
          <button
            onClick={onToggleClickToIk}
            title="Click anywhere on the workspace or target box to solve live IK"
            className={`flex items-center gap-1.5 rounded-xl border px-3 py-1.5 text-xs font-medium shadow-lg backdrop-blur-md transition ${
              clickToIkEnabled
                ? "border-rose-500/60 bg-rose-500/20 text-rose-200"
                : "border-slate-800 bg-slate-950/85 text-slate-300 hover:bg-slate-900"
            }`}
          >
            <Crosshair className="h-3.5 w-3.5" />
            {clickToIkEnabled ? "Click-to-IK Active" : "Click-to-IK"}
          </button>

          <button
            onClick={onToggleEllipsoid}
            title="Toggle 3D Yoshikawa manipulability ellipsoid at TCP"
            className={`flex items-center gap-1.5 rounded-xl border px-2.5 py-1.5 text-xs font-medium shadow-lg backdrop-blur-md transition ${
              showEllipsoid
                ? "border-emerald-500/50 bg-emerald-500/15 text-emerald-300"
                : "border-slate-800 bg-slate-950/85 text-slate-400 hover:text-slate-200"
            }`}
          >
            <Sparkles className="h-3.5 w-3.5" />
            Ellipsoid
          </button>

          <button
            onClick={onToggleObstacles}
            title="Toggle obstacle keep-out zones"
            className={`flex items-center gap-1.5 rounded-xl border px-2.5 py-1.5 text-xs font-medium shadow-lg backdrop-blur-md transition ${
              showObstacles
                ? "border-slate-700 bg-slate-950/85 text-slate-200"
                : "border-slate-800 bg-slate-950/70 text-slate-500"
            }`}
          >
            {showObstacles ? <Eye className="h-3.5 w-3.5" /> : <EyeOff className="h-3.5 w-3.5" />}
            Obstacles
          </button>

          <button
            onClick={() => setShowJoints((v) => !v)}
            className={`flex items-center gap-1.5 rounded-xl border px-2.5 py-1.5 text-xs font-medium shadow-lg backdrop-blur-md transition ${
              showJoints
                ? "border-sky-500/50 bg-sky-500/15 text-sky-300"
                : "border-slate-800 bg-slate-950/85 text-slate-300 hover:bg-slate-900"
            }`}
          >
            <Sliders className="h-3.5 w-3.5" />
            Joints
          </button>
        </div>
      </div>

      {/* Computing spinner pill */}
      {isComputing && (
        <div className="pointer-events-none absolute top-16 left-1/2 z-20 -translate-x-1/2 rounded-full border border-sky-500/40 bg-slate-950/90 px-4 py-1.5 text-xs font-medium text-sky-300 shadow-xl backdrop-blur-md">
          <span className="mr-2 inline-block h-2 w-2 animate-ping rounded-full bg-sky-400" />
          Computing 3D workspace kinematics...
        </div>
      )}

      {/* Bottom-left Cross-Section Slicer & Legend */}
      <div className="pointer-events-auto absolute bottom-4 left-4 z-10 flex flex-col gap-2">
        <div className="rounded-xl border border-slate-800/90 bg-slate-950/85 p-3 shadow-xl backdrop-blur-md">
          <div className="mb-2 flex items-center justify-between gap-4">
            <span className="flex items-center gap-1.5 text-[11px] font-semibold uppercase tracking-wider text-slate-400">
              <Layers className="h-3.5 w-3.5 text-sky-400" />
              Cross-Section Slicer
            </span>
            <div className="flex gap-1">
              {(["none", "xy", "xz", "yz"] as SliceAxis[]).map((ax) => (
                <button
                  key={ax}
                  onClick={() => onSliceAxisChange(ax)}
                  className={`rounded px-1.5 py-0.5 text-[11px] font-semibold uppercase transition ${
                    sliceAxis === ax
                      ? "bg-sky-500/25 text-sky-300 ring-1 ring-sky-500/40"
                      : "text-slate-500 hover:text-slate-300"
                  }`}
                >
                  {ax === "none" ? "3D" : ax}
                </button>
              ))}
            </div>
          </div>

          {sliceAxis !== "none" && (
            <div className="mt-1 flex items-center gap-3">
              <input
                type="range"
                min={-1.0}
                max={1.2}
                step={0.02}
                value={slicePosition}
                onChange={(e) => onSlicePositionChange(Number(e.target.value))}
                className="w-40"
              />
              <span className="w-16 font-mono text-xs text-sky-300">
                {sliceAxis === "xy" ? "Z" : sliceAxis === "xz" ? "Y" : "X"}={slicePosition.toFixed(2)}m
              </span>
            </div>
          )}

          {/* Legend */}
          <div className="mt-2.5 flex flex-wrap items-center gap-3 border-t border-slate-800/80 pt-2 text-[11px] text-slate-400">
            {vizMode === "useful" && (
              <>
                <span className="flex items-center gap-1.5">
                  <span className="h-2.5 w-2.5 rounded-full bg-emerald-500" /> Useful (All Constraints)
                </span>
                <span className="flex items-center gap-1.5">
                  <span className="h-2.5 w-2.5 rounded-full bg-blue-500" /> Reachable Only
                </span>
                <span className="flex items-center gap-1.5">
                  <span className="h-2.5 w-2.5 rounded-full bg-slate-600" /> Blocked / Overload
                </span>
              </>
            )}
            {vizMode === "manipulability" && (
              <div className="flex items-center gap-2">
                <span>Low (Singular)</span>
                <div className="h-2 w-24 rounded-full bg-gradient-to-r from-blue-500 via-emerald-400 to-yellow-300" />
                <span>Peak Dexterity</span>
              </div>
            )}
            {vizMode === "torque" && (
              <>
                <span className="flex items-center gap-1.5">
                  <span className="h-2.5 w-2.5 rounded-full bg-emerald-500" /> &lt;65% Rated
                </span>
                <span className="flex items-center gap-1.5">
                  <span className="h-2.5 w-2.5 rounded-full bg-amber-500" /> 65–100%
                </span>
                <span className="flex items-center gap-1.5">
                  <span className="h-2.5 w-2.5 rounded-full bg-red-500" /> Overload
                </span>
              </>
            )}
            {vizMode === "voxels" && (
              <span className="flex items-center gap-1.5">
                <Box className="h-3 w-3 text-emerald-400" /> Volumetric Shell ({analysis?.metrics.usefulVolumeLiters ?? 0} L useful)
              </span>
            )}
            {vizMode === "target-grid" && (
              <>
                <span className="flex items-center gap-1.5">
                  <span className="h-2.5 w-2.5 rounded-full bg-emerald-500" /> Passes All
                </span>
                <span className="flex items-center gap-1.5">
                  <span className="h-2.5 w-2.5 rounded-full bg-amber-500" /> Constraint Fail
                </span>
                <span className="flex items-center gap-1.5">
                  <span className="h-2.5 w-2.5 rounded-full bg-red-500" /> Unreachable
                </span>
              </>
            )}
          </div>
        </div>
      </div>

      {/* Bottom-right Telemetry Pill & Joint Jogger */}
      <div className="pointer-events-auto absolute right-4 bottom-4 z-10 flex flex-col items-end gap-2">
        {lastIk && (
          <div className="rounded-xl border border-slate-800/90 bg-slate-950/90 px-3 py-2 text-xs shadow-xl backdrop-blur-md">
            <div className="flex items-center gap-2 font-semibold">
              <span
                className={`h-2 w-2 rounded-full ${
                  lastIk.success && lastIk.collisionFree ? "bg-emerald-400" : "bg-amber-400"
                }`}
              />
              <span className="text-slate-200">
                IK {lastIk.success ? "Converged" : "Clamped"}
              </span>
              <span className="font-mono text-[11px] text-slate-400">
                err {(lastIk.positionErrorM * 1000).toFixed(1)}mm • tilt {lastIk.orientationErrorDeg.toFixed(0)}°
              </span>
            </div>
            <div className="mt-1 flex gap-3 font-mono text-[11px] text-slate-400">
              <span>Iso: {(lastIk.ellipsoid.isotropy * 100).toFixed(0)}%</span>
              <span>Torque: {(lastIk.maxTorqueRatio * 100).toFixed(0)}%</span>
              <span className={lastIk.collisionFree ? "text-emerald-400" : "text-rose-400"}>
                {lastIk.collisionFree ? "Collision-free" : `Hits ${lastIk.collidingObstacle}`}
              </span>
            </div>
          </div>
        )}

        {showJoints && (
          <div className="w-72 rounded-xl border border-slate-800/90 bg-slate-950/92 p-3 shadow-2xl backdrop-blur-md">
            <div className="mb-2 flex items-center justify-between">
              <span className="text-xs font-semibold uppercase tracking-wider text-slate-300">
                Joint Jogger ({robot.dof}-DOF)
              </span>
              <button
                onClick={onResetPose}
                className="flex items-center gap-1 rounded-md bg-slate-800 px-2 py-0.5 text-[11px] text-slate-300 hover:bg-slate-700"
              >
                <RotateCcw className="h-3 w-3" /> Home
              </button>
            </div>
            <div className="max-h-56 space-y-2 overflow-y-auto pr-1">
              {robot.activeJoints.map((j, idx) => {
                const lo = j.type === "continuous" ? -Math.PI : j.limit.lower;
                const hi = j.type === "continuous" ? Math.PI : j.limit.upper;
                const q = jointAngles[idx] ?? 0;
                return (
                  <div key={j.name} className="space-y-0.5">
                    <div className="flex justify-between text-[11px]">
                      <span className="truncate font-mono text-slate-400">{j.name}</span>
                      <span className="font-mono text-sky-300">{(q * RAD2DEG).toFixed(1)}°</span>
                    </div>
                    <input
                      type="range"
                      min={lo}
                      max={hi}
                      step={0.02}
                      value={q}
                      onChange={(e) => onJointChange(idx, Number(e.target.value))}
                      className="w-full"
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
