"use client";

import React from "react";
import {
  BarChart3,
  Download,
  SlidersHorizontal,
} from "lucide-react";
import type {
  BubbleShape,
  ConfigCandidate,
  RobotModel,
  SolvedWorkspaceVolume,
  WorkspaceAnalysisResult,
} from "@/lib/kinematics";

interface HeaderBarProps {
  robot: RobotModel;
  analysis: WorkspaceAnalysisResult | null;
  solvedVolume: SolvedWorkspaceVolume | null;
  workspaceSolved: boolean;
  isComputing: boolean;
  minReachabilityPct: number;
  bubbleShape: BubbleShape;
  bestCandidate: ConfigCandidate | null;
  rosStatus?: "connecting" | "open" | "reconnecting" | "closed";
  onOpenReport: () => void;
  onOpenEnvision: () => void;
  onDownloadUrdf: () => void;
}

export function HeaderBar({
  robot,
  analysis,
  solvedVolume,
  workspaceSolved,
  isComputing,
  minReachabilityPct,
  bubbleShape,
  bestCandidate,
  rosStatus,
  onOpenReport,
  onOpenEnvision,
  onDownloadUrdf,
}: HeaderBarProps) {
  const m = analysis?.metrics;
  const activeSolved = solvedVolume?.shapes[bubbleShape];
  const verdict = m?.verdict;

  const statusDot =
    verdict === "optimal"
      ? "bg-emerald-500"
      : verdict === "viable"
      ? "bg-sky-400"
      : verdict === "marginal"
      ? "bg-amber-400"
      : "bg-red-500";

  const verdictText =
    verdict === "optimal"
      ? "text-emerald-400"
      : verdict === "viable"
      ? "text-sky-400"
      : verdict === "marginal"
      ? "text-amber-400"
      : "text-red-400";

  return (
    <header className="flex h-11 shrink-0 items-center justify-between border-b border-[#252830] bg-[#13151a] px-3 text-xs">
      {/* Left: Brand + Active Robot Spec */}
      <div className="flex items-center gap-3 min-w-0">
        <div className="flex items-center gap-2 shrink-0">
          <svg
            width="18"
            height="18"
            viewBox="0 0 24 24"
            fill="none"
            className="text-zinc-100"
            aria-hidden="true"
          >
            <circle cx="5" cy="19" r="2.5" stroke="currentColor" strokeWidth="2" />
            <path d="M6.8 17.2L12.5 11.5" stroke="currentColor" strokeWidth="2" strokeLinecap="round" />
            <circle cx="13.5" cy="10.5" r="2" stroke="currentColor" strokeWidth="2" />
            <path d="M15.2 9.5L19.5 6" stroke="currentColor" strokeWidth="2" strokeLinecap="round" />
            <circle cx="20" cy="5.5" r="1.5" fill="#3b82f6" />
            <path d="M12 19A7 7 0 0 0 5 12" stroke="#3b82f6" strokeWidth="1.5" strokeDasharray="2 2" />
          </svg>
          <span className="font-semibold tracking-tight text-zinc-100">MagicReach</span>
          {rosStatus && (
            <span
              title="Live ROS 2 Lyrical (C++20 Pinocchio + TRAC-IK + Coal) over rmw_zenohd WebSocket CDR"
              className={`hidden items-center gap-1 rounded border px-1.5 py-0.5 font-mono text-[9px] font-medium sm:inline-flex ${
                rosStatus === "open"
                  ? "border-emerald-500/40 bg-emerald-500/10 text-emerald-300"
                  : rosStatus === "connecting" || rosStatus === "reconnecting"
                  ? "border-amber-500/40 bg-amber-500/10 text-amber-300"
                  : "border-red-500/40 bg-red-500/10 text-red-300"
              }`}
            >
              <span
                className={`h-1.5 w-1.5 rounded-full ${
                  rosStatus === "open"
                    ? "bg-emerald-400"
                    : rosStatus === "closed"
                    ? "bg-red-400"
                    : "bg-amber-400"
                }`}
              />
              ROS 2 · Zenoh
            </span>
          )}
        </div>

        <span className="h-4 w-px bg-[#272b34]" />

        <div className="flex items-center gap-2 truncate">
          <span
            className="h-2 w-2 shrink-0 rounded-full"
            style={{ backgroundColor: robot.accentColor }}
          />
          <span className="truncate font-medium text-zinc-100">{robot.name}</span>
          <span className="hidden font-mono text-[11px] text-zinc-400 md:inline">
            {robot.dof} DOF · {(robot.maxReachM * 1000).toFixed(0)} mm · {robot.payloadKg} kg
          </span>
        </div>

        {/* Inline Live Telemetry Strip */}
        {!workspaceSolved && !isComputing && (
          <>
            <span className="hidden h-4 w-px bg-[#272b34] lg:inline-block" />
            <div className="hidden items-center gap-2 font-mono text-[10px] text-amber-300/90 lg:flex">
              <span className="h-2 w-2 rounded-full bg-amber-400" />
              <span>Preview mode · Solve workspace in Step 3</span>
            </div>
          </>
        )}
        {isComputing && (
          <>
            <span className="hidden h-4 w-px bg-[#272b34] lg:inline-block" />
            <div className="hidden items-center gap-2 font-mono text-[10px] text-sky-300 lg:flex">
              <span className="h-2 w-2 animate-pulse rounded-full bg-sky-400" />
              <span>Solving workspace...</span>
            </div>
          </>
        )}
        {workspaceSolved && !isComputing && m && (
          <>
            <span className="hidden h-4 w-px bg-[#272b34] lg:inline-block" />
            <div className="hidden items-center gap-4 font-mono text-[11px] tabular lg:flex">
              {activeSolved && solvedVolume && (
                <div className="flex items-center gap-1.5" title="Feasible task-space volume where SE(3) reachability density ρ(p) ≥ threshold">
                  <span
                    className={`h-2 w-2 rounded-full ${
                      activeSolved.volumeLiters > 0 ? "bg-emerald-500" : "bg-red-500"
                    }`}
                  />
                  <span className="text-zinc-400">
                    Feasible (ρ≥{minReachabilityPct}%)
                  </span>
                  <span className="font-semibold text-emerald-400">
                    {activeSolved.volumeLiters} L
                  </span>
                </div>
              )}
              <div className="flex items-center gap-1.5" title="Total reachable kinematic workspace volume">
                <span className={`h-2 w-2 rounded-full ${statusDot}`} />
                <span className="text-zinc-400">Reach Env</span>
                <span className="text-zinc-200">{m.totalReachableVolumeLiters} L</span>
              </div>
              {(analysis?.task.requiredEeRollDeg ?? 0) > 0 && (
                <div
                  className="flex items-center gap-1.5"
                  title="Fraction of poses supporting continuous axial rotation Rz(θz) about tool0 +Z axis"
                >
                  <span className="text-zinc-400">
                    Rz ±{analysis.task.requiredEeRollDeg}°
                  </span>
                  <span
                    className={
                      m.rollPassPct >= 40
                        ? "text-emerald-400"
                        : m.rollPassPct > 0
                        ? "text-amber-400"
                        : "text-red-400"
                    }
                  >
                    {m.rollPassPct}%
                  </span>
                </div>
              )}
              {(m.singleBranchContinuous ||
                (analysis?.task.maxCartesianSpeedMs ?? 0) > 0 ||
                (analysis?.task.maxAngularSpeedDegS ?? 0) > 0) && (
                <div
                  className="flex items-center gap-1.5"
                  title="Single-branch continuity & guaranteed isotropic linear/angular TCP velocity within URDF joint speed limits"
                >
                  {m.singleBranchContinuous && (
                    <span className="rounded bg-emerald-500/15 px-1 py-0.5 text-[9px] font-semibold text-emerald-300">
                      1-BRANCH
                    </span>
                  )}
                  <span className="text-zinc-400">v/ω</span>
                  <span className="text-zinc-200">
                    {m.meanMaxLinearSpeedMs.toFixed(2)}m/s · {m.meanMaxAngularSpeedDegS}°/s
                  </span>
                </div>
              )}
              <div className="flex items-center gap-1.5" title="Mean normalized Yoshikawa manipulability w / w_max">
                <span className="text-zinc-400">w/w_max</span>
                <span className="text-zinc-200">
                  {(m.meanManipulabilityNorm * 100).toFixed(0)}%
                </span>
              </div>
              <div className="flex items-center gap-1.5" title="Peak static gravity torque utilization ‖τ_g / τ_max‖∞">
                <span className="text-zinc-400">τ/τ_max</span>
                <span
                  className={
                    m.maxTorqueUtilizationPct > 100
                      ? "font-semibold text-red-400"
                      : m.maxTorqueUtilizationPct > 75
                      ? "text-amber-400"
                      : "text-zinc-200"
                  }
                >
                  {m.maxTorqueUtilizationPct}%
                </span>
              </div>
            </div>
          </>
        )}
      </div>

      {/* Right: Functional Actions */}
      <div className="flex items-center gap-1.5 shrink-0">
        <button
          onClick={onOpenEnvision}
          className="flex items-center gap-1.5 rounded border border-[#2d323e] bg-[#1a1d24] px-2.5 py-1 text-[11px] font-medium text-zinc-200 transition hover:border-zinc-500 hover:bg-[#222630]"
        >
          <SlidersHorizontal className="h-3.5 w-3.5 text-zinc-400" />
          <span>Optimize</span>
          {bestCandidate && bestCandidate.deltaCoveragePct > 2 && (
            <span className="font-mono text-[10px] font-semibold text-emerald-400">
              +{bestCandidate.deltaCoveragePct.toFixed(0)}%
            </span>
          )}
        </button>

        <button
          onClick={onOpenReport}
          className="flex items-center gap-1.5 rounded border border-[#2d323e] bg-[#1a1d24] px-2.5 py-1 text-[11px] font-medium text-zinc-200 transition hover:border-zinc-500 hover:bg-[#222630]"
        >
          <BarChart3 className="h-3.5 w-3.5 text-zinc-400" />
          <span>Report</span>
        </button>

        <button
          onClick={onDownloadUrdf}
          title="Export active robot as ROS 2 .urdf"
          className="hidden items-center gap-1.5 rounded border border-[#2d323e] bg-[#1a1d24] px-2.5 py-1 text-[11px] font-medium text-zinc-300 transition hover:border-zinc-500 hover:text-white sm:flex"
        >
          <Download className="h-3.5 w-3.5 text-zinc-400" />
          <span>.URDF</span>
        </button>
      </div>
    </header>
  );
}
