"use client";

import React from "react";
import {
  BarChart3,
  Cpu,
  Download,
  Settings,
  Sparkles,
  Wand2,
} from "lucide-react";
import type {
  ConfigCandidate,
  RobotModel,
  WorkspaceAnalysisResult,
} from "@/lib/kinematics";

interface HeaderBarProps {
  robot: RobotModel;
  analysis: WorkspaceAnalysisResult | null;
  bestCandidate: ConfigCandidate | null;
  onOpenReport: () => void;
  onOpenEnvision: () => void;
  onOpenSettings: () => void;
  onDownloadUrdf: () => void;
  llmLabel: string;
}

export function HeaderBar({
  robot,
  analysis,
  bestCandidate,
  onOpenReport,
  onOpenEnvision,
  onOpenSettings,
  onDownloadUrdf,
  llmLabel,
}: HeaderBarProps) {
  const verdict = analysis?.metrics.verdict;
  const coverage = analysis?.metrics.targetCoveragePct;

  const verdictStyle =
    verdict === "optimal"
      ? "border-emerald-500/40 bg-emerald-500/15 text-emerald-300"
      : verdict === "viable"
      ? "border-sky-500/40 bg-sky-500/15 text-sky-300"
      : verdict === "marginal"
      ? "border-amber-500/40 bg-amber-500/15 text-amber-300"
      : "border-rose-500/40 bg-rose-500/15 text-rose-300";

  return (
    <header className="flex h-14 shrink-0 items-center justify-between border-b border-slate-800/90 bg-[#090e1a]/95 px-4 backdrop-blur-md">
      {/* Brand + Active Arm Summary */}
      <div className="flex items-center gap-4 min-w-0">
        <div className="flex items-center gap-2.5 shrink-0">
          <div className="flex h-8 w-8 items-center justify-center rounded-xl bg-gradient-to-br from-sky-400 via-indigo-500 to-fuchsia-500 shadow-lg shadow-sky-500/20">
            <Wand2 className="h-4 w-4 text-white" />
          </div>
          <div>
            <div className="flex items-center gap-1.5">
              <span className="text-sm font-bold tracking-tight text-white">
                MagicReach
              </span>
              <span className="rounded-full bg-sky-500/15 px-1.5 py-0.5 text-[10px] font-semibold text-sky-300 ring-1 ring-sky-500/30">
                3D Studio
              </span>
            </div>
            <p className="text-[10px] text-slate-400">
              AI Robotic Workspace &amp; Reach Optimizer
            </p>
          </div>
        </div>

        <div className="hidden h-6 w-px bg-slate-800 md:block" />

        <div className="hidden items-center gap-2.5 truncate md:flex">
          <span
            className="h-2.5 w-2.5 shrink-0 rounded-full ring-2 ring-white/10"
            style={{ backgroundColor: robot.accentColor }}
          />
          <span className="truncate text-xs font-semibold text-slate-100">
            {robot.name}
          </span>
          <span className="rounded-md bg-slate-900 px-2 py-0.5 font-mono text-[11px] text-slate-400 ring-1 ring-slate-800">
            {robot.dof}-DOF • {(robot.maxReachM * 1000).toFixed(0)}mm • {robot.payloadKg}kg
          </span>

          {analysis && verdict && (
            <span
              className={`rounded-full border px-2.5 py-0.5 text-[11px] font-semibold uppercase tracking-wide ${verdictStyle}`}
            >
              {verdict} • {coverage}%
            </span>
          )}
        </div>
      </div>

      {/* Right Actions */}
      <div className="flex items-center gap-2 shrink-0">
        <button
          onClick={onOpenEnvision}
          className="flex items-center gap-1.5 rounded-lg border border-purple-500/40 bg-purple-500/15 px-3 py-1.5 text-xs font-medium text-purple-200 transition hover:bg-purple-500/25"
        >
          <Sparkles className="h-3.5 w-3.5 text-purple-300" />
          <span className="hidden sm:inline">Envision Configs</span>
          {bestCandidate && bestCandidate.deltaCoveragePct > 2 && (
            <span className="rounded-full bg-emerald-500/25 px-1.5 py-0.5 font-mono text-[10px] font-bold text-emerald-300">
              +{bestCandidate.deltaCoveragePct.toFixed(0)}%
            </span>
          )}
        </button>

        <button
          onClick={onOpenReport}
          className="flex items-center gap-1.5 rounded-lg border border-sky-500/40 bg-sky-500/15 px-3 py-1.5 text-xs font-medium text-sky-200 transition hover:bg-sky-500/25"
        >
          <BarChart3 className="h-3.5 w-3.5 text-sky-300" />
          <span className="hidden sm:inline">Kinematic Report</span>
        </button>

        <button
          onClick={onDownloadUrdf}
          title="Export active robot as a ROS2-compatible .urdf file"
          className="hidden items-center gap-1.5 rounded-lg border border-slate-800 bg-slate-900/90 px-2.5 py-1.5 text-xs font-medium text-slate-300 transition hover:border-slate-700 hover:text-white lg:flex"
        >
          <Download className="h-3.5 w-3.5" />
          .URDF
        </button>

        <button
          onClick={onOpenSettings}
          title="Configure AI provider (Gemini, OpenAI, Anthropic, or Local Built-in)"
          className="flex items-center gap-1.5 rounded-lg border border-slate-800 bg-slate-900/90 px-2.5 py-1.5 text-xs font-medium text-slate-300 transition hover:border-slate-700 hover:text-white"
        >
          <Cpu className="h-3.5 w-3.5 text-emerald-400" />
          <span className="hidden xl:inline">{llmLabel}</span>
          <Settings className="h-3.5 w-3.5 text-slate-400" />
        </button>
      </div>
    </header>
  );
}
