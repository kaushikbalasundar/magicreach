"use client";

import React from "react";
import {
  AlertTriangle,
  CheckCircle2,
  Download,
  FileCode2,
  FileJson,
  FileText,
  Sparkles,
  X,
} from "lucide-react";
import {
  buildExecutiveSummary30s,
  type ConfigCandidate,
  type RobotModel,
  type WorkspaceAnalysisResult,
} from "@/lib/kinematics";
import {
  exportReportHtml,
  exportReportJson,
  exportReportMarkdown,
} from "@/lib/report/exporter";

interface ReportDrawerProps {
  open: boolean;
  onClose: () => void;
  robot: RobotModel;
  analysis: WorkspaceAnalysisResult | null;
  candidates: ConfigCandidate[];
  onApplyCandidate: (candidate: ConfigCandidate) => void;
}

function downloadBlob(content: string, filename: string, mime: string) {
  const blob = new Blob([content], { type: mime });
  const url = URL.createObjectURL(blob);
  const a = document.createElement("a");
  a.href = url;
  a.download = filename;
  a.click();
  URL.revokeObjectURL(url);
}

export function ReportDrawer({
  open,
  onClose,
  robot,
  analysis,
  candidates,
  onApplyCandidate,
}: ReportDrawerProps) {
  if (!open || !analysis) return null;

  const m = analysis.metrics;
  const brief = buildExecutiveSummary30s(robot, analysis, candidates);
  const topCandidate = candidates[0] ?? null;
  const maxHist = Math.max(1, ...m.manipulabilityHistogram.map((b) => b.count));

  // Target Grid failure breakdown
  const totalGrid = Math.max(1, analysis.targetGrid.length);
  const passCount = analysis.targetGrid.filter((g) => g.useful).length;
  const reachFail = analysis.targetGrid.filter((g) => !g.reachable).length;
  const approachFail = analysis.targetGrid.filter((g) => g.reachable && !g.meetsApproach).length;
  const colFail = analysis.targetGrid.filter(
    (g) => g.reachable && g.meetsApproach && !g.collisionFree
  ).length;
  const torqueFail = analysis.targetGrid.filter(
    (g) => g.reachable && g.meetsApproach && g.collisionFree && !g.torqueFeasible
  ).length;
  const dexFail = analysis.targetGrid.filter(
    (g) =>
      g.reachable && g.meetsApproach && g.collisionFree && g.torqueFeasible && !g.dexterous
  ).length;

  const breakdown = [
    { label: "Useful (Passes All)", count: passCount, color: "#10b981" },
    { label: "Out of Reach", count: reachFail, color: "#ef4444" },
    { label: "Approach Tilt Fail", count: approachFail, color: "#f59e0b" },
    { label: "Obstacle Collision", count: colFail, color: "#f97316" },
    { label: "Torque Overload", count: torqueFail, color: "#ec4899" },
    { label: "Near Singularity", count: dexFail, color: "#8b5cf6" },
  ].filter((x) => x.count > 0);

  const verdictBadge =
    m.verdict === "optimal"
      ? "bg-emerald-500/20 text-emerald-300 border-emerald-500/40"
      : m.verdict === "viable"
      ? "bg-sky-500/20 text-sky-300 border-sky-500/40"
      : m.verdict === "marginal"
      ? "bg-amber-500/20 text-amber-300 border-amber-500/40"
      : "bg-rose-500/20 text-rose-300 border-rose-500/40";

  return (
    <div className="fixed inset-0 z-40 flex justify-end bg-black/55 backdrop-blur-[2px]">
      <div className="flex h-full w-full max-w-3xl flex-col border-l border-slate-800 bg-[#090e1a] shadow-2xl">
        {/* Drawer Header */}
        <div className="flex items-center justify-between border-b border-slate-800 px-6 py-4">
          <div>
            <div className="flex items-center gap-2.5">
              <h2 className="text-base font-bold text-white">
                Interactive Kinematic Analysis Report
              </h2>
              <span
                className={`rounded-full border px-2.5 py-0.5 text-[11px] font-bold uppercase ${verdictBadge}`}
              >
                {m.verdict}
              </span>
            </div>
            <p className="mt-0.5 text-xs text-slate-400">
              {robot.name} • {analysis.mount.label} • Computed in {analysis.computeTimeMs} ms
            </p>
          </div>
          <div className="flex items-center gap-2">
            <button
              onClick={() =>
                downloadBlob(
                  exportReportHtml(robot, analysis, candidates),
                  `magicreach-${robot.id}-report.html`,
                  "text/html"
                )
              }
              className="flex items-center gap-1.5 rounded-lg border border-sky-500/40 bg-sky-500/15 px-2.5 py-1.5 text-xs font-medium text-sky-200 hover:bg-sky-500/25"
            >
              <FileCode2 className="h-3.5 w-3.5" /> HTML
            </button>
            <button
              onClick={() =>
                downloadBlob(
                  exportReportMarkdown(robot, analysis, candidates),
                  `magicreach-${robot.id}-report.md`,
                  "text/markdown"
                )
              }
              className="flex items-center gap-1.5 rounded-lg border border-slate-700 bg-slate-900 px-2.5 py-1.5 text-xs font-medium text-slate-200 hover:bg-slate-800"
            >
              <FileText className="h-3.5 w-3.5" /> MD
            </button>
            <button
              onClick={() =>
                downloadBlob(
                  exportReportJson(robot, analysis, candidates),
                  `magicreach-${robot.id}-report.json`,
                  "application/json"
                )
              }
              className="flex items-center gap-1.5 rounded-lg border border-slate-700 bg-slate-900 px-2.5 py-1.5 text-xs font-medium text-slate-200 hover:bg-slate-800"
            >
              <FileJson className="h-3.5 w-3.5" /> JSON
            </button>
            <button
              onClick={onClose}
              className="ml-1 rounded-lg p-1.5 text-slate-400 hover:bg-slate-800 hover:text-white"
            >
              <X className="h-4 w-4" />
            </button>
          </div>
        </div>

        {/* Report Body */}
        <div className="flex-1 space-y-6 overflow-y-auto p-6">
          {/* 30-Second Executive Decision Brief */}
          <div
            className={`rounded-2xl border p-4 shadow-lg ${
              brief.decision === "GO"
                ? "border-emerald-500/40 bg-gradient-to-br from-emerald-500/12 via-slate-900/90 to-slate-950"
                : brief.decision === "CONDITIONAL"
                ? "border-sky-500/40 bg-gradient-to-br from-sky-500/12 via-slate-900/90 to-slate-950"
                : "border-amber-500/40 bg-gradient-to-br from-amber-500/12 via-slate-900/90 to-slate-950"
            }`}
          >
            <div className="flex flex-wrap items-start justify-between gap-3">
              <div className="space-y-1">
                <div className="flex items-center gap-2">
                  <span className="text-[10px] font-bold uppercase tracking-widest text-slate-400">
                    30-Second Decision Brief
                  </span>
                  <span
                    className={`rounded-full px-2 py-0.5 text-[10px] font-extrabold tracking-wider ${
                      brief.decision === "GO"
                        ? "bg-emerald-500 text-slate-950"
                        : brief.decision === "CONDITIONAL"
                        ? "bg-sky-400 text-slate-950"
                        : "bg-rose-500 text-white"
                    }`}
                  >
                    {brief.decision}
                  </span>
                </div>
                <h3 className="text-sm font-bold text-white">{brief.headline}</h3>
              </div>

              {topCandidate && brief.potentialGainPct >= 5 && (
                <button
                  onClick={() => {
                    onApplyCandidate(topCandidate);
                    onClose();
                  }}
                  className="shrink-0 rounded-lg bg-emerald-500 px-3 py-1.5 text-xs font-bold text-slate-950 shadow transition hover:bg-emerald-400"
                >
                  Apply Top Fix (+{brief.potentialGainPct}%)
                </button>
              )}
            </div>

            <div className="mt-3 space-y-1.5 text-xs leading-relaxed">
              <p className="text-slate-300">
                <span className="font-semibold text-slate-100">Why: </span>
                {brief.diagnosis}
              </p>
              <p className="text-sky-200">
                <span className="font-semibold text-sky-300">Next Step: </span>
                {brief.topAction}
              </p>
            </div>

            <div className="mt-3.5 grid grid-cols-2 gap-2 sm:grid-cols-4">
              {brief.checks.map((chk) => {
                const badgeCls =
                  chk.status === "pass"
                    ? "bg-emerald-500/20 text-emerald-300 border-emerald-500/40"
                    : chk.status === "warn"
                    ? "bg-amber-500/20 text-amber-300 border-amber-500/40"
                    : "bg-rose-500/20 text-rose-300 border-rose-500/40";
                return (
                  <div
                    key={chk.label}
                    className="rounded-xl border border-slate-800/90 bg-slate-950/70 p-2.5"
                  >
                    <div className="flex items-center justify-between gap-1">
                      <span className="text-[10px] font-semibold uppercase text-slate-400">
                        {chk.label}
                      </span>
                      <span
                        className={`rounded border px-1.5 py-0.2 text-[9px] font-bold uppercase ${badgeCls}`}
                      >
                        {chk.status}
                      </span>
                    </div>
                    <div className="mt-1 font-mono text-lg font-bold text-white">
                      {chk.value}
                    </div>
                    <div className="text-[10px] text-slate-500">{chk.detail}</div>
                  </div>
                );
              })}
            </div>
          </div>

          {/* 4 KPI Cards */}
          <div className="grid grid-cols-2 gap-3 sm:grid-cols-4">
            <div className="rounded-xl border border-slate-800 bg-slate-900/70 p-3.5">
              <div className="text-[11px] font-medium uppercase tracking-wider text-slate-400">
                Useful Target Coverage
              </div>
              <div className="mt-1 font-mono text-2xl font-bold text-emerald-400">
                {m.targetCoveragePct}%
              </div>
              <div className="text-[11px] text-slate-500">
                Raw reach: {m.targetReachOnlyPct}%
              </div>
            </div>

            <div className="rounded-xl border border-slate-800 bg-slate-900/70 p-3.5">
              <div className="text-[11px] font-medium uppercase tracking-wider text-slate-400">
                Useful Volume
              </div>
              <div className="mt-1 font-mono text-2xl font-bold text-sky-400">
                {m.usefulVolumeLiters} L
              </div>
              <div className="text-[11px] text-slate-500">
                of {m.totalReachableVolumeLiters} L total
              </div>
            </div>

            <div className="rounded-xl border border-slate-800 bg-slate-900/70 p-3.5">
              <div className="text-[11px] font-medium uppercase tracking-wider text-slate-400">
                Manipulability
              </div>
              <div className="mt-1 font-mono text-2xl font-bold text-indigo-300">
                {(m.meanManipulabilityNorm * 100).toFixed(0)}%
              </div>
              <div className="text-[11px] text-slate-500">
                Isotropy: {(m.meanIsotropy * 100).toFixed(0)}%
              </div>
            </div>

            <div className="rounded-xl border border-slate-800 bg-slate-900/70 p-3.5">
              <div className="text-[11px] font-medium uppercase tracking-wider text-slate-400">
                Peak Static Torque
              </div>
              <div
                className={`mt-1 font-mono text-2xl font-bold ${
                  m.maxTorqueUtilizationPct > 100
                    ? "text-rose-400"
                    : m.maxTorqueUtilizationPct > 75
                    ? "text-amber-400"
                    : "text-emerald-300"
                }`}
              >
                {m.maxTorqueUtilizationPct}%
              </div>
              <div className="text-[11px] text-slate-500">
                Payload: {analysis.task.payloadKg} kg
              </div>
            </div>
          </div>

          {/* Bottlenecks */}
          <div className="rounded-xl border border-slate-800 bg-slate-900/50 p-4">
            <h3 className="mb-2.5 text-xs font-bold uppercase tracking-wider text-slate-300">
              Engineering Diagnostics &amp; Bottlenecks
            </h3>
            <div className="space-y-2">
              {m.bottlenecks.map((b, i) => {
                const ok = b.startsWith("All target");
                return (
                  <div
                    key={i}
                    className={`flex items-start gap-2.5 rounded-lg border px-3 py-2 text-xs ${
                      ok
                        ? "border-emerald-500/30 bg-emerald-500/10 text-emerald-200"
                        : "border-amber-500/25 bg-amber-500/10 text-amber-100"
                    }`}
                  >
                    {ok ? (
                      <CheckCircle2 className="mt-0.5 h-4 w-4 shrink-0 text-emerald-400" />
                    ) : (
                      <AlertTriangle className="mt-0.5 h-4 w-4 shrink-0 text-amber-400" />
                    )}
                    <span>{b}</span>
                  </div>
                );
              })}
            </div>
          </div>

          {/* Visual Charts Row */}
          <div className="grid grid-cols-1 gap-4 md:grid-cols-2">
            {/* Target Grid Constraint Breakdown */}
            <div className="rounded-xl border border-slate-800 bg-slate-900/50 p-4">
              <h3 className="mb-3 text-xs font-bold uppercase tracking-wider text-slate-300">
                Target Zone Constraint Breakdown ({analysis.targetGrid.length} IK probes)
              </h3>
              {/* Stacked horizontal bar */}
              <div className="mb-3 flex h-4 w-full overflow-hidden rounded-full bg-slate-800">
                {breakdown.map((seg) => (
                  <div
                    key={seg.label}
                    style={{
                      width: `${(seg.count / totalGrid) * 100}%`,
                      backgroundColor: seg.color,
                    }}
                    title={`${seg.label}: ${seg.count} pts`}
                  />
                ))}
              </div>
              <div className="space-y-1.5">
                {breakdown.map((seg) => (
                  <div key={seg.label} className="flex items-center justify-between text-xs">
                    <span className="flex items-center gap-2 text-slate-300">
                      <span
                        className="h-2.5 w-2.5 rounded-full"
                        style={{ backgroundColor: seg.color }}
                      />
                      {seg.label}
                    </span>
                    <span className="font-mono text-slate-400">
                      {seg.count} pts ({Math.round((seg.count / totalGrid) * 100)}%)
                    </span>
                  </div>
                ))}
              </div>
            </div>

            {/* Yoshikawa Manipulability Histogram */}
            <div className="rounded-xl border border-slate-800 bg-slate-900/50 p-4">
              <h3 className="mb-3 text-xs font-bold uppercase tracking-wider text-slate-300">
                Yoshikawa Manipulability Distribution
              </h3>
              <div className="flex h-32 items-end gap-2.5 pt-2">
                {m.manipulabilityHistogram.map((bin, idx) => {
                  const pct = Math.max(6, Math.round((bin.count / maxHist) * 100));
                  const barColors = [
                    "from-rose-500 to-amber-500",
                    "from-amber-400 to-sky-400",
                    "from-sky-400 to-cyan-400",
                    "from-cyan-400 to-emerald-400",
                    "from-emerald-400 to-lime-300",
                  ];
                  return (
                    <div key={bin.bin} className="flex h-full flex-1 flex-col items-center justify-end gap-1">
                      <span className="font-mono text-[10px] text-slate-400">{bin.count}</span>
                      <div
                        className={`w-full rounded-t-md bg-gradient-to-t ${barColors[idx]} transition-all`}
                        style={{ height: `${pct * 0.78}%` }}
                      />
                      <span className="text-[10px] text-slate-400">{bin.bin}</span>
                    </div>
                  );
                })}
              </div>
            </div>
          </div>

          {/* Joint Utilization & Static Torque Matrix */}
          <div className="rounded-xl border border-slate-800 bg-slate-900/50 p-4">
            <h3 className="mb-3 text-xs font-bold uppercase tracking-wider text-slate-300">
              Joint Range Utilization &amp; Static Torque Load
            </h3>
            <div className="space-y-3">
              {m.jointUtilization.map((j) => {
                const span = Math.max(1, j.upperDeg - j.lowerDeg);
                const leftPct = Math.max(0, Math.min(100, ((j.usedMinDeg - j.lowerDeg) / span) * 100));
                const widthPct = Math.max(3, Math.min(100 - leftPct, ((j.usedMaxDeg - j.usedMinDeg) / span) * 100));
                return (
                  <div key={j.name} className="space-y-1">
                    <div className="flex items-center justify-between text-xs">
                      <span className="font-mono font-medium text-slate-200">{j.name}</span>
                      <div className="flex items-center gap-3 font-mono text-[11px]">
                        <span className="text-slate-400">
                          {j.usedMinDeg}°..{j.usedMaxDeg}°{" "}
                          <span className="text-slate-600">
                            ({j.lowerDeg}°..{j.upperDeg}°)
                          </span>
                        </span>
                        <span
                          className={
                            j.torquePct > 100
                              ? "font-bold text-rose-400"
                              : j.torquePct > 75
                              ? "text-amber-300"
                              : "text-emerald-300"
                          }
                        >
                          {j.peakTorqueNm}/{j.effortLimitNm} N·m ({j.torquePct}%)
                        </span>
                      </div>
                    </div>
                    <div className="relative h-2 w-full overflow-hidden rounded-full bg-slate-800">
                      <div
                        className="absolute top-0 bottom-0 rounded-full bg-gradient-to-r from-sky-400 to-indigo-400"
                        style={{ left: `${leftPct}%`, width: `${widthPct}%` }}
                      />
                    </div>
                  </div>
                );
              })}
            </div>
          </div>

          {/* Envisioned Configurations & Cross-Arm Benchmark */}
          {candidates.length > 0 && (
            <div className="rounded-xl border border-slate-800 bg-slate-900/50 p-4">
              <div className="mb-3 flex items-center justify-between">
                <h3 className="flex items-center gap-1.5 text-xs font-bold uppercase tracking-wider text-slate-300">
                  <Sparkles className="h-3.5 w-3.5 text-purple-400" />
                  Top Envisioned Configurations &amp; Alternative Arms
                </h3>
                <span className="text-[11px] text-slate-500">Click Apply to load in 3D</span>
              </div>
              <div className="overflow-x-auto">
                <table className="w-full text-left text-xs">
                  <thead>
                    <tr className="border-b border-slate-800 text-[11px] text-slate-400">
                      <th className="pb-2 pr-3">Configuration</th>
                      <th className="pb-2 pr-3">Arm</th>
                      <th className="pb-2 pr-3">Coverage</th>
                      <th className="pb-2 pr-3">Dexterity</th>
                      <th className="pb-2 pr-3">Torque</th>
                      <th className="pb-2 text-right">Action</th>
                    </tr>
                  </thead>
                  <tbody className="divide-y divide-slate-800/70">
                    {candidates.slice(0, 8).map((c) => (
                      <tr key={c.id} className="hover:bg-slate-800/40">
                        <td className="py-2.5 pr-2">
                          <div className="font-medium text-slate-100">{c.title}</div>
                          <div className="text-[10px] text-slate-500">{c.mount.label}</div>
                        </td>
                        <td className="py-2.5 pr-2 text-slate-300">
                          {c.robotName}
                          <span className="ml-1.5 rounded bg-slate-800 px-1 py-0.5 text-[9px] uppercase text-slate-400">
                            {c.category}
                          </span>
                        </td>
                        <td className="py-2.5 pr-2 font-mono font-bold text-emerald-400">
                          {c.targetCoveragePct}%
                          {c.deltaCoveragePct !== 0 && (
                            <span
                              className={`ml-1 text-[10px] ${
                                c.deltaCoveragePct > 0 ? "text-emerald-300" : "text-slate-500"
                              }`}
                            >
                              ({c.deltaCoveragePct > 0 ? "+" : ""}
                              {c.deltaCoveragePct}%)
                            </span>
                          )}
                        </td>
                        <td className="py-2.5 pr-2 font-mono text-sky-300">
                          {(c.meanManipulabilityNorm * 100).toFixed(0)}%
                        </td>
                        <td className="py-2.5 pr-2 font-mono text-slate-300">
                          {c.maxTorqueUtilizationPct}%
                        </td>
                        <td className="py-2.5 text-right">
                          <button
                            onClick={() => {
                              onApplyCandidate(c);
                              onClose();
                            }}
                            className="rounded-md bg-sky-500/20 px-2.5 py-1 text-[11px] font-semibold text-sky-300 hover:bg-sky-500/30"
                          >
                            Apply
                          </button>
                        </td>
                      </tr>
                    ))}
                  </tbody>
                </table>
              </div>
            </div>
          )}

          {/* CLI / Agent note */}
          <div className="flex items-center justify-between rounded-xl border border-slate-800 bg-slate-950/70 px-4 py-3 text-[11px] text-slate-400">
            <span>
              Automate this check in CI or AI agents via{" "}
              <code className="text-sky-300">pixi run cli analyze --arm {robot.id} --brief</code> (see{" "}
              <code className="text-purple-300">AGENTS.md</code>).
            </span>
            <Download className="h-4 w-4 shrink-0 text-slate-500" />
          </div>
        </div>
      </div>
    </div>
  );
}
