"use client";

import React from "react";
import {
  AlertTriangle,
  CheckCircle2,
  FileCode2,
  FileJson,
  FileText,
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
  onExportMap?: (format: "pcd" | "csv" | "ply" | "workpiece_ply") => Promise<void>;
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
  onExportMap,
}: ReportDrawerProps) {
  if (!open || !analysis) return null;

  const m = analysis.metrics;
  const brief = buildExecutiveSummary30s(robot, analysis, candidates);
  const topCandidate = candidates[0] ?? null;
  const maxHist = Math.max(1, ...m.manipulabilityHistogram.map((b) => b.count));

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
  const velFail = analysis.targetGrid.filter(
    (g) =>
      g.reachable &&
      g.meetsApproach &&
      g.collisionFree &&
      g.torqueFeasible &&
      !g.velocityFeasible
  ).length;
  const rollFail = analysis.targetGrid.filter(
    (g) =>
      g.reachable &&
      g.meetsApproach &&
      g.collisionFree &&
      g.torqueFeasible &&
      g.velocityFeasible &&
      !g.meetsRoll
  ).length;
  const dexFail = analysis.targetGrid.filter(
    (g) =>
      g.reachable &&
      g.meetsApproach &&
      g.collisionFree &&
      g.torqueFeasible &&
      g.velocityFeasible &&
      g.meetsRoll &&
      !g.dexterous
  ).length;

  const breakdown = [
    { label: "Pass", count: passCount, color: "#22c55e" },
    { label: "Out of Reach", count: reachFail, color: "#ef4444" },
    { label: "Approach Tilt", count: approachFail, color: "#eab308" },
    { label: "Collision", count: colFail, color: "#f97316" },
    { label: "Torque Overload", count: torqueFail, color: "#ec4899" },
    { label: "Velocity Limit", count: velFail, color: "#14b8a6" },
    { label: "Tool-Z Spin (Rz) Limit", count: rollFail, color: "#38bdf8" },
    { label: "Near Singularity", count: dexFail, color: "#6366f1" },
  ].filter((x) => x.count > 0);

  return (
    <div className="fixed inset-0 z-40 flex justify-end bg-black/60">
      <div className="flex h-full w-full max-w-3xl flex-col border-l border-[#272b34] bg-[#13151a] text-xs">
        {/* Drawer Header */}
        <div className="flex items-center justify-between border-b border-[#252830] px-5 py-3.5">
          <div>
            <div className="flex items-center gap-2">
              <h2 className="text-sm font-semibold text-zinc-100">
                Kinematic Analysis Report
              </h2>
              <span className="rounded border border-[#2d323e] bg-[#1a1d24] px-2 py-0.5 font-mono text-[10px] uppercase text-zinc-300">
                {m.verdict}
              </span>
            </div>
            <p className="mt-0.5 font-mono text-[11px] text-zinc-500">
              {robot.name} · {analysis.mount.label} · {analysis.computeTimeMs} ms
            </p>
          </div>

          <div className="flex items-center gap-1.5">
            <button
              onClick={() =>
                downloadBlob(
                  exportReportHtml(robot, analysis, candidates),
                  `magicreach-${robot.id}-report.html`,
                  "text/html"
                )
              }
              className="flex items-center gap-1 rounded border border-[#2d323e] bg-[#1a1d24] px-2.5 py-1 text-[11px] text-zinc-200 hover:border-zinc-500"
            >
              <FileCode2 className="h-3.5 w-3.5 text-zinc-400" /> HTML
            </button>
            <button
              onClick={() =>
                downloadBlob(
                  exportReportMarkdown(robot, analysis, candidates),
                  `magicreach-${robot.id}-report.md`,
                  "text/markdown"
                )
              }
              className="flex items-center gap-1 rounded border border-[#2d323e] bg-[#1a1d24] px-2.5 py-1 text-[11px] text-zinc-200 hover:border-zinc-500"
            >
              <FileText className="h-3.5 w-3.5 text-zinc-400" /> MD
            </button>
            <button
              onClick={() =>
                downloadBlob(
                  exportReportJson(robot, analysis, candidates),
                  `magicreach-${robot.id}-report.json`,
                  "application/json"
                )
              }
              className="flex items-center gap-1 rounded border border-[#2d323e] bg-[#1a1d24] px-2.5 py-1 text-[11px] text-zinc-200 hover:border-zinc-500"
            >
              <FileJson className="h-3.5 w-3.5 text-zinc-400" /> JSON
            </button>
            {onExportMap && (
              <>
                <button
                  onClick={() => onExportMap("pcd")}
                  title="Export reachability cloud as PCL v0.7 ASCII .pcd (compatible with Open3D & PCL)"
                  className="flex items-center gap-1 rounded border border-[#2d323e] bg-[#1a1d24] px-2.5 py-1 text-[11px] text-cyan-300 hover:border-cyan-500/60"
                >
                  .PCD
                </button>
                <button
                  onClick={() => onExportMap("csv")}
                  title="Export all workspace samples and reachability metrics as CSV"
                  className="flex items-center gap-1 rounded border border-[#2d323e] bg-[#1a1d24] px-2.5 py-1 text-[11px] text-emerald-300 hover:border-emerald-500/60"
                >
                  .CSV
                </button>
              </>
            )}
            <button
              onClick={onClose}
              className="ml-1 rounded p-1 text-zinc-400 hover:bg-[#222630] hover:text-white"
            >
              <X className="h-4 w-4" />
            </button>
          </div>
        </div>

        {/* Report Body */}
        <div className="flex-1 space-y-5 overflow-y-auto p-5">
          {/* Decision Brief */}
          <div className="rounded border border-[#2d323e] bg-[#171a21] p-4">
            <div className="flex flex-wrap items-start justify-between gap-3">
              <div>
                <div className="flex items-center gap-2">
                  <span className="font-mono text-[10px] font-semibold uppercase tracking-wider text-zinc-400">
                    Decision Brief
                  </span>
                  <span
                    className={`rounded px-1.5 py-0.5 font-mono text-[10px] font-bold ${
                      brief.decision === "GO"
                        ? "bg-emerald-500/20 text-emerald-300"
                        : brief.decision === "CONDITIONAL"
                        ? "bg-amber-500/20 text-amber-300"
                        : "bg-red-500/20 text-red-300"
                    }`}
                  >
                    {brief.decision}
                  </span>
                </div>
                <h3 className="mt-1 text-sm font-semibold text-zinc-100">
                  {brief.headline}
                </h3>
              </div>

              {topCandidate && brief.potentialGainPct >= 5 && (
                <button
                  onClick={() => {
                    onApplyCandidate(topCandidate);
                    onClose();
                  }}
                  className="shrink-0 rounded bg-blue-600 px-3 py-1.5 text-[11px] font-medium text-white transition hover:bg-blue-500"
                >
                  Apply Top Fix (+{brief.potentialGainPct}%)
                </button>
              )}
            </div>

            <div className="mt-2.5 space-y-1 text-xs text-zinc-300">
              <p>
                <span className="font-medium text-zinc-100">Why: </span>
                {brief.diagnosis}
              </p>
              <p>
                <span className="font-medium text-zinc-100">Next Step: </span>
                {brief.topAction}
              </p>
            </div>

            <div className="mt-3.5 grid grid-cols-2 gap-2 sm:grid-cols-4">
              {brief.checks.map((chk) => (
                <div
                  key={chk.label}
                  className="rounded border border-[#252830] bg-[#101216] p-2.5"
                >
                  <div className="flex items-center justify-between">
                    <span className="text-[10px] text-zinc-400">{chk.label}</span>
                    <span
                      className={`font-mono text-[9px] font-semibold uppercase ${
                        chk.status === "pass"
                          ? "text-emerald-400"
                          : chk.status === "warn"
                          ? "text-amber-400"
                          : "text-red-400"
                      }`}
                    >
                      {chk.status}
                    </span>
                  </div>
                  <div className="mt-1 font-mono text-base font-semibold text-zinc-100 tabular">
                    {chk.value}
                  </div>
                  <div className="text-[10px] text-zinc-500">{chk.detail}</div>
                </div>
              ))}
            </div>

            <div className="mt-2 grid grid-cols-3 gap-2">
              <div className="rounded border border-[#252830] bg-[#101216] px-2.5 py-1.5 font-mono text-[10px]">
                <div className="text-zinc-500">Mean Reach Score</div>
                <div className="text-emerald-300 font-semibold tabular">
                  {(m.meanReachScore ?? 0).toFixed(2)} / 1.00
                </div>
              </div>
              <div className="rounded border border-[#252830] bg-[#101216] px-2.5 py-1.5 font-mono text-[10px]">
                <div className="text-zinc-500">Scaled Manipulability</div>
                <div className="text-sky-300 font-semibold tabular">
                  {(m.meanScaledManipulability ?? 0).toFixed(4)}
                </div>
              </div>
              <div className="rounded border border-[#252830] bg-[#101216] px-2.5 py-1.5 font-mono text-[10px]">
                <div className="text-zinc-500">Min Obstacle Clearance</div>
                <div className="text-cyan-300 font-semibold tabular">
                  {Math.round((m.minClearanceM ?? 0) * 1000)} mm
                </div>
              </div>
            </div>
          </div>

          {/* Bottlenecks */}
          <div className="rounded border border-[#252830] bg-[#101216] p-3.5">
            <h3 className="mb-2 text-[11px] font-semibold text-zinc-300">
              Diagnostics
            </h3>
            <div className="space-y-1.5">
              {m.bottlenecks.map((b, i) => {
                const ok = b.startsWith("All target");
                return (
                  <div key={i} className="flex items-start gap-2 text-[11px] text-zinc-300">
                    {ok ? (
                      <CheckCircle2 className="mt-0.5 h-3.5 w-3.5 shrink-0 text-emerald-500" />
                    ) : (
                      <AlertTriangle className="mt-0.5 h-3.5 w-3.5 shrink-0 text-amber-400" />
                    )}
                    <span>{b}</span>
                  </div>
                );
              })}
            </div>
          </div>

          {/* Charts Row */}
          <div className="grid grid-cols-1 gap-3 md:grid-cols-2">
            <div className="rounded border border-[#252830] bg-[#101216] p-3.5">
              <h3 className="mb-2.5 text-[11px] font-semibold text-zinc-300">
                Target Zone Probes ({analysis.targetGrid.length})
              </h3>
              <div className="mb-3 flex h-2.5 w-full overflow-hidden rounded-sm bg-[#1e222b]">
                {breakdown.map((seg) => (
                  <div
                    key={seg.label}
                    style={{
                      width: `${(seg.count / totalGrid) * 100}%`,
                      backgroundColor: seg.color,
                    }}
                  />
                ))}
              </div>
              <div className="space-y-1">
                {breakdown.map((seg) => (
                  <div key={seg.label} className="flex items-center justify-between text-[11px]">
                    <span className="flex items-center gap-2 text-zinc-300">
                      <span
                        className="h-2 w-2 rounded-full"
                        style={{ backgroundColor: seg.color }}
                      />
                      {seg.label}
                    </span>
                    <span className="font-mono text-zinc-400 tabular">
                      {seg.count} ({Math.round((seg.count / totalGrid) * 100)}%)
                    </span>
                  </div>
                ))}
              </div>
            </div>

            <div className="rounded border border-[#252830] bg-[#101216] p-3.5">
              <h3 className="mb-2.5 text-[11px] font-semibold text-zinc-300">
                Yoshikawa Manipulability Distribution
              </h3>
              <div className="flex h-28 items-end gap-2 pt-2">
                {m.manipulabilityHistogram.map((bin) => {
                  const pct = Math.max(6, Math.round((bin.count / maxHist) * 100));
                  return (
                    <div
                      key={bin.bin}
                      className="flex h-full flex-1 flex-col items-center justify-end gap-1"
                    >
                      <span className="font-mono text-[10px] text-zinc-500 tabular">
                        {bin.count}
                      </span>
                      <div
                        className="w-full rounded-t-sm bg-blue-500/75"
                        style={{ height: `${pct * 0.75}%` }}
                      />
                      <span className="font-mono text-[9px] text-zinc-500">{bin.bin}</span>
                    </div>
                  );
                })}
              </div>
            </div>
          </div>

          {/* Joint Utilization Table */}
          <div className="rounded border border-[#252830] bg-[#101216] p-3.5">
            <h3 className="mb-2.5 text-[11px] font-semibold text-zinc-300">
              Joint Range &amp; Static Torque Load
            </h3>
            <div className="space-y-2.5">
              {m.jointUtilization.map((j) => {
                const span = Math.max(1, j.upperDeg - j.lowerDeg);
                const leftPct = Math.max(
                  0,
                  Math.min(100, ((j.usedMinDeg - j.lowerDeg) / span) * 100)
                );
                const widthPct = Math.max(
                  3,
                  Math.min(100 - leftPct, ((j.usedMaxDeg - j.usedMinDeg) / span) * 100)
                );
                return (
                  <div key={j.name} className="space-y-1">
                    <div className="flex items-center justify-between font-mono text-[11px] tabular">
                      <span className="text-zinc-200">{j.name}</span>
                      <div className="flex items-center gap-3 text-[10px]">
                        <span className="text-zinc-400">
                          {j.usedMinDeg}°..{j.usedMaxDeg}°{" "}
                          <span className="text-zinc-600">
                            ({j.lowerDeg}°..{j.upperDeg}°)
                          </span>
                        </span>
                        <span
                          className={
                            j.torquePct > 100
                              ? "font-semibold text-red-400"
                              : j.torquePct > 75
                              ? "text-amber-400"
                              : "text-zinc-300"
                          }
                        >
                          {j.peakTorqueNm}/{j.effortLimitNm} N·m ({j.torquePct}%)
                        </span>
                      </div>
                    </div>
                    <div className="relative h-1.5 w-full overflow-hidden rounded-sm bg-[#1e222b]">
                      <div
                        className="absolute top-0 bottom-0 rounded-sm bg-blue-500"
                        style={{ left: `${leftPct}%`, width: `${widthPct}%` }}
                      />
                    </div>
                  </div>
                );
              })}
            </div>
          </div>

          {/* Configuration Benchmark Table */}
          {candidates.length > 0 && (
            <div className="rounded border border-[#252830] bg-[#101216] p-3.5">
              <h3 className="mb-2.5 text-[11px] font-semibold text-zinc-300">
                Top Mount &amp; Arm Configurations
              </h3>
              <div className="overflow-x-auto">
                <table className="w-full text-left text-[11px]">
                  <thead>
                    <tr className="border-b border-[#252830] text-[10px] text-zinc-500">
                      <th className="pb-2 pr-3 font-medium">Configuration</th>
                      <th className="pb-2 pr-3 font-medium">Arm</th>
                      <th className="pb-2 pr-3 font-medium">Coverage</th>
                      <th className="pb-2 pr-3 font-medium">Dex</th>
                      <th className="pb-2 pr-3 font-medium">Torque</th>
                      <th className="pb-2 text-right font-medium">Action</th>
                    </tr>
                  </thead>
                  <tbody className="divide-y divide-[#1e222b] tabular">
                    {candidates.slice(0, 8).map((c) => (
                      <tr key={c.id} className="hover:bg-[#171a21]">
                        <td className="py-2 pr-3">
                          <div className="font-medium text-zinc-200">{c.title}</div>
                        </td>
                        <td className="py-2 pr-3 text-zinc-400">{c.robotName}</td>
                        <td className="py-2 pr-3 font-mono font-semibold text-emerald-400">
                          {c.targetCoveragePct}%
                          {c.deltaCoveragePct !== 0 && (
                            <span className="ml-1 text-[10px] font-normal text-zinc-400">
                              ({c.deltaCoveragePct > 0 ? "+" : ""}
                              {c.deltaCoveragePct}%)
                            </span>
                          )}
                        </td>
                        <td className="py-2 pr-3 font-mono text-zinc-300">
                          {(c.meanManipulabilityNorm * 100).toFixed(0)}%
                        </td>
                        <td className="py-2 pr-3 font-mono text-zinc-300">
                          {c.maxTorqueUtilizationPct}%
                        </td>
                        <td className="py-2 text-right">
                          <button
                            onClick={() => {
                              onApplyCandidate(c);
                              onClose();
                            }}
                            className="rounded border border-[#2d323e] bg-[#1a1d24] px-2 py-0.5 text-[10px] text-zinc-200 hover:border-blue-500 hover:text-white"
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

          {/* CLI Note */}
          <div className="rounded border border-[#252830] bg-[#0e1014] px-3 py-2 font-mono text-[10px] text-zinc-500">
            CLI: <span className="text-zinc-300">pixi run cli analyze --arm {robot.id} --brief</span>
          </div>
        </div>
      </div>
    </div>
  );
}
