"use client";

import React, { useRef, useState } from "react";
import JSZip from "jszip";
import {
  Check,
  ChevronDown,
  ChevronRight,
  Eye,
  FileArchive,
  HelpCircle,
  Plus,
  RefreshCw,
  RotateCw,
  Trash2,
  Upload,
} from "lucide-react";
import type {
  ApproachMode,
  BubbleShape,
  ConfigCandidate,
  MountConfig,
  MountType,
  RobotCategory,
  RobotModel,
  SolvedWorkspaceVolume,
  TargetZone,
  TaskConstraintSpec,
  Vec3,
} from "@/lib/kinematics";
import { DEG2RAD, RAD2DEG } from "@/lib/kinematics";

export type SidebarTab = "task" | "robots" | "envision";

interface LeftSidebarProps {
  activeTab: SidebarTab;
  onTabChange: (t: SidebarTab) => void;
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
  onSelectPresetViz?: (viz: "bubbles" | "useful" | "roll") => void;
  candidates: ConfigCandidate[];
  isEnvisioning: boolean;
  ghostCandidateId: string | null;
  onHoverGhost: (candidate: ConfigCandidate | null) => void;
  onApplyCandidate: (candidate: ConfigCandidate) => void;
  onRunEnvision: () => void;
}

interface TaskTemplate {
  id: string;
  label: string;
  desc: string;
  build: (robot: RobotModel) => TaskConstraintSpec;
  preferredViz?: "bubbles" | "useful" | "roll";
}

const WORKTABLE_OBS = {
  id: "worktable",
  label: "Workbench Surface",
  kind: "table" as const,
  center: [0.25, 0, -0.025] as Vec3,
  size: [1.4, 1.2, 0.05] as Vec3,
};

const TASK_TEMPLATES: TaskTemplate[] = [
  {
    id: "ee-roll-270",
    label: "±270° Tool-Z Spin",
    desc: "540° continuous Rz(θz) about ẑ_TCP",
    preferredViz: "bubbles",
    build: (robot) => ({
      id: "ee-roll-270",
      summary: "Continuous ±270° (540° total) axial rotation Rz(θz) about tool0 +Z axis",
      targetZone: {
        label: "Continuous Roll Zone",
        shape: "box",
        center: [Number(Math.min(0.48, robot.maxReachM * 0.56).toFixed(2)), 0, 0.28],
        size: [0.44, 0.36, 0.24],
      },
      approach: { mode: "any", axis: [0, 0, -1], maxTiltDeg: 35 },
      obstacles: [],
      payloadKg: Math.min(1.5, Number((robot.payloadKg * 0.5).toFixed(1))),
      minManipulability: 0.12,
      minJointMargin: 0.03,
      torqueSafetyFactor: 1.15,
      requiredEeRollDeg: 270,
    }),
  },
  {
    id: "pick-place",
    label: "Pick & Place",
    desc: "Tabletop top-down tray",
    preferredViz: "useful",
    build: (robot) => ({
      id: "pick-place",
      summary: "Tabletop pick-and-place over worktray with top-down approach",
      targetZone: {
        label: "Worktray Zone",
        shape: "box",
        center: [Number(Math.min(0.46, robot.maxReachM * 0.56).toFixed(2)), 0, 0.2],
        size: [0.42, 0.34, 0.16],
      },
      approach: { mode: "top-down", axis: [0, 0, -1], maxTiltDeg: 35 },
      obstacles: [WORKTABLE_OBS],
      payloadKg: Math.min(1.2, Number((robot.payloadKg * 0.5).toFixed(1))),
      minManipulability: 0.12,
      minJointMargin: 0.03,
      torqueSafetyFactor: 1.15,
      requiredEeRollDeg: 0,
    }),
  },
  {
    id: "deep-bin",
    label: "Deep Bin",
    desc: "Bin rim + strict top-down",
    preferredViz: "useful",
    build: (robot) => {
      const cx = Number(Math.min(0.44, robot.maxReachM * 0.55).toFixed(2));
      return {
        id: "deep-bin",
        summary: "Deep bin picking with front rim keep-out and strict vertical approach",
        targetZone: {
          label: "Deep Bin Interior",
          shape: "box",
          center: [cx, 0, 0.14],
          size: [0.36, 0.28, 0.22],
        },
        approach: { mode: "top-down", axis: [0, 0, -1], maxTiltDeg: 20 },
        obstacles: [
          WORKTABLE_OBS,
          {
            id: "bin-rim",
            label: "Bin Front Rim Wall",
            kind: "fixture",
            center: [Number((cx - 0.2).toFixed(2)), 0, 0.12],
            size: [0.03, 0.34, 0.24],
          },
        ],
        payloadKg: Math.min(1.0, Number((robot.payloadKg * 0.4).toFixed(1))),
        minManipulability: 0.14,
        minJointMargin: 0.03,
        torqueSafetyFactor: 1.2,
        requiredEeRollDeg: 0,
      };
    },
  },
  {
    id: "shelf-cnc",
    label: "Shelf / CNC",
    desc: "Horizontal +X insertion",
    preferredViz: "useful",
    build: (robot) => ({
      id: "shelf-cnc",
      summary: "Horizontal shelf or CNC bay insertion along +X",
      targetZone: {
        label: "Shelf / Machine Bay",
        shape: "box",
        center: [Number(Math.min(0.55, robot.maxReachM * 0.6).toFixed(2)), 0, 0.38],
        size: [0.32, 0.44, 0.34],
      },
      approach: { mode: "horizontal-x", axis: [1, 0, 0], maxTiltDeg: 25 },
      obstacles: [WORKTABLE_OBS],
      payloadKg: Math.min(2.0, Number((robot.payloadKg * 0.5).toFixed(1))),
      minManipulability: 0.14,
      minJointMargin: 0.03,
      torqueSafetyFactor: 1.2,
      requiredEeRollDeg: 0,
    }),
  },
  {
    id: "full-envelope",
    label: "Full Envelope",
    desc: "Open air, any angle",
    preferredViz: "useful",
    build: (robot) => ({
      id: "full-envelope",
      summary: "Full open-air reachable envelope scan",
      targetZone: {
        label: "Full Envelope Probe",
        shape: "cylinder",
        center: [Number((robot.maxReachM * 0.45).toFixed(2)), 0, 0.35],
        size: [Number((robot.maxReachM * 0.9).toFixed(2)), Number((robot.maxReachM * 0.9).toFixed(2)), 0.5],
      },
      approach: { mode: "any", axis: [0, 0, -1], maxTiltDeg: 45 },
      obstacles: [],
      payloadKg: 1.0,
      minManipulability: 0.1,
      minJointMargin: 0.02,
      torqueSafetyFactor: 1.1,
      requiredEeRollDeg: 0,
    }),
  },
];

const SAMPLE_ASCII_STL = `solid link_box
  facet normal 0 0 1
    outer loop
      vertex -0.025 -0.025 0.12
      vertex 0.025 -0.025 0.12
      vertex 0.025 0.025 0.12
    endloop
  endfacet
  facet normal 0 0 1
    outer loop
      vertex -0.025 -0.025 0.12
      vertex 0.025 0.025 0.12
      vertex -0.025 0.025 0.12
    endloop
  endfacet
  facet normal 0 0 -1
    outer loop
      vertex -0.025 -0.025 0.0
      vertex 0.025 0.025 0.0
      vertex 0.025 -0.025 0.0
    endloop
  endfacet
  facet normal 0 0 -1
    outer loop
      vertex -0.025 -0.025 0.0
      vertex -0.025 0.025 0.0
      vertex 0.025 0.025 0.0
    endloop
  endfacet
  facet normal 1 0 0
    outer loop
      vertex 0.025 -0.025 0.0
      vertex 0.025 0.025 0.0
      vertex 0.025 0.025 0.12
    endloop
  endfacet
  facet normal 1 0 0
    outer loop
      vertex 0.025 -0.025 0.0
      vertex 0.025 0.025 0.12
      vertex 0.025 -0.025 0.12
    endloop
  endfacet
  facet normal -1 0 0
    outer loop
      vertex -0.025 -0.025 0.0
      vertex -0.025 0.025 0.12
      vertex -0.025 0.025 0.0
    endloop
  endfacet
  facet normal -1 0 0
    outer loop
      vertex -0.025 -0.025 0.0
      vertex -0.025 -0.025 0.12
      vertex -0.025 0.025 0.12
    endloop
  endfacet
  facet normal 0 1 0
    outer loop
      vertex -0.025 0.025 0.0
      vertex 0.025 0.025 0.12
      vertex 0.025 0.025 0.0
    endloop
  endfacet
  facet normal 0 1 0
    outer loop
      vertex -0.025 0.025 0.0
      vertex -0.025 0.025 0.12
      vertex 0.025 0.025 0.12
    endloop
  endfacet
  facet normal 0 -1 0
    outer loop
      vertex -0.025 -0.025 0.0
      vertex 0.025 -0.025 0.0
      vertex 0.025 -0.025 0.12
    endloop
  endfacet
  facet normal 0 -1 0
    outer loop
      vertex -0.025 -0.025 0.0
      vertex 0.025 -0.025 0.12
      vertex -0.025 -0.025 0.12
    endloop
  endfacet
endsolid link_box`;

async function downloadSampleZip() {
  const zip = new JSZip();
  const urdf = `<?xml version="1.0"?>
<robot name="sample_4dof_arm">
  <link name="base_link">
    <visual>
      <origin xyz="0 0 0.06" rpy="0 0 0"/>
      <geometry><cylinder radius="0.06" length="0.12"/></geometry>
      <material name="dark"><color rgba="0.2 0.22 0.27 1"/></material>
    </visual>
    <inertial><mass value="1.5"/></inertial>
  </link>
  <joint name="joint_1" type="revolute">
    <parent link="base_link"/><child link="link_1"/>
    <origin xyz="0 0 0.12" rpy="0 0 0"/><axis xyz="0 0 1"/>
    <limit lower="-2.8" upper="2.8" effort="25" velocity="2.5"/>
  </joint>
  <link name="link_1">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><mesh filename="package://sample_arm/meshes/link_box.stl" scale="1 1 1.6"/></geometry>
      <material name="silver"><color rgba="0.78 0.82 0.88 1"/></material>
    </visual>
    <inertial><origin xyz="0 0 0.1" rpy="0 0 0"/><mass value="0.9"/></inertial>
  </link>
  <joint name="joint_2" type="revolute">
    <parent link="link_1"/><child link="link_2"/>
    <origin xyz="0 0 0.20" rpy="0 0 0"/><axis xyz="0 1 0"/>
    <limit lower="-1.9" upper="1.9" effort="25" velocity="2.5"/>
  </joint>
  <link name="link_2">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><mesh filename="package://sample_arm/meshes/link_box.stl" scale="0.85 0.85 2.0"/></geometry>
      <material name="accent"><color rgba="0.23 0.51 0.96 1"/></material>
    </visual>
    <inertial><origin xyz="0 0 0.12" rpy="0 0 0"/><mass value="0.7"/></inertial>
  </link>
  <joint name="joint_3" type="revolute">
    <parent link="link_2"/><child link="link_3"/>
    <origin xyz="0 0 0.24" rpy="0 0 0"/><axis xyz="0 1 0"/>
    <limit lower="-2.2" upper="2.2" effort="15" velocity="3.0"/>
  </joint>
  <link name="link_3">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><mesh filename="package://sample_arm/meshes/link_box.stl" scale="0.7 0.7 1.6"/></geometry>
      <material name="silver2"><color rgba="0.85 0.88 0.92 1"/></material>
    </visual>
    <inertial><origin xyz="0 0 0.09" rpy="0 0 0"/><mass value="0.5"/></inertial>
  </link>
  <joint name="joint_4" type="revolute">
    <parent link="link_3"/><child link="tool0"/>
    <origin xyz="0 0 0.19" rpy="0 0 0"/><axis xyz="0 1 0"/>
    <limit lower="-2.0" upper="2.0" effort="8" velocity="3.5"/>
  </joint>
  <link name="tool0">
    <visual>
      <origin xyz="0 0 0.02" rpy="0 0 0"/>
      <geometry><cylinder radius="0.022" length="0.04"/></geometry>
      <material name="tip"><color rgba="0.96 0.62 0.04 1"/></material>
    </visual>
    <inertial><mass value="0.2"/></inertial>
  </link>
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
  solvedVolume,
  minReachabilityPct,
  onMinReachabilityChange,
  bubbleShape,
  onBubbleShapeChange,
  onSelectPresetViz,
  candidates,
  isEnvisioning,
  ghostCandidateId,
  onHoverGhost,
  onApplyCandidate,
  onRunEnvision,
}: LeftSidebarProps) {
  const [categoryFilter, setCategoryFilter] = useState<"all" | RobotCategory>("all");
  const [envisionFilter, setEnvisionFilter] = useState<"all" | "current-arm" | "other-arms">("all");
  const [showZipHelp, setShowZipHelp] = useState(false);
  const [showManualTarget, setShowManualTarget] = useState(false);
  const [isDragging, setIsDragging] = useState(false);
  const fileInputRef = useRef<HTMLInputElement | null>(null);

  const applyMountPreset = (type: MountType) => {
    const presets: Record<MountType, MountConfig> = {
      tabletop: {
        ...mount,
        type: "tabletop",
        label: "Tabletop",
        basePosition: [0, 0, 0],
        baseRpy: [0, 0, 0],
      },
      pedestal: {
        ...mount,
        type: "pedestal",
        label: "Pedestal (+25cm)",
        basePosition: [0, 0, 0.25],
        baseRpy: [0, 0, 0],
      },
      ceiling: {
        ...mount,
        type: "ceiling",
        label: "Ceiling Inverted",
        basePosition: [task.targetZone.center[0] * 0.5, 0, 0.82],
        baseRpy: [Math.PI, 0, 0],
      },
      wall: {
        ...mount,
        type: "wall",
        label: "Wall Mount",
        basePosition: [-0.08, 0, 0.42],
        baseRpy: [0, 90 * DEG2RAD, 0],
      },
      tilted: {
        ...mount,
        type: "tilted",
        label: "35° Tilted",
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

  const setApproachMode = (mode: ApproachMode) => {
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
  };

  const requiredRollDeg = task.requiredEeRollDeg ?? 0;
  const lastJoint = activeRobot.activeJoints[activeRobot.activeJoints.length - 1];
  const flangeLimitText =
    activeRobot.dof < 5
      ? `${activeRobot.dof}-DOF arm has no independent wrist roll`
      : lastJoint?.type === "continuous"
      ? `${lastJoint.name}: continuous (±360°+)`
      : lastJoint
      ? `${lastJoint.name}: ${Math.round(lastJoint.limit.lower * RAD2DEG)}°..+${Math.round(lastJoint.limit.upper * RAD2DEG)}°`
      : "";

  return (
    <aside className="flex h-full w-[368px] shrink-0 flex-col border-r border-[#252830] bg-[#13151a] text-xs">
      {/* Clean CAD Segmented Inspector Tabs */}
      <div className="grid grid-cols-3 border-b border-[#252830] bg-[#101216] p-1">
        {(
          [
            { id: "task", label: "Task" },
            { id: "robots", label: "Robot & URDF" },
            { id: "envision", label: "Optimize" },
          ] as const
        ).map((tab) => (
          <button
            key={tab.id}
            onClick={() => onTabChange(tab.id)}
            className={`rounded-sm py-1.5 text-[11px] font-medium transition ${
              activeTab === tab.id
                ? "bg-[#222630] text-white"
                : "text-zinc-400 hover:text-zinc-200"
            }`}
          >
            {tab.label}
          </button>
        ))}
      </div>

      {/* ==================== TAB 1: STRUCTURED CAD TASK & VOLUME SOLVER ==================== */}
      {activeTab === "task" && (
        <div className="flex min-h-0 flex-1 flex-col overflow-y-auto divide-y divide-[#222630]">
          {/* Section 0: Feasible Task-Space Volume (Iso-Reachability ρ(p) + Envelope Geometry) */}
          <div className="p-3 space-y-2.5 bg-[#151820]">
            <div className="flex items-center justify-between">
              <span
                className="text-[11px] font-semibold text-zinc-100"
                title="Solved 3D task-space volume V(ρ) where local SE(3) pose feasibility density ρ(p) ≥ threshold"
              >
                Feasible Task-Space Volume
              </span>
              <span className="font-mono text-xs font-semibold text-emerald-400 tabular">
                {solvedVolume ? `${solvedVolume.shapes[bubbleShape].volumeLiters} L` : "—"}
              </span>
            </div>

            {/* 0-100% Iso-Reachability Density Slider */}
            <div className="space-y-1.5 rounded border border-[#272b34] bg-[#101216] p-2.5">
              <div className="flex items-center justify-between font-mono text-[10px]">
                <span className="text-zinc-300">Reachability Density ρ(p)</span>
                <span className="font-semibold text-sky-300 tabular">
                  ≥ {minReachabilityPct}% SE(3) poses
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

              <div className="grid grid-cols-5 gap-1">
                {[0, 50, 80, 95, 100].map((pct) => (
                  <button
                    key={pct}
                    onClick={() => {
                      onMinReachabilityChange(pct);
                      onSelectPresetViz?.("bubbles");
                    }}
                    className={`rounded border py-0.5 font-mono text-[10px] transition ${
                      minReachabilityPct === pct
                        ? "border-sky-500 bg-sky-500/15 font-semibold text-sky-200"
                        : "border-[#272b34] bg-[#151820] text-zinc-400 hover:text-zinc-200"
                    }`}
                  >
                    {pct}%
                  </button>
                ))}
              </div>

              {/* Volume vs Reachability 0-100% Curve */}
              {solvedVolume && solvedVolume.volumeCurve.length > 0 && (() => {
                const maxV = Math.max(1, ...solvedVolume.volumeCurve.map((c) => c.volumeLiters));
                return (
                  <div className="pt-1.5">
                    <div className="mb-1 flex justify-between text-[9px] text-zinc-500">
                      <span>Volume V(ρ) vs. Density ρ (0–100%)</span>
                      <span className="font-mono">max {maxV} L</span>
                    </div>
                    <div className="grid grid-cols-7 items-end gap-1 h-9">
                      {solvedVolume.volumeCurve.map((pt) => {
                        const hPct = Math.max(6, Math.round((pt.volumeLiters / maxV) * 100));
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
                              {pt.thresholdPct}
                            </span>
                          </button>
                        );
                      })}
                    </div>
                  </div>
                );
              })()}
            </div>

            {/* Envelope Geometry Selector + Solved Dimensions */}
            <div className="space-y-1.5">
              <div className="flex items-center justify-between text-[10px]">
                <span className="font-medium uppercase tracking-wider text-zinc-500">
                  Envelope Geometry
                </span>
                {solvedVolume && (
                  <span className="font-mono text-zinc-300">
                    {solvedVolume.shapes[bubbleShape].dimensionsLabel}
                  </span>
                )}
              </div>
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
                        <div className="font-mono text-[9px] text-zinc-400 tabular">
                          {vol}L
                        </div>
                      )}
                    </button>
                  );
                })}
              </div>
            </div>
          </div>

          {/* Section A: Task Templates */}
          <div className="p-3 space-y-2">
            <div className="flex items-center justify-between">
              <span className="text-[11px] font-semibold text-zinc-200">
                Task Templates
              </span>
              <span className="text-[10px] text-zinc-500">1-click presets</span>
            </div>

            <div className="grid grid-cols-2 gap-1.5">
              {TASK_TEMPLATES.map((tpl) => {
                const isActive = task.id === tpl.id;
                return (
                  <button
                    key={tpl.id}
                    onClick={() => {
                      onTaskChange(tpl.build(activeRobot));
                      if (tpl.preferredViz && onSelectPresetViz) {
                        onSelectPresetViz(tpl.preferredViz);
                      }
                    }}
                    className={`rounded border px-2 py-1.5 text-left transition ${
                      isActive
                        ? "border-blue-500 bg-blue-500/15 text-white"
                        : "border-[#272b34] bg-[#101216] text-zinc-200 hover:border-zinc-500 hover:bg-[#171a21]"
                    }`}
                  >
                    <div className="text-[11px] font-medium">{tpl.label}</div>
                    <div className="text-[9px] text-zinc-400">{tpl.desc}</div>
                  </button>
                );
              })}
            </div>
          </div>

          {/* Section B: Task-Space Orientation SO(3) — Tool-Z Axial Rotation & Approach Cone */}
          <div className="p-3 space-y-3">
            <div className="flex items-center justify-between">
              <span className="flex items-center gap-1.5 text-[11px] font-semibold text-zinc-200">
                <RotateCw className="h-3.5 w-3.5 text-blue-400" />
                Task-Space Orientation — SO(3)
              </span>
              <span className="font-mono text-[10px] text-zinc-500">tool0 (ẑ_TCP)</span>
            </div>

            {/* Continuous Axial Rotation Rz(θz) about tool0 +Z */}
            <div className="space-y-2 rounded border border-[#252830] bg-[#101216] p-2.5">
              <div className="flex items-center justify-between font-mono text-[10px]">
                <span
                  className="text-zinc-300"
                  title="Uninterrupted rotation Rz(θz) about the end-effector approach axis ẑ_TCP with TCP position and ẑ_TCP held fixed"
                >
                  Tool-Z Axial Spin (Δθz)
                </span>
                <span className={requiredRollDeg > 0 ? "font-semibold text-emerald-400" : "text-zinc-500"}>
                  {requiredRollDeg === 0
                    ? "Free"
                    : `±${requiredRollDeg}° (${requiredRollDeg * 2}° about ẑ_TCP)`}
                </span>
              </div>

              <div className="grid grid-cols-5 gap-1">
                {[0, 90, 180, 270, 360].map((deg) => (
                  <button
                    key={deg}
                    onClick={() => {
                      onTaskChange({ ...task, requiredEeRollDeg: deg });
                      if (deg > 0 && onSelectPresetViz) {
                        onSelectPresetViz("bubbles");
                      }
                    }}
                    className={`rounded border py-1 font-mono text-[10px] font-medium transition ${
                      requiredRollDeg === deg
                        ? "border-emerald-500 bg-emerald-500/15 text-emerald-300"
                        : "border-[#272b34] bg-[#151820] text-zinc-400 hover:text-zinc-200"
                    }`}
                  >
                    {deg === 0 ? "Free" : `±${deg}°`}
                  </button>
                ))}
              </div>

              <input
                type="range"
                min={0}
                max={360}
                step={15}
                value={requiredRollDeg}
                onChange={(e) =>
                  onTaskChange({ ...task, requiredEeRollDeg: Number(e.target.value) })
                }
                className="w-full"
              />

              {flangeLimitText && (
                <div className="text-[10px] leading-snug text-zinc-500">
                  Distal axis: <span className="font-mono text-zinc-400">{flangeLimitText}</span>
                  {requiredRollDeg > 180 && activeRobot.dof >= 7 && (
                    <span> · null-space (I − J⁺J) swivel active</span>
                  )}
                </div>
              )}
            </div>

            {/* Desired Approach Vector â_d (alignment of tool0 +Z axis) */}
            <div className="space-y-1.5">
              <div className="text-[10px] font-medium uppercase tracking-wider text-zinc-500">
                Approach Vector â_d (ẑ_TCP Alignment)
              </div>
              <div className="grid grid-cols-5 gap-1">
                {(
                  [
                    { id: "any", label: "Free" },
                    { id: "top-down", label: "-Z Down" },
                    { id: "horizontal-x", label: "+X Fwd" },
                    { id: "horizontal-y", label: "+Y Lat" },
                    { id: "bottom-up", label: "+Z Up" },
                  ] as const
                ).map((m) => (
                  <button
                    key={m.id}
                    onClick={() => setApproachMode(m.id)}
                    className={`rounded border py-1 text-[10px] font-medium transition ${
                      task.approach.mode === m.id
                        ? "border-blue-500 bg-blue-500/15 text-blue-200"
                        : "border-[#272b34] bg-[#101216] text-zinc-400 hover:text-zinc-200"
                    }`}
                  >
                    {m.label}
                  </button>
                ))}
              </div>
            </div>

            {task.approach.mode !== "any" && (
              <label className="block space-y-1">
                <div className="flex justify-between font-mono text-[10px] text-zinc-400">
                  <span>Approach Cone Half-Angle ∠(ẑ_TCP, â_d)</span>
                  <span className="text-zinc-200 tabular">≤ {task.approach.maxTiltDeg}°</span>
                </div>
                <input
                  type="range"
                  min={5}
                  max={90}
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
              </label>
            )}
          </div>

          {/* Section C: Optional Fixed Target Box Check (Collapsible) */}
          <div className="p-3 space-y-2.5">
            <button
              type="button"
              onClick={() => setShowManualTarget((v) => !v)}
              className="flex w-full items-center justify-between text-left"
            >
              <span className="flex items-center gap-1.5 text-[11px] font-semibold text-zinc-300">
                {showManualTarget ? (
                  <ChevronDown className="h-3.5 w-3.5 text-zinc-500" />
                ) : (
                  <ChevronRight className="h-3.5 w-3.5 text-zinc-500" />
                )}
                Fixed Target Probe Box (Optional)
              </span>
              <span className="font-mono text-[10px] text-zinc-500">
                {Math.round(task.targetZone.size[0] * 100)}×{Math.round(task.targetZone.size[1] * 100)}×{Math.round(task.targetZone.size[2] * 100)} cm
              </span>
            </button>

            {showManualTarget && (
              <div className="space-y-3 pt-1">
                <div className="flex items-center justify-between">
                  <span className="text-[10px] text-zinc-400">Probe Shape</span>
                  <div className="flex gap-0.5 rounded bg-[#0e1014] p-0.5">
                    {(["box", "cylinder", "surface"] as TargetZone["shape"][]).map((sh) => (
                      <button
                        key={sh}
                        onClick={() =>
                          onTaskChange({
                            ...task,
                            targetZone: { ...task.targetZone, shape: sh },
                          })
                        }
                        className={`rounded-sm px-2 py-0.5 text-[10px] capitalize transition ${
                          task.targetZone.shape === sh
                            ? "bg-[#252a35] text-white"
                            : "text-zinc-500 hover:text-zinc-300"
                        }`}
                      >
                        {sh}
                      </button>
                    ))}
                  </div>
                </div>

            <div className="space-y-1.5">
              <div className="text-[10px] font-medium uppercase tracking-wider text-zinc-500">
                Center Position (m, ROS Z-up)
              </div>
              <div className="grid grid-cols-3 gap-2">
                {(["X", "Y", "Z"] as const).map((axis, idx) => (
                  <label key={axis} className="space-y-1">
                    <div className="flex items-center justify-between font-mono text-[10px] text-zinc-400">
                      <span>{axis}</span>
                      <input
                        type="number"
                        step={0.02}
                        min={idx === 0 ? -0.6 : idx === 1 ? -0.8 : 0.02}
                        max={idx === 0 ? 1.4 : idx === 1 ? 0.8 : 1.2}
                        value={Number(task.targetZone.center[idx].toFixed(2))}
                        onChange={(e) => {
                          const v = Number(e.target.value);
                          if (!Number.isFinite(v)) return;
                          const c: Vec3 = [...task.targetZone.center];
                          c[idx] = v;
                          onTaskChange({
                            ...task,
                            targetZone: { ...task.targetZone, center: c },
                          });
                        }}
                        className="w-13 rounded border border-[#272b34] bg-[#0e1014] px-1 py-0.5 text-right font-mono text-[10px] text-zinc-200 tabular outline-none focus:border-blue-500"
                      />
                    </div>
                    <input
                      type="range"
                      min={idx === 0 ? 0.05 : idx === 1 ? -0.6 : 0.04}
                      max={idx === 0 ? 1.2 : idx === 1 ? 0.6 : 1.0}
                      step={0.02}
                      value={task.targetZone.center[idx]}
                      onChange={(e) => {
                        const c: Vec3 = [...task.targetZone.center];
                        c[idx] = Number(e.target.value);
                        onTaskChange({
                          ...task,
                          targetZone: { ...task.targetZone, center: c },
                        });
                      }}
                      className="w-full"
                    />
                  </label>
                ))}
              </div>
            </div>

            <div className="space-y-1.5">
              <div className="text-[10px] font-medium uppercase tracking-wider text-zinc-500">
                Extents W × D × H (cm)
              </div>
              <div className="grid grid-cols-3 gap-2">
                {(["X", "Y", "Z"] as const).map((axis, idx) => (
                  <label key={axis} className="space-y-1">
                    <div className="flex items-center justify-between font-mono text-[10px] text-zinc-400">
                      <span>{axis}</span>
                      <input
                        type="number"
                        step={2}
                        min={6}
                        max={120}
                        value={Math.round(task.targetZone.size[idx] * 100)}
                        onChange={(e) => {
                          const cm = Number(e.target.value);
                          if (!Number.isFinite(cm) || cm <= 0) return;
                          const sz: Vec3 = [...task.targetZone.size];
                          sz[idx] = Math.max(0.04, Math.min(1.4, cm / 100));
                          onTaskChange({
                            ...task,
                            targetZone: { ...task.targetZone, size: sz },
                          });
                        }}
                        className="w-13 rounded border border-[#272b34] bg-[#0e1014] px-1 py-0.5 text-right font-mono text-[10px] text-zinc-200 tabular outline-none focus:border-blue-500"
                      />
                    </div>
                    <input
                      type="range"
                      min={0.06}
                      max={1.0}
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
                  </label>
                ))}
              </div>
            </div>
              </div>
            )}
          </div>

          {/* Section D: Payload & Manipulability */}
          <div className="p-3 space-y-2.5">
            <span className="block text-[11px] font-semibold text-zinc-200">
              Payload &amp; Manipulability
            </span>

            <div className="grid grid-cols-2 gap-3">
              <label className="space-y-1">
                <div className="flex justify-between font-mono text-[10px] text-zinc-400">
                  <span>Payload m</span>
                  <span className="text-zinc-200 tabular">{task.payloadKg.toFixed(1)} kg</span>
                </div>
                <input
                  type="range"
                  min={0}
                  max={15}
                  step={0.2}
                  value={task.payloadKg}
                  onChange={(e) =>
                    onTaskChange({ ...task, payloadKg: Number(e.target.value) })
                  }
                  className="w-full"
                />
              </label>

              <label className="space-y-1">
                <div className="flex justify-between font-mono text-[10px] text-zinc-400">
                  <span title="Minimum normalized Yoshikawa manipulability index w(q)/w_max = sqrt(det(Jv Jv^T)) / w_max">
                    Min w / w_max
                  </span>
                  <span className="text-zinc-200 tabular">
                    {Math.round(task.minManipulability * 100)}%
                  </span>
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
            </div>
          </div>

          {/* Section E: Scene Obstacles */}
          <div className="p-3 space-y-2">
            <div className="flex items-center justify-between">
              <span className="text-[11px] font-semibold text-zinc-200">
                Keep-Out Obstacles ({task.obstacles.length})
              </span>
              {task.obstacles.length > 0 && (
                <button
                  onClick={() => onTaskChange({ ...task, obstacles: [] })}
                  className="text-[10px] text-zinc-500 hover:text-red-400"
                >
                  Clear all
                </button>
              )}
            </div>

            <div className="flex flex-wrap gap-1">
              <button
                onClick={() =>
                  onTaskChange({
                    ...task,
                    obstacles: [
                      ...task.obstacles.filter((o) => o.id !== "worktable"),
                      WORKTABLE_OBS,
                    ],
                  })
                }
                className="flex items-center gap-0.5 rounded border border-[#2d323e] bg-[#181b22] px-1.5 py-0.5 text-[10px] text-zinc-300 hover:border-zinc-500 hover:text-white"
              >
                <Plus className="h-3 w-3" /> Table
              </button>
              <button
                onClick={() =>
                  onTaskChange({
                    ...task,
                    obstacles: [
                      ...task.obstacles,
                      {
                        id: `wall-${Date.now()}`,
                        label: "Rear Wall",
                        kind: "wall",
                        center: [-0.28, 0, 0.5],
                        size: [0.06, 1.4, 1.1],
                      },
                    ],
                  })
                }
                className="flex items-center gap-0.5 rounded border border-[#2d323e] bg-[#181b22] px-1.5 py-0.5 text-[10px] text-zinc-300 hover:border-zinc-500 hover:text-white"
              >
                <Plus className="h-3 w-3" /> Rear Wall
              </button>
              <button
                onClick={() =>
                  onTaskChange({
                    ...task,
                    obstacles: [
                      ...task.obstacles,
                      {
                        id: `guard-${Date.now()}`,
                        label: "Side Guard",
                        kind: "wall",
                        center: [0.35, 0.34, 0.28],
                        size: [0.65, 0.04, 0.56],
                      },
                    ],
                  })
                }
                className="flex items-center gap-0.5 rounded border border-[#2d323e] bg-[#181b22] px-1.5 py-0.5 text-[10px] text-zinc-300 hover:border-zinc-500 hover:text-white"
              >
                <Plus className="h-3 w-3" /> Side Guard
              </button>
              <button
                onClick={() =>
                  onTaskChange({
                    ...task,
                    obstacles: [
                      ...task.obstacles,
                      {
                        id: `hood-${Date.now()}`,
                        label: "Overhead Hood",
                        kind: "ceiling",
                        center: [0.35, 0, 0.85],
                        size: [1.1, 1.0, 0.05],
                      },
                    ],
                  })
                }
                className="flex items-center gap-0.5 rounded border border-[#2d323e] bg-[#181b22] px-1.5 py-0.5 text-[10px] text-zinc-300 hover:border-zinc-500 hover:text-white"
              >
                <Plus className="h-3 w-3" /> Hood
              </button>
            </div>

            {task.obstacles.length === 0 ? (
              <div className="text-[11px] text-zinc-500">Open air — no keep-out obstacles.</div>
            ) : (
              <div className="space-y-1">
                {task.obstacles.map((obs) => (
                  <div
                    key={obs.id}
                    className="flex items-center justify-between rounded border border-[#252830] bg-[#101216] px-2.5 py-1.5 text-[11px]"
                  >
                    <div className="min-w-0 truncate">
                      <span className="text-zinc-200">{obs.label}</span>
                      <span className="ml-2 font-mono text-[10px] text-zinc-500">
                        {obs.kind}
                      </span>
                    </div>
                    <button
                      onClick={() =>
                        onTaskChange({
                          ...task,
                          obstacles: task.obstacles.filter((o) => o.id !== obs.id),
                        })
                      }
                      className="text-zinc-500 hover:text-red-400"
                      title="Remove obstacle"
                    >
                      <Trash2 className="h-3.5 w-3.5" />
                    </button>
                  </div>
                ))}
              </div>
            )}
          </div>
        </div>
      )}

      {/* ==================== TAB 2: ROBOT CATALOG, URDF/ZIP IMPORT & MOUNT ==================== */}
      {activeTab === "robots" && (
        <div className="flex min-h-0 flex-1 flex-col overflow-y-auto divide-y divide-[#222630]">
          {/* Custom URDF / ZIP Import with Inline Spec & Sample ZIP Download */}
          <div className="p-3 space-y-2">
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
                setIsDragging(true);
              }}
              onDragLeave={() => setIsDragging(false)}
              onDrop={(e) => {
                e.preventDefault();
                setIsDragging(false);
                const file = e.dataTransfer.files?.[0];
                if (file) onUploadFile(file);
              }}
              onClick={() => fileInputRef.current?.click()}
              className={`cursor-pointer rounded border border-dashed p-3 text-center transition ${
                isDragging
                  ? "border-blue-500 bg-blue-500/10"
                  : "border-[#323846] bg-[#101216] hover:border-zinc-500"
              }`}
            >
              <div className="flex items-center justify-center gap-2 text-zinc-200">
                <Upload className="h-4 w-4 text-zinc-400" />
                <span className="font-medium">Import .URDF or .ZIP bundle</span>
              </div>
              <p className="mt-1 text-[10px] text-zinc-500">
                Drop a standalone .urdf or a .zip containing .urdf + .stl / .obj / .dae meshes
              </p>
            </div>

            {/* Inline ZIP format helper + Download Sample ZIP */}
            <div className="flex items-center justify-between text-[10px]">
              <button
                type="button"
                onClick={() => setShowZipHelp((v) => !v)}
                className="flex items-center gap-1 text-zinc-400 hover:text-zinc-200"
              >
                {showZipHelp ? (
                  <ChevronDown className="h-3 w-3" />
                ) : (
                  <ChevronRight className="h-3 w-3" />
                )}
                <HelpCircle className="h-3 w-3" />
                Expected .ZIP structure
              </button>

              <button
                type="button"
                onClick={() => downloadSampleZip()}
                className="flex items-center gap-1 text-blue-400 hover:text-blue-300"
              >
                <FileArchive className="h-3 w-3" />
                Download Sample .ZIP
              </button>
            </div>

            {showZipHelp && (
              <div className="rounded border border-[#272b34] bg-[#0e1014] p-2.5 text-[10px] text-zinc-400 space-y-1.5">
                <pre className="font-mono leading-snug text-zinc-300">{`my_robot.zip
├── urdf/my_robot.urdf   (1 URDF file)
└── meshes/              (optional)
    ├── base_link.stl    (.stl / .obj / .dae)
    └── link_1.stl`}</pre>
                <p className="leading-snug text-zinc-500">
                  Folder names are flexible: <code className="text-zinc-300">package://pkg/</code>{" "}
                  prefixes are stripped and matched by path or filename. Missing meshes render as
                  procedural links.
                </p>
              </div>
            )}

            {uploadError && (
              <div className="rounded border border-red-500/40 bg-red-500/10 px-2.5 py-1.5 text-[11px] text-red-300">
                {uploadError}
              </div>
            )}
          </div>

          {/* Dense Scannable 12-Arm Selector */}
          <div className="p-3 space-y-2">
            <div className="flex items-center justify-between">
              <span className="text-[11px] font-semibold text-zinc-200">
                Robot Library ({robots.length})
              </span>
              <div className="flex gap-1">
                {(
                  [
                    { id: "all", label: "All" },
                    { id: "industrial", label: "Ind" },
                    { id: "medical", label: "Med" },
                    { id: "hobbyist", label: "Hobby" },
                  ] as const
                ).map((cat) => (
                  <button
                    key={cat.id}
                    onClick={() => setCategoryFilter(cat.id)}
                    className={`rounded-sm px-1.5 py-0.5 text-[10px] font-medium transition ${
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

            <div className="divide-y divide-[#20232c] rounded border border-[#252830] bg-[#101216]">
              {filteredRobots.map((r) => {
                const selected = r.id === activeRobot.id;
                return (
                  <button
                    key={r.id}
                    onClick={() => onSelectRobot(r)}
                    className={`flex w-full items-center justify-between gap-2 px-2.5 py-2 text-left transition ${
                      selected
                        ? "bg-blue-500/15 text-white"
                        : "hover:bg-[#171a21] text-zinc-300"
                    }`}
                  >
                    <div className="min-w-0">
                      <div className="flex items-center gap-2">
                        <span
                          className="h-2 w-2 shrink-0 rounded-full"
                          style={{ backgroundColor: r.accentColor }}
                        />
                        <span className="truncate text-[11px] font-medium">{r.name}</span>
                      </div>
                      <div className="mt-0.5 pl-4 text-[10px] text-zinc-500">
                        {r.manufacturer} · {r.category}
                      </div>
                    </div>
                    <div className="shrink-0 text-right font-mono text-[10px] text-zinc-400 tabular">
                      <div className="text-zinc-200">{r.dof} DOF</div>
                      <div>
                        {(r.maxReachM * 1000).toFixed(0)}mm · {r.payloadKg}kg
                      </div>
                    </div>
                  </button>
                );
              })}
            </div>
          </div>

          {/* Base Mount & TCP Property Grid */}
          <div className="p-3 space-y-2.5">
            <span className="block text-[11px] font-semibold text-zinc-200">
              Base Mount &amp; Tool Offset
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
                    <span className="text-zinc-200 tabular">
                      {mount.basePosition[idx].toFixed(2)}
                    </span>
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

            <label className="block space-y-1">
              <div className="flex justify-between font-mono text-[10px] text-zinc-400">
                <span>TCP Z Extension</span>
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
        </div>
      )}

      {/* ==================== TAB 3: MOUNT & ARM OPTIMIZER ==================== */}
      {activeTab === "envision" && (
        <div className="flex min-h-0 flex-1 flex-col overflow-y-auto p-3 space-y-3">
          <div className="flex items-center justify-between">
            <div>
              <div className="text-[11px] font-semibold text-zinc-200">
                Mount &amp; Arm Comparison
              </div>
              <div className="text-[10px] text-zinc-500">
                Hover or click Preview to overlay in 3D
              </div>
            </div>
            <button
              onClick={onRunEnvision}
              disabled={isEnvisioning}
              className="flex items-center gap-1 rounded border border-[#2d323e] bg-[#1a1d24] px-2 py-1 text-[10px] font-medium text-zinc-200 transition hover:border-zinc-500 disabled:opacity-50"
            >
              <RefreshCw className={`h-3 w-3 ${isEnvisioning ? "animate-spin" : ""}`} />
              Re-run
            </button>
          </div>

          <div className="grid grid-cols-3 gap-1 rounded bg-[#101216] p-0.5">
            {(
              [
                { id: "all", label: "All" },
                { id: "current-arm", label: "This Arm" },
                { id: "other-arms", label: "Other Arms" },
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

          {isEnvisioning && candidates.length === 0 ? (
            <div className="py-10 text-center font-mono text-[11px] text-zinc-500">
              Evaluating mount presets &amp; arm library...
            </div>
          ) : (
            <div className="divide-y divide-[#222630] rounded border border-[#252830] bg-[#101216]">
              {filteredCandidates.map((c, idx) => {
                const isGhosting = ghostCandidateId === c.id;
                return (
                  <div
                    key={c.id}
                    onMouseEnter={() => onHoverGhost(c)}
                    onMouseLeave={() => {
                      if (!isGhosting) onHoverGhost(null);
                    }}
                    className={`p-2.5 transition ${
                      isGhosting ? "bg-blue-500/10" : "hover:bg-[#171a21]"
                    }`}
                  >
                    <div className="flex items-start justify-between gap-2">
                      <div className="min-w-0">
                        <div className="flex items-center gap-1.5">
                          <span className="font-mono text-[10px] text-zinc-500">
                            #{idx + 1}
                          </span>
                          <span className="truncate text-[11px] font-medium text-zinc-100">
                            {c.title}
                          </span>
                        </div>
                        <div className="mt-0.5 truncate text-[10px] text-zinc-500">
                          {c.subtitle}
                        </div>
                      </div>

                      <div className="shrink-0 text-right font-mono tabular">
                        <div className="text-xs font-semibold text-emerald-400">
                          {c.targetCoveragePct}%
                        </div>
                        {c.deltaCoveragePct !== 0 && (
                          <div
                            className={`text-[10px] ${
                              c.deltaCoveragePct > 0 ? "text-emerald-400" : "text-zinc-500"
                            }`}
                          >
                            {c.deltaCoveragePct > 0 ? "+" : ""}
                            {c.deltaCoveragePct}%
                          </div>
                        )}
                      </div>
                    </div>

                    <div className="mt-2 flex items-center justify-between gap-2">
                      <div className="flex items-center gap-2 font-mono text-[10px] text-zinc-400 tabular">
                        <span>Dex {(c.meanManipulabilityNorm * 100).toFixed(0)}%</span>
                        <span>·</span>
                        <span
                          className={
                            c.maxTorqueUtilizationPct > 100 ? "text-red-400" : "text-zinc-400"
                          }
                        >
                          Torque {c.maxTorqueUtilizationPct}%
                        </span>
                      </div>

                      <div className="flex items-center gap-1">
                        <button
                          onClick={() => onHoverGhost(isGhosting ? null : c)}
                          className={`flex items-center gap-1 rounded border px-2 py-0.5 text-[10px] font-medium transition ${
                            isGhosting
                              ? "border-blue-500 bg-blue-600 text-white"
                              : "border-[#2d323e] bg-[#181b22] text-zinc-300 hover:border-zinc-500"
                          }`}
                        >
                          <Eye className="h-3 w-3" />
                          {isGhosting ? "Pinned" : "Preview"}
                        </button>
                        <button
                          onClick={() => onApplyCandidate(c)}
                          className="flex items-center gap-1 rounded bg-[#252a35] px-2 py-0.5 text-[10px] font-medium text-white transition hover:bg-blue-600"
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
