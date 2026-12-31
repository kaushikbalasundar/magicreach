"use client";

import React, { useCallback, useEffect, useMemo, useRef, useState } from "react";
import {
  analyzeWorkspace,
  checkChainCollisions,
  computeContinuousEeRollSpan,
  computeForwardKinematics,
  DEFAULT_MOUNT,
  DEFAULT_TASK,
  envisionConfigurations,
  parseUrdf,
  parseUrdfFromZip,
  solveInverseKinematics,
  solveUsefulWorkspaceVolume,
  vec3Dist,
  type ApproachMode,
  type BubbleShape,
  type ConfigCandidate,
  type IKSolution,
  type MountConfig,
  type RobotModel,
  type TaskConstraintSpec,
  type Vec3,
  type WorkspaceAnalysisResult,
} from "@/lib/kinematics";
import { getRobotCatalog } from "@/lib/robots/catalog";
import type { WorkerRequest, WorkerResponse } from "@/workers/kinematics.worker";
import { HeaderBar } from "./HeaderBar";
import { LeftSidebar, type SidebarStep } from "./LeftSidebar";
import {
  Viewport3D,
  type InteractionMode,
  type PinnedWaypoint,
  type SliceAxis,
  type VizMode,
} from "./Viewport3D";
import { ViewportOverlay } from "./ViewportOverlay";
import { ReportDrawer } from "./ReportDrawer";

export function StudioApp() {
  const catalog = useMemo(() => getRobotCatalog(), []);
  const [robots, setRobots] = useState<RobotModel[]>(catalog);
  const [activeRobotId, setActiveRobotId] = useState<string>("kuka-lbr-med-7");
  const activeRobot = useMemo(
    () => robots.find((r) => r.id === activeRobotId) || robots[0],
    [robots, activeRobotId]
  );

  const [mount, setMount] = useState<MountConfig>(DEFAULT_MOUNT);
  const [task, setTask] = useState<TaskConstraintSpec>(() => ({
    ...DEFAULT_TASK,
    approach: { mode: "any", axis: [0, 0, -1], maxTiltDeg: 35 },
    obstacles: [],
    payloadKg: 1.5,
    requiredEeRollDeg: 0,
    minReachabilityPct: 80,
    bubbleShape: "organic",
  }));
  const [minReachabilityPct, setMinReachabilityPct] = useState<number>(80);
  const [bubbleShape, setBubbleShape] = useState<BubbleShape>("organic");

  const [jointAngles, setJointAngles] = useState<number[]>(() => {
    const initial = catalog.find((r) => r.id === "kuka-lbr-med-7") || catalog[0];
    return [...initial.homeAngles];
  });

  const [activeStep, setActiveStep] = useState<SidebarStep>("motion");
  const [analysis, setAnalysis] = useState<WorkspaceAnalysisResult | null>(null);
  const [isComputing, setIsComputing] = useState<boolean>(false);

  const [candidates, setCandidates] = useState<ConfigCandidate[]>([]);
  const [isEnvisioning, setIsEnvisioning] = useState<boolean>(false);
  const [ghostCandidate, setGhostCandidate] = useState<ConfigCandidate | null>(null);

  const [vizMode, setVizMode] = useState<VizMode>("bubbles");
  const [sliceAxis, setSliceAxis] = useState<SliceAxis>("none");
  const [slicePosition, setSlicePosition] = useState<number>(0.15);
  const [showEllipsoid, setShowEllipsoid] = useState<boolean>(true);
  const [showObstacles, setShowObstacles] = useState<boolean>(true);
  const [clickToIkEnabled, setClickToIkEnabled] = useState<boolean>(true);
  const [interactionMode, setInteractionMode] = useState<InteractionMode>("ik");
  const [ikTarget, setIkTarget] = useState<Vec3 | null>(null);
  const [lastIk, setLastIk] = useState<IKSolution | null>(null);

  const [waypoints, setWaypoints] = useState<PinnedWaypoint[]>([]);
  const [selectedObstacleId, setSelectedObstacleId] = useState<string | null>(null);

  const [reportOpen, setReportOpen] = useState<boolean>(false);
  const [uploadError, setUploadError] = useState<string | null>(null);

  // Apply optional URL query parameters on mount
  useEffect(() => {
    if (typeof window === "undefined") return;
    const params = new URLSearchParams(window.location.search);
    const armParam = params.get("arm");
    const rollParam = params.get("roll");
    const approachParam = params.get("approach");
    const vizParam = params.get("viz");
    const obsParam = params.get("obstacles");
    const payloadParam = params.get("payload");
    const reachParam = params.get("reach");
    const shapeParam = params.get("shape");
    const stepParam = params.get("step");
    const singleBranchParam = params.get("singleBranch");
    const linSpeedParam = params.get("linearSpeed");
    const angSpeedParam = params.get("angularSpeed");

    if (armParam) {
      const found = catalog.find((r) => r.id === armParam);
      if (found) {
        setActiveRobotId(found.id);
        setJointAngles([...found.homeAngles]);
      }
    }
    if (stepParam === "motion" || stepParam === "scene" || stepParam === "workspace") {
      setActiveStep(stepParam);
    }
    if (reachParam) {
      const pct = Number(reachParam);
      if (Number.isFinite(pct)) setMinReachabilityPct(Math.max(0, Math.min(100, pct)));
    }
    if (
      shapeParam === "organic" ||
      shapeParam === "sphere" ||
      shapeParam === "ellipsoid" ||
      shapeParam === "cylinder" ||
      shapeParam === "cuboid"
    ) {
      setBubbleShape(shapeParam);
    }

    if (
      rollParam ||
      approachParam ||
      obsParam ||
      payloadParam ||
      singleBranchParam ||
      linSpeedParam ||
      angSpeedParam
    ) {
      setTask((prev) => {
        const next: TaskConstraintSpec = structuredClone(prev);
        if (rollParam) {
          const deg = Number(rollParam);
          if (Number.isFinite(deg)) {
            next.requiredEeRollDeg = Math.max(0, Math.min(360, deg));
          }
        }
        if (singleBranchParam === "1" || singleBranchParam === "true") {
          next.enforceSingleBranch = true;
        }
        if (linSpeedParam) {
          const v = Number(linSpeedParam);
          if (Number.isFinite(v)) next.maxCartesianSpeedMs = Math.max(0, Math.min(3, v));
        }
        if (angSpeedParam) {
          const w = Number(angSpeedParam);
          if (Number.isFinite(w)) next.maxAngularSpeedDegS = Math.max(0, Math.min(540, w));
        }
        if (
          approachParam === "any" ||
          approachParam === "top-down" ||
          approachParam === "horizontal-x" ||
          approachParam === "horizontal-neg-x" ||
          approachParam === "horizontal-y" ||
          approachParam === "horizontal-neg-y" ||
          approachParam === "bottom-up"
        ) {
          const axisMap: Record<ApproachMode, Vec3> = {
            any: [0, 0, -1],
            "top-down": [0, 0, -1],
            "bottom-up": [0, 0, 1],
            "horizontal-x": [1, 0, 0],
            "horizontal-neg-x": [-1, 0, 0],
            "horizontal-y": [0, 1, 0],
            "horizontal-neg-y": [0, -1, 0],
            custom: [0, 0, -1],
          };
          next.approach = { ...next.approach, mode: approachParam, axis: axisMap[approachParam] };
        }
        if (obsParam === "none") next.obstacles = [];
        if (payloadParam) {
          const kg = Number(payloadParam);
          if (Number.isFinite(kg)) next.payloadKg = Math.max(0, Math.min(30, kg));
        }
        return next;
      });
    }

    if (
      vizParam === "bubbles" ||
      vizParam === "useful" ||
      vizParam === "roll" ||
      vizParam === "manipulability" ||
      vizParam === "torque" ||
      vizParam === "velocity" ||
      vizParam === "voxels" ||
      vizParam === "target-grid"
    ) {
      setVizMode(vizParam);
    }
  }, [catalog]);

  // Web Worker setup
  const workerRef = useRef<Worker | null>(null);
  const reqIdRef = useRef<number>(1);
  const latestAnalyzeReqRef = useRef<number>(0);
  const latestEnvisionReqRef = useRef<number>(0);

  useEffect(() => {
    try {
      const w = new Worker(new URL("../workers/kinematics.worker.ts", import.meta.url));
      w.onmessage = (event: MessageEvent<WorkerResponse>) => {
        const msg = event.data;
        if (msg.type === "analyze-result") {
          if (msg.requestId === latestAnalyzeReqRef.current) {
            setAnalysis(msg.result);
            setIsComputing(false);
          }
        } else if (msg.type === "envision-result") {
          if (msg.requestId === latestEnvisionReqRef.current) {
            setCandidates(msg.candidates);
            setIsEnvisioning(false);
          }
        } else if (msg.type === "error") {
          setIsComputing(false);
          setIsEnvisioning(false);
        }
      };
      workerRef.current = w;
      return () => {
        w.terminate();
        workerRef.current = null;
      };
    } catch {
      workerRef.current = null;
    }
  }, []);

  const stripMeshes = useCallback((r: RobotModel): RobotModel => {
    if (!r.meshBuffers) return r;
    const { meshBuffers: _unused, ...rest } = r;
    void _unused;
    return rest;
  }, []);

  // Run workspace analysis whenever activeRobot, mount, or task changes
  useEffect(() => {
    const reqId = ++reqIdRef.current;
    latestAnalyzeReqRef.current = reqId;
    setIsComputing(true);

    const sampleCount = (task.requiredEeRollDeg ?? 0) > 0 ? 1500 : 2400;
    const timer = setTimeout(() => {
      if (workerRef.current) {
        const payload: WorkerRequest = {
          type: "analyze",
          requestId: reqId,
          robot: stripMeshes(activeRobot),
          mount,
          task,
          sampleCount,
        };
        workerRef.current.postMessage(payload);
      } else {
        const res = analyzeWorkspace(activeRobot, mount, task, { sampleCount });
        setAnalysis(res);
        setIsComputing(false);
      }
    }, 80);

    return () => clearTimeout(timer);
  }, [activeRobot, mount, task, stripMeshes]);

  // Real-time 60-fps useful volume re-solver
  const solvedVolume = useMemo(() => {
    if (!analysis) return null;
    return solveUsefulWorkspaceVolume(
      analysis.samples,
      activeRobot,
      mount,
      minReachabilityPct,
      bubbleShape
    );
  }, [analysis, activeRobot, mount, minReachabilityPct, bubbleShape]);

  // Re-evaluate pinned 3D waypoints whenever arm, mount, or task constraints change
  const evaluateWaypoint = useCallback(
    (wp: { id: string; label: string; position: Vec3 }): PinnedWaypoint => {
      const sol = solveInverseKinematics(activeRobot, wp.position, {
        mount,
        approach: task.approach,
        obstacles: task.obstacles,
        payloadKg: task.payloadKg,
        multiStart: true,
      });
      const reqRz = task.requiredEeRollDeg ?? 0;
      const reqLin = task.maxCartesianSpeedMs ?? 0;
      const reqAng = task.maxAngularSpeedDegS ?? 0;
      const torqueLimit = 1 / Math.max(0.5, task.torqueSafetyFactor || 1.0);
      let achievableRzDeg: number | undefined;
      let reason: string | undefined;

      if (!sol.success) {
        reason = "Out of kinematic reach / approach cone";
      } else if (!sol.collisionFree) {
        reason = `Collision: ${sol.collidingObstacle || "obstacle"}`;
      } else if (sol.maxTorqueRatio > torqueLimit) {
        reason = `Gravity torque ${(sol.maxTorqueRatio * 100).toFixed(0)}% exceeds limit`;
      } else if (reqLin > 0 && (sol.maxLinearSpeedMs ?? 0) < reqLin) {
        reason = `Linear speed ${(sol.maxLinearSpeedMs ?? 0).toFixed(2)} < ${reqLin.toFixed(2)} m/s`;
      } else if (reqAng > 0 && (sol.maxAngularSpeedDegS ?? 0) < reqAng) {
        reason = `Angular speed ${(sol.maxAngularSpeedDegS ?? 0).toFixed(0)} < ${reqAng.toFixed(0)}°/s`;
      } else if (reqRz > 0) {
        const rz = computeContinuousEeRollSpan(activeRobot, sol.jointAngles, {
          mount,
          obstacles: task.obstacles,
          maxTotalSpanDeg: Math.max(580, reqRz * 2 + 40),
          stepDeg: 20,
          iterationsPerStep: 7,
          requiredAngularSpeedDegS: reqAng,
        });
        achievableRzDeg = rz.achievableRollDeg;
        if (rz.achievableRollDeg < reqRz - 1) {
          reason = `Tool-Z Δθz = ±${rz.achievableRollDeg.toFixed(0)}° < ±${reqRz}°`;
        }
      }

      return {
        ...wp,
        reachable: sol.success,
        feasible: !reason,
        reason,
        achievableRzDeg,
        jointAngles: sol.success ? sol.jointAngles : undefined,
      };
    },
    [activeRobot, mount, task]
  );

  useEffect(() => {
    if (waypoints.length === 0) return;
    setWaypoints((prev) => prev.map((wp) => evaluateWaypoint(wp)));
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [activeRobot.id, mount, task]);

  // Auto-pose the arm into a guaranteed collision-free & self-collision-free pose inside the solved workspace
  useEffect(() => {
    if (!solvedVolume?.recommendedPoseTarget) return;
    const target = solvedVolume.recommendedPoseTarget;
    const sol = solveInverseKinematics(activeRobot, target, {
      mount,
      approach: task.approach,
      obstacles: task.obstacles,
      payloadKg: task.payloadKg,
      maxIterations: 45,
      multiStart: true,
    });
    if (sol.success && sol.collisionFree) {
      setJointAngles(sol.jointAngles);
      return;
    }
    // Fallback: pick the closest already-verified collision-free useful sample
    if (analysis && analysis.samples.length > 0) {
      let bestSample: typeof analysis.samples[number] | null = null;
      let bestDist = Infinity;
      for (const s of analysis.samples) {
        if (!s.useful || !s.collisionFree) continue;
        const d = vec3Dist(s.position, target);
        if (d < bestDist) {
          bestDist = d;
          bestSample = s;
        }
      }
      if (bestSample) {
        setJointAngles(bestSample.jointAngles);
      }
    }
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [
    activeRobot.id,
    mount.type,
    mount.basePosition[0],
    mount.basePosition[1],
    mount.basePosition[2],
    mount.baseRpy[0],
    mount.baseRpy[1],
    mount.tcpOffset[2],
    task.approach.mode,
    task.approach.axis[0],
    task.approach.axis[1],
    task.approach.axis[2],
    task.requiredEeRollDeg,
    task.payloadKg,
    solvedVolume?.recommendedPoseTarget?.[0],
    solvedVolume?.recommendedPoseTarget?.[1],
    solvedVolume?.recommendedPoseTarget?.[2],
  ]);

  const livePoseCollision = useMemo(() => {
    const fk = computeForwardKinematics(activeRobot, jointAngles, mount);
    const col = checkChainCollisions(fk, task.obstacles);
    return col.collisionFree ? null : (col.collidingObstacle ?? "Self-collision");
  }, [activeRobot, jointAngles, mount, task.obstacles]);

  // Optimizer
  const runEnvision = useCallback(
    (baselineCov?: number) => {
      const reqId = ++reqIdRef.current;
      latestEnvisionReqRef.current = reqId;
      setIsEnvisioning(true);
      const cov = baselineCov ?? analysis?.metrics.targetCoveragePct ?? 0;

      if (workerRef.current) {
        const payload: WorkerRequest = {
          type: "envision",
          requestId: reqId,
          robot: stripMeshes(activeRobot),
          currentMount: mount,
          baselineCoveragePct: cov,
          task,
          libraryArms: robots.map(stripMeshes),
        };
        workerRef.current.postMessage(payload);
      } else {
        const cands = envisionConfigurations(activeRobot, task, {
          currentMount: mount,
          baselineCoveragePct: cov,
          libraryArms: robots,
          includeArmComparison: true,
        });
        setCandidates(cands);
        setIsEnvisioning(false);
      }
    },
    [activeRobot, mount, task, robots, analysis?.metrics.targetCoveragePct, stripMeshes]
  );

  useEffect(() => {
    if (!analysis) return;
    const t = setTimeout(() => {
      runEnvision(analysis.metrics.targetCoveragePct);
    }, 180);
    return () => clearTimeout(t);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [
    analysis?.robotId,
    analysis?.task.payloadKg,
    analysis?.task.approach.mode,
    analysis?.task.approach.maxTiltDeg,
    analysis?.task.requiredEeRollDeg,
    analysis?.task.obstacles.length,
  ]);

  const handleSelectRobot = useCallback((r: RobotModel) => {
    setActiveRobotId(r.id);
    setMount(DEFAULT_MOUNT);
    setJointAngles([...r.homeAngles]);
    setIkTarget(null);
    setLastIk(null);
    setGhostCandidate(null);
  }, []);

  const handleUploadFile = useCallback(async (file: File) => {
    setUploadError(null);
    try {
      let model: RobotModel;
      if (file.name.toLowerCase().endsWith(".zip")) {
        const buf = await file.arrayBuffer();
        model = await parseUrdfFromZip(buf, file.name);
      } else {
        const xml = await file.text();
        model = parseUrdf(xml, {
          name: file.name.replace(/\.(urdf|xml)$/i, ""),
          category: "custom",
          tags: ["Custom URDF"],
        });
      }
      const uniqueId = `custom-${Date.now().toString(36)}`;
      const finalModel: RobotModel = { ...model, id: uniqueId };
      setRobots((prev) => [finalModel, ...prev]);
      setActiveRobotId(uniqueId);
      setJointAngles([...finalModel.homeAngles]);
      setIkTarget(null);
      setLastIk(null);
    } catch (err) {
      setUploadError(err instanceof Error ? err.message : "Failed to parse URDF file.");
    }
  }, []);

  const handleSelectIkTarget = useCallback(
    (worldRosPoint: Vec3) => {
      setIkTarget(worldRosPoint);
      const sol = solveInverseKinematics(activeRobot, worldRosPoint, {
        mount,
        approach: task.approach,
        initialAngles: jointAngles,
        obstacles: task.obstacles,
        payloadKg: task.payloadKg,
        multiStart: true,
      });
      if (sol.success && sol.collisionFree) {
        const roll = computeContinuousEeRollSpan(activeRobot, sol.jointAngles, {
          mount,
          obstacles: task.obstacles,
          maxTotalSpanDeg: Math.max(580, (task.requiredEeRollDeg ?? 0) * 2 + 40),
          stepDeg: 20,
          iterationsPerStep: 7,
          requiredAngularSpeedDegS: task.maxAngularSpeedDegS ?? 0,
        });
        sol.achievableRollDeg = roll.achievableRollDeg;
        sol.rollSpanDeg = roll.totalSpanDeg;
      }
      setJointAngles(sol.jointAngles);
      setLastIk(sol);
    },
    [activeRobot, mount, task, jointAngles]
  );

  const handleAddWaypoint = useCallback(
    (worldRosPoint: Vec3) => {
      const id = `wp-${Date.now().toString(36)}`;
      const label = `WP ${waypoints.length + 1}`;
      const evaluated = evaluateWaypoint({ id, label, position: worldRosPoint });
      setWaypoints((prev) => [...prev, evaluated]);
      if (evaluated.jointAngles) {
        setJointAngles(evaluated.jointAngles);
      }
    },
    [waypoints.length, evaluateWaypoint]
  );

  const handleMoveObstacle = useCallback((id: string, newCenterRos: Vec3) => {
    setTask((prev) => ({
      ...prev,
      obstacles: prev.obstacles.map((o) =>
        o.id === id ? { ...o, center: newCenterRos } : o
      ),
    }));
  }, []);

  const handleApplyCandidate = useCallback(
    (c: ConfigCandidate) => {
      const targetRobot = robots.find((r) => r.id === c.robotId);
      if (targetRobot && targetRobot.id !== activeRobot.id) {
        setActiveRobotId(targetRobot.id);
        setJointAngles([...targetRobot.homeAngles]);
      }
      setMount(c.mount);
      setGhostCandidate(null);
      setIkTarget(null);
      setLastIk(null);
    },
    [robots, activeRobot.id]
  );

  const handleDownloadUrdf = useCallback(() => {
    const blob = new Blob([activeRobot.urdfXml], { type: "application/xml" });
    const url = URL.createObjectURL(blob);
    const a = document.createElement("a");
    a.href = url;
    a.download = `${activeRobot.id}.urdf`;
    a.click();
    URL.revokeObjectURL(url);
  }, [activeRobot]);

  const ghostRobot = useMemo(
    () => (ghostCandidate ? robots.find((r) => r.id === ghostCandidate.robotId) || null : null),
    [ghostCandidate, robots]
  );

  const bestCandidate = candidates[0] ?? null;

  return (
    <div className="flex h-screen w-screen flex-col overflow-hidden bg-[#0e1014]">
      <HeaderBar
        robot={activeRobot}
        analysis={analysis}
        solvedVolume={solvedVolume}
        bubbleShape={bubbleShape}
        bestCandidate={bestCandidate}
        onOpenReport={() => setReportOpen(true)}
        onOpenEnvision={() => setActiveStep("workspace")}
        onDownloadUrdf={handleDownloadUrdf}
      />

      <div className="flex min-h-0 flex-1 overflow-hidden">
        <LeftSidebar
          activeStep={activeStep}
          onStepChange={setActiveStep}
          robots={robots}
          activeRobot={activeRobot}
          onSelectRobot={handleSelectRobot}
          onUploadFile={handleUploadFile}
          uploadError={uploadError}
          mount={mount}
          onMountChange={setMount}
          task={task}
          onTaskChange={setTask}
          solvedVolume={solvedVolume}
          minReachabilityPct={minReachabilityPct}
          onMinReachabilityChange={setMinReachabilityPct}
          bubbleShape={bubbleShape}
          onBubbleShapeChange={setBubbleShape}
          onSelectPresetViz={(v) => setVizMode(v)}
          interactionMode={interactionMode}
          onInteractionModeChange={setInteractionMode}
          waypoints={waypoints}
          onPoseToWaypoint={(wp) => {
            if (wp.jointAngles) setJointAngles(wp.jointAngles);
            setIkTarget(wp.position);
          }}
          onDeleteWaypoint={(id) => setWaypoints((prev) => prev.filter((w) => w.id !== id))}
          onClearWaypoints={() => setWaypoints([])}
          selectedObstacleId={selectedObstacleId}
          onSelectObstacle={setSelectedObstacleId}
          candidates={candidates}
          isEnvisioning={isEnvisioning}
          ghostCandidateId={ghostCandidate?.id ?? null}
          onHoverGhost={setGhostCandidate}
          onApplyCandidate={handleApplyCandidate}
          onRunEnvision={() => runEnvision()}
        />

        <main className="relative min-w-0 flex-1 bg-[#0e1014]">
          <Viewport3D
            robot={activeRobot}
            mount={mount}
            jointAngles={jointAngles}
            task={task}
            analysis={analysis}
            solvedVolume={solvedVolume}
            bubbleShape={bubbleShape}
            ghostCandidate={ghostCandidate}
            ghostRobot={ghostRobot}
            vizMode={vizMode}
            sliceAxis={sliceAxis}
            slicePosition={slicePosition}
            sliceThickness={0.14}
            showEllipsoid={showEllipsoid}
            showObstacles={showObstacles}
            clickToIkEnabled={clickToIkEnabled}
            interactionMode={interactionMode}
            ikTarget={ikTarget}
            onSelectIkTarget={handleSelectIkTarget}
            waypoints={waypoints}
            onAddWaypoint={handleAddWaypoint}
            selectedObstacleId={selectedObstacleId}
            onSelectObstacle={setSelectedObstacleId}
            onMoveObstacle={handleMoveObstacle}
          />

          <ViewportOverlay
            robot={activeRobot}
            jointAngles={jointAngles}
            onJointChange={(idx, val) => {
              setJointAngles((prev) => {
                const next = [...prev];
                next[idx] = val;
                return next;
              });
              setIkTarget(null);
            }}
            onResetPose={() => {
              setJointAngles([...activeRobot.homeAngles]);
              setIkTarget(null);
              setLastIk(null);
            }}
            vizMode={vizMode}
            onVizModeChange={setVizMode}
            bubbleShape={bubbleShape}
            onBubbleShapeChange={setBubbleShape}
            solvedVolume={solvedVolume}
            sliceAxis={sliceAxis}
            onSliceAxisChange={setSliceAxis}
            slicePosition={slicePosition}
            onSlicePositionChange={setSlicePosition}
            showEllipsoid={showEllipsoid}
            onToggleEllipsoid={() => setShowEllipsoid((v) => !v)}
            showObstacles={showObstacles}
            onToggleObstacles={() => setShowObstacles((v) => !v)}
            clickToIkEnabled={clickToIkEnabled}
            onToggleClickToIk={() => setClickToIkEnabled((v) => !v)}
            interactionMode={interactionMode}
            onInteractionModeChange={setInteractionMode}
            lastIk={lastIk}
            liveCollisionLabel={livePoseCollision}
            analysis={analysis}
            isComputing={isComputing}
          />
        </main>
      </div>

      <ReportDrawer
        open={reportOpen}
        onClose={() => setReportOpen(false)}
        robot={activeRobot}
        analysis={analysis}
        candidates={candidates}
        onApplyCandidate={handleApplyCandidate}
      />
    </div>
  );
}
