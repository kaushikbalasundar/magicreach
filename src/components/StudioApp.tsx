"use client";

import React, { useCallback, useEffect, useMemo, useRef, useState } from "react";
import JSZip from "jszip";
import {
  DEFAULT_MOUNT,
  DEFAULT_TASK,
  type BubbleShape,
  type ConfigCandidate,
  type IKSolution,
  type MountConfig,
  type RobotModel,
  type SolvedWorkspaceVolume,
  type TaskConstraintSpec,
  type Vec3,
  type WorkspaceAnalysisResult,
} from "@/lib/kinematics";
import { getRobotCatalog } from "@/lib/robots/catalog";
import { MagicReachRosClient, type RosConnectionState } from "@/lib/ros/client";
import {
  rosCandidateToUi,
  rosIkToUi,
  rosRobotToUiModel,
  rosStateToUiAnalysis,
  uiMountToRos,
  uiTaskToRos,
} from "@/lib/ros/state-mapper";
import { HeaderBar } from "./HeaderBar";
import { LeftSidebar, type SidebarStep } from "./LeftSidebar";
import {
  ZenohViewport,
  type InteractionMode,
  type PinnedWaypoint,
  type SliceAxis,
  type VizMode,
  type ZenohVizMode,
} from "./ZenohViewport";
import { ViewportOverlay } from "./ViewportOverlay";
import { ReportDrawer } from "./ReportDrawer";

const DEFAULT_ZENOH_WS = "ws://127.0.0.1:7492";

export function StudioApp() {
  const initialCatalog = useMemo(() => getRobotCatalog(), []);
  const [robots, setRobots] = useState<RobotModel[]>(initialCatalog);
  const [activeRobotId, setActiveRobotId] = useState<string>("kuka-lbr-med-7");
  const activeRobot = useMemo(
    () => robots.find((r) => r.id === activeRobotId) || robots[0],
    [robots, activeRobotId]
  );

  const [wsUrl, setWsUrl] = useState<string>(DEFAULT_ZENOH_WS);
  const [rosStatus, setRosStatus] = useState<RosConnectionState>("connecting");
  const [rosError, setRosError] = useState<string | null>(null);
  const clientRef = useRef<MagicReachRosClient | null>(null);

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
    const initial = initialCatalog.find((r) => r.id === "kuka-lbr-med-7") || initialCatalog[0];
    return [...initial.homeAngles];
  });

  const [activeStep, setActiveStep] = useState<SidebarStep>("motion");
  const [analysis, setAnalysis] = useState<WorkspaceAnalysisResult | null>(null);
  const [solvedVolume, setSolvedVolume] = useState<SolvedWorkspaceVolume | null>(null);
  const [liveCollisionLabel, setLiveCollisionLabel] = useState<string | null>(null);
  const [isComputing, setIsComputing] = useState<boolean>(false);

  const [candidates, setCandidates] = useState<ConfigCandidate[]>([]);
  const [isEnvisioning, setIsEnvisioning] = useState<boolean>(false);
  const [ghostCandidate, setGhostCandidate] = useState<ConfigCandidate | null>(null);

  const [vizMode, setVizMode] = useState<VizMode>("bubbles");
  const [sliceAxis, setSliceAxis] = useState<SliceAxis>("none");
  const [slicePosition, setSlicePosition] = useState<number>(0.15);
  const [showEllipsoid, setShowEllipsoid] = useState<boolean>(true);
  const [showObstacles, setShowObstacles] = useState<boolean>(true);
  const [clickToIkEnabled, setClickToIkEnabled] = useState<boolean>(false);
  const [interactionMode, setInteractionMode] = useState<InteractionMode>("ik");
  const [lastIk, setLastIk] = useState<IKSolution | null>(null);

  const [waypoints, setWaypoints] = useState<PinnedWaypoint[]>([]);
  const [waypointDatum, setWaypointDatum] = useState<"base" | "world">("base");
  const [selectedObstacleId, setSelectedObstacleId] = useState<string | null>(null);

  const [reportOpen, setReportOpen] = useState<boolean>(false);
  const [uploadError, setUploadError] = useState<string | null>(null);

  // Track whether we should send user changes to the C++20 ROS 2 node
  const readyForCommandsRef = useRef<boolean>(false);

  // Parse optional ?router=ws://... query param
  useEffect(() => {
    if (typeof window === "undefined") return;
    const params = new URLSearchParams(window.location.search);
    const routerParam = params.get("router");
    if (routerParam) setWsUrl(routerParam);
  }, []);

  // Connect to live C++20 ROS 2 Lyrical node over rmw_zenohd WebSocket (native CDR)
  useEffect(() => {
    let cancelled = false;
    let retryTimer: ReturnType<typeof setTimeout> | null = null;

    const connect = async () => {
      try {
        setRosError(null);
        const client = await MagicReachRosClient.connect(wsUrl, (st) => {
          if (!cancelled) setRosStatus(st);
        });
        if (cancelled) {
          client.close();
          return;
        }
        clientRef.current = client;

        // Subscribe to latched /magicreach/state from C++20 node
        client.subscribeState((rosState) => {
          if (cancelled) return;
          const mapped = rosStateToUiAnalysis(rosState);
          setAnalysis(mapped.analysis);
          setSolvedVolume(mapped.solvedVolume);
          setActiveRobotId(rosState.active_robot.id);
          setLiveCollisionLabel(
            rosState.live_collision_free ? null : rosState.live_colliding_object || "Self-collision"
          );
          setIsComputing(false);

          // Update active robot metadata with authoritative Pinocchio joint limits
          const uiRobot = rosRobotToUiModel(rosState.active_robot);
          setRobots((prev) => {
            const exists = prev.some((r) => r.id === uiRobot.id);
            return exists
              ? prev.map((r) => (r.id === uiRobot.id ? { ...r, ...uiRobot, urdfXml: r.urdfXml } : r))
              : [uiRobot, ...prev];
          });
          readyForCommandsRef.current = true;
        });

        // Subscribe to live /joint_states published by C++20 node
        client.subscribeJointStates((js) => {
          if (cancelled) return;
          setJointAngles(Array.from(js.position));
        });

        // Fetch authoritative robot catalog from C++20 ROS 2 service
        try {
          const rosRobots = await client.listRobots();
          if (!cancelled && rosRobots.length > 0) {
            setRobots((prev) => {
              const xmlById = new Map(prev.map((r) => [r.id, r.urdfXml]));
              return rosRobots.map((rr) => ({
                ...rosRobotToUiModel(rr),
                urdfXml: xmlById.get(rr.id) ?? "",
              }));
            });
          }
        } catch {
          // Wait for node service readiness on reconnect
        }
      } catch (err) {
        if (!cancelled) {
          setRosStatus("closed");
          setRosError(
            err instanceof Error
              ? err.message
              : `Cannot reach rmw_zenohd at ${wsUrl}`
          );
          retryTimer = setTimeout(connect, 2500);
        }
      }
    };

    connect();
    return () => {
      cancelled = true;
      if (retryTimer) clearTimeout(retryTimer);
      clientRef.current?.close();
      clientRef.current = null;
      readyForCommandsRef.current = false;
    };
  }, [wsUrl]);

  // Debounced call to /magicreach/analyze_workspace whenever mount, task, threshold, or shape changes
  const sendAnalyze = useCallback(
    (m: MountConfig, t: TaskConstraintSpec, pct: number, shape: BubbleShape) => {
      const client = clientRef.current;
      if (!client || !readyForCommandsRef.current) return;
      setIsComputing(true);
      const sampleCount = (t.requiredEeRollDeg ?? 0) > 0 ? 900 : 1400;
      client
        .analyzeWorkspace(uiMountToRos(m), uiTaskToRos(t, pct, shape), sampleCount)
        .then((res) => {
          if (res.ok) {
            const mapped = rosStateToUiAnalysis(res.state);
            setAnalysis(mapped.analysis);
            setSolvedVolume(mapped.solvedVolume);
            setLiveCollisionLabel(
              res.state.live_collision_free
                ? null
                : res.state.live_colliding_object || "Self-collision"
            );
          }
          setIsComputing(false);
        })
        .catch(() => setIsComputing(false));
    },
    []
  );

  const analyzeTimerRef = useRef<ReturnType<typeof setTimeout> | null>(null);
  const scheduleAnalyze = useCallback(
    (m: MountConfig, t: TaskConstraintSpec, pct: number, shape: BubbleShape) => {
      if (analyzeTimerRef.current) clearTimeout(analyzeTimerRef.current);
      analyzeTimerRef.current = setTimeout(() => {
        sendAnalyze(m, t, pct, shape);
      }, 140);
    },
    [sendAnalyze]
  );

  const handleTaskChange = useCallback(
    (nextTask: TaskConstraintSpec) => {
      setTask(nextTask);
      scheduleAnalyze(mount, nextTask, minReachabilityPct, bubbleShape);
    },
    [mount, minReachabilityPct, bubbleShape, scheduleAnalyze]
  );

  const handleMountChange = useCallback(
    (nextMount: MountConfig) => {
      setMount(nextMount);
      scheduleAnalyze(nextMount, task, minReachabilityPct, bubbleShape);
    },
    [task, minReachabilityPct, bubbleShape, scheduleAnalyze]
  );

  const handleMinReachabilityChange = useCallback(
    (pct: number) => {
      setMinReachabilityPct(pct);
      scheduleAnalyze(mount, task, pct, bubbleShape);
    },
    [mount, task, bubbleShape, scheduleAnalyze]
  );

  const handleBubbleShapeChange = useCallback(
    (shape: BubbleShape) => {
      setBubbleShape(shape);
      scheduleAnalyze(mount, task, minReachabilityPct, shape);
    },
    [mount, task, minReachabilityPct, scheduleAnalyze]
  );

  const handleSelectRobot = useCallback(async (r: RobotModel) => {
    setActiveRobotId(r.id);
    setMount(DEFAULT_MOUNT);
    setLastIk(null);
    setGhostCandidate(null);
    const client = clientRef.current;
    if (!client) return;
    setIsComputing(true);
    try {
      await client.selectRobot(r.id);
    } finally {
      setIsComputing(false);
    }
  }, []);

  const handleUploadFile = useCallback(async (file: File) => {
    setUploadError(null);
    const client = clientRef.current;
    if (!client) {
      setUploadError("Connect to ROS 2 node first to load custom URDF.");
      return;
    }
    try {
      let urdfXml = "";
      if (file.name.toLowerCase().endsWith(".zip")) {
        const zip = await JSZip.loadAsync(await file.arrayBuffer());
        const urdfEntry = Object.values(zip.files).find(
          (f) => !f.dir && f.name.toLowerCase().endsWith(".urdf")
        );
        if (!urdfEntry) throw new Error("No .urdf file found inside .zip archive.");
        urdfXml = await urdfEntry.async("string");
      } else {
        urdfXml = await file.text();
      }
      setIsComputing(true);
      const res = await client.selectRobot(
        "",
        urdfXml,
        file.name.replace(/\.(urdf|xml|zip)$/i, "")
      );
      if (!res.ok) throw new Error(res.message);
    } catch (err) {
      setUploadError(err instanceof Error ? err.message : "Failed to load URDF on ROS 2 node.");
    } finally {
      setIsComputing(false);
    }
  }, []);

  const handlePointClicked = useCallback(
    async (pt: Vec3) => {
      const client = clientRef.current;
      if (!client) return;
      try {
        const resp = await client.solveIk(pt, true, true);
        const uiIk = rosIkToUi(resp);
        setLastIk(uiIk);
        setLiveCollisionLabel(
          resp.collision_free ? null : resp.colliding_object || "Collision"
        );
        if (interactionMode === "waypoint") {
          const id = `wp-${Date.now().toString(36)}`;
          const label = `WP ${waypoints.length + 1}`;
          setWaypoints((prev) => [
            ...prev,
            {
              id,
              label,
              position: pt,
              reachable: resp.success,
              feasible: resp.success && resp.collision_free,
              reason: !resp.success
                ? "Out of reach / approach cone"
                : !resp.collision_free
                ? `Collision: ${resp.colliding_object}`
                : undefined,
              achievableRzDeg: resp.achievable_spin_deg,
              jointAngles: uiIk.jointAngles,
            },
          ]);
        }
      } catch {
        // ignore transient timeout
      }
    },
    [interactionMode, waypoints.length]
  );

  const runEnvision = useCallback(async () => {
    const client = clientRef.current;
    if (!client) return;
    setIsEnvisioning(true);
    try {
      const rosCands = await client.optimizeConfig(true);
      setCandidates(rosCands.map(rosCandidateToUi));
    } finally {
      setIsEnvisioning(false);
    }
  }, []);

  const handleApplyCandidate = useCallback(
    async (c: ConfigCandidate) => {
      const client = clientRef.current;
      if (!client) return;
      setIsComputing(true);
      try {
        if (c.robotId !== activeRobotId) {
          await client.selectRobot(c.robotId);
        }
        setMount(c.mount);
        await client.analyzeWorkspace(
          uiMountToRos(c.mount),
          uiTaskToRos(task, minReachabilityPct, bubbleShape),
          1400
        );
      } finally {
        setIsComputing(false);
      }
    },
    [activeRobotId, task, minReachabilityPct, bubbleShape]
  );

  // Publish pinned 3D waypoints + datum X/Y/Z measurement lines to ROS 2 (/magicreach/waypoints)
  useEffect(() => {
    const client = clientRef.current;
    if (!client || rosStatus !== "open") return;
    const datum: Vec3 = waypointDatum === "base" ? mount.basePosition : [0, 0, 0];
    const datumLabel = waypointDatum === "base" ? "Base" : "World";
    client.publishWaypointMarkers(waypoints, datum, datumLabel);
  }, [waypoints, waypointDatum, mount.basePosition, rosStatus]);

  const handleJointChange = useCallback(
    (idx: number, val: number) => {
      setJointAngles((prev) => {
        const next = [...prev];
        next[idx] = val;
        clientRef.current?.setJointState(next, false).then((res) => {
          setLiveCollisionLabel(
            res.collision_free ? null : res.colliding_object || "Self-collision"
          );
        });
        return next;
      });
    },
    []
  );

  const handleResetPose = useCallback(() => {
    setLastIk(null);
    clientRef.current?.setJointState([], true).then((res) => {
      setLiveCollisionLabel(
        res.collision_free ? null : res.colliding_object || "Self-collision"
      );
    });
  }, []);

  const handleDownloadUrdf = useCallback(() => {
    const url = `/urdfs/${activeRobot.id}.urdf`;
    const a = document.createElement("a");
    a.href = url;
    a.download = `${activeRobot.id}.urdf`;
    a.click();
  }, [activeRobot.id]);

  const bestCandidate = candidates[0] ?? null;
  const zenohVizMode: ZenohVizMode =
    vizMode === "voxels" ? "bubbles" : (vizMode as ZenohVizMode);

  return (
    <div className="flex h-screen w-screen flex-col overflow-hidden bg-[#0e1014]">
      <HeaderBar
        robot={activeRobot}
        analysis={analysis}
        solvedVolume={solvedVolume}
        bubbleShape={bubbleShape}
        bestCandidate={bestCandidate}
        rosStatus={rosStatus}
        onOpenReport={() => setReportOpen(true)}
        onOpenEnvision={() => {
          setActiveStep("workspace");
          if (candidates.length === 0) runEnvision();
        }}
        onDownloadUrdf={handleDownloadUrdf}
      />

      <div className="flex min-h-0 flex-1 overflow-hidden">
        <LeftSidebar
          activeStep={activeStep}
          onStepChange={(st) => {
            setActiveStep(st);
            if (st === "workspace" && candidates.length === 0) {
              runEnvision();
            }
          }}
          robots={robots}
          activeRobot={activeRobot}
          onSelectRobot={handleSelectRobot}
          onUploadFile={handleUploadFile}
          uploadError={uploadError}
          mount={mount}
          onMountChange={handleMountChange}
          task={task}
          onTaskChange={handleTaskChange}
          solvedVolume={solvedVolume}
          minReachabilityPct={minReachabilityPct}
          onMinReachabilityChange={handleMinReachabilityChange}
          bubbleShape={bubbleShape}
          onBubbleShapeChange={handleBubbleShapeChange}
          onSelectPresetViz={(v) => setVizMode(v)}
          interactionMode={interactionMode}
          onInteractionModeChange={(m) => {
            setInteractionMode(m);
            if (m === "waypoint") setClickToIkEnabled(true);
          }}
          waypoints={waypoints}
          waypointDatum={waypointDatum}
          onWaypointDatumChange={setWaypointDatum}
          onPoseToWaypoint={(wp) => {
            if (wp.jointAngles) {
              setJointAngles(wp.jointAngles);
              clientRef.current?.setJointState(wp.jointAngles, false);
            }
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
          onRunEnvision={runEnvision}
        />

        <main className="relative min-w-0 flex-1 bg-[#0e1014]">
          <ZenohViewport
            wsUrl={wsUrl}
            vizMode={zenohVizMode}
            showEllipsoid={showEllipsoid}
            showObstacles={showObstacles}
            publishPointActive={clickToIkEnabled || interactionMode === "waypoint"}
            pinGroundZ={mount.basePosition[2] + 0.25}
            onPointClicked={handlePointClicked}
          />

          {waypoints.length > 0 && (() => {
            const latest = waypoints[waypoints.length - 1];
            const datum: Vec3 = waypointDatum === "base" ? mount.basePosition : [0, 0, 0];
            const dx = latest.position[0] - datum[0];
            const dy = latest.position[1] - datum[1];
            const dz = latest.position[2] - datum[2];
            const dist = Math.hypot(dx, dy, dz);
            const fmtS = (v: number) => `${v >= 0 ? "+" : ""}${v.toFixed(3)}`;
            return (
              <div className="pointer-events-auto absolute top-14 right-3 z-20 rounded border border-fuchsia-500/45 bg-[#13151a]/95 px-3 py-2 font-mono text-[10px] tabular shadow-lg">
                <div className="flex items-center justify-between gap-3">
                  <span className="flex items-center gap-1.5 font-semibold text-fuchsia-300">
                    <span
                      className={`h-2 w-2 rounded-full ${
                        latest.feasible ? "bg-fuchsia-400" : latest.reachable ? "bg-amber-400" : "bg-red-500"
                      }`}
                    />
                    {latest.label} from {waypointDatum === "base" ? "Robot Base" : "World"}
                  </span>
                  <span className="text-cyan-300">‖Δ‖ {dist.toFixed(3)} m</span>
                </div>
                <div className="mt-1 flex gap-3 text-[10px]">
                  <span className="text-red-400">ΔX {fmtS(dx)} m</span>
                  <span className="text-emerald-400">ΔY {fmtS(dy)} m</span>
                  <span className="text-blue-400">ΔZ {fmtS(dz)} m</span>
                </div>
              </div>
            );
          })()}

          {rosStatus !== "open" && (
            <div className="pointer-events-none absolute top-14 left-1/2 z-30 -translate-x-1/2 rounded border border-amber-500/50 bg-[#13151a]/95 px-3.5 py-2 font-mono text-[11px] text-amber-200">
              {rosStatus === "connecting" || rosStatus === "reconnecting"
                ? `Connecting to ROS 2 Lyrical via rmw_zenohd (${wsUrl})...`
                : `ROS 2 router offline (${rosError || wsUrl}) — start with: pixi run router & pixi run ros-node`}
            </div>
          )}

          <ViewportOverlay
            robot={activeRobot}
            jointAngles={jointAngles}
            onJointChange={handleJointChange}
            onResetPose={handleResetPose}
            vizMode={vizMode}
            onVizModeChange={setVizMode}
            bubbleShape={bubbleShape}
            onBubbleShapeChange={handleBubbleShapeChange}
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
            liveCollisionLabel={liveCollisionLabel}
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
