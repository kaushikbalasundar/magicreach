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
import {
  MagicReachRosClient,
  type RosBasePlacementResult,
  type RosConnectionState,
  type RosReplayStatus,
  type RosSolveProgress,
  type RosVolumeTourInfo,
  type RosWorkpieceResult,
} from "@/lib/ros/client";
import {
  rosCandidateToUi,
  rosIkToUi,
  rosRobotToUiModel,
  rosStateToUiAnalysis,
  uiMountToRos,
  uiTaskToRos,
} from "@/lib/ros/state-mapper";
import {
  buildMarkdownSpec,
  decodeWorkspaceUrl,
  encodeWorkspaceUrl,
  type DecodedWorkspaceParams,
} from "@/lib/share/url-state";
import { HeaderBar } from "./HeaderBar";
import { LeftSidebar, type SidebarStep } from "./LeftSidebar";
import {
  ZenohViewport,
  type CameraPreset,
  type InteractionMode,
  type PinnedWaypoint,
  type PointColorMode,
  type SliceAxis,
  type ZenohViewportHandle,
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
    targetZone: {
      ...DEFAULT_TASK.targetZone,
      shape: "none",
      rpy: [0, 0, 0],
    },
    approach: { mode: "any", axis: [0, 0, -1], maxTiltDeg: 35 },
    obstacles: [],
    payloadKg: 1.5,
    requiredEeRollDeg: 0,
    minReachabilityPct: 80,
    bubbleShape: "organic",
  }));
  const [minReachabilityPct, setMinReachabilityPct] = useState<number>(80);
  const [bubbleShape, setBubbleShape] = useState<BubbleShape>("organic");
  const [sampleCount, setSampleCount] = useState<number>(1400);

  const [jointAngles, setJointAngles] = useState<number[]>(() => {
    const initial = initialCatalog.find((r) => r.id === "kuka-lbr-med-7") || initialCatalog[0];
    return [...initial.homeAngles];
  });

  const [activeStep, setActiveStep] = useState<SidebarStep>("motion");
  const [analysis, setAnalysis] = useState<WorkspaceAnalysisResult | null>(null);
  const [solvedVolume, setSolvedVolume] = useState<SolvedWorkspaceVolume | null>(null);
  const [workspaceSolved, setWorkspaceSolved] = useState<boolean>(false);
  const [volumeTours, setVolumeTours] = useState<RosVolumeTourInfo[]>([]);
  const [liveCollisionLabel, setLiveCollisionLabel] = useState<string | null>(null);
  const [isComputing, setIsComputing] = useState<boolean>(false);
  const [solveProgress, setSolveProgress] = useState<RosSolveProgress | null>(null);
  const [lastSolveMs, setLastSolveMs] = useState<number | null>(null);
  const [showSolvedBanner, setShowSolvedBanner] = useState<boolean>(false);
  const solvedBannerTimerRef = useRef<ReturnType<typeof setTimeout> | null>(null);

  const [replayStatus, setReplayStatus] = useState<RosReplayStatus | null>(null);
  const [selectedReplayVolume, setSelectedReplayVolume] = useState<number>(-1);

  const [candidates, setCandidates] = useState<ConfigCandidate[]>([]);
  const [isEnvisioning, setIsEnvisioning] = useState<boolean>(false);
  const [ghostCandidate, setGhostCandidate] = useState<ConfigCandidate | null>(null);
  const [workpieceResult, setWorkpieceResult] = useState<RosWorkpieceResult | null>(null);
  const [workpiecePose, setWorkpiecePose] = useState<{
    position: Vec3;
    rpy: Vec3;
    scale: number;
    presetId: string;
  }>({
    position: [0.48, 0.0, 0.26],
    rpy: [0, 0, 0],
    scale: 1.0,
    presetId: "curved-panel",
  });
  const [isAnalyzingWorkpiece, setIsAnalyzingWorkpiece] = useState<boolean>(false);
  const [basePlacementResult, setBasePlacementResult] = useState<RosBasePlacementResult | null>(null);
  const [isComputingBaseMap, setIsComputingBaseMap] = useState<boolean>(false);

  const [showIsoSurface, setShowIsoSurface] = useState<boolean>(true);
  const [showReachEnvelope, setShowReachEnvelope] = useState<boolean>(true);
  const [showPoints, setShowPoints] = useState<boolean>(false);
  const [pointColorMode, setPointColorMode] = useState<PointColorMode>("useful");
  const [showSingularities, setShowSingularities] = useState<boolean>(false);
  const [showFloorGrid, setShowFloorGrid] = useState<boolean>(true);
  const [showTargetGrid, setShowTargetGrid] = useState<boolean>(true);
  const [showBaseGrid, setShowBaseGrid] = useState<boolean>(true);
  const [showWorkpiece, setShowWorkpiece] = useState<boolean>(true);
  const [showGizmos, setShowGizmos] = useState<boolean>(true);
  const [showObstacles, setShowObstacles] = useState<boolean>(true);
  const [sliceAxis, setSliceAxis] = useState<SliceAxis>("none");
  const [slicePosition, setSlicePosition] = useState<number>(0.0);
  const [clickToIkEnabled, setClickToIkEnabled] = useState<boolean>(false);
  const [interactionMode, setInteractionMode] = useState<InteractionMode>("ik");
  const [lastIk, setLastIk] = useState<IKSolution | null>(null);

  const [waypoints, setWaypoints] = useState<PinnedWaypoint[]>([]);
  const [waypointDatum, setWaypointDatum] = useState<"base" | "world">("base");
  const [waypointNotice, setWaypointNotice] = useState<string | null>(null);
  const wpCounterRef = useRef<number>(1);
  const wpNoticeTimerRef = useRef<ReturnType<typeof setTimeout> | null>(null);
  const [selectedObstacleId, setSelectedObstacleId] = useState<string | null>(null);

  const [reportOpen, setReportOpen] = useState<boolean>(false);
  const [showShortcuts, setShowShortcuts] = useState<boolean>(false);
  const [uploadError, setUploadError] = useState<string | null>(null);
  const viewportRef = useRef<ZenohViewportHandle | null>(null);
  const pendingUrlStateRef = useRef<DecodedWorkspaceParams | null>(null);
  const urlParsedOnceRef = useRef<boolean>(false);

  // Track whether we should send user changes to the C++20 ROS 2 node
  const readyForCommandsRef = useRef<boolean>(false);
  const activeStepRef = useRef<SidebarStep>(activeStep);
  activeStepRef.current = activeStep;
  const sliceAxisRef = useRef<SliceAxis>(sliceAxis);
  sliceAxisRef.current = sliceAxis;
  const slicePositionRef = useRef<number>(slicePosition);
  slicePositionRef.current = slicePosition;
  const mountRef = useRef<MountConfig>(mount);
  mountRef.current = mount;
  const taskRef = useRef<TaskConstraintSpec>(task);
  taskRef.current = task;
  const minReachRef = useRef<number>(minReachabilityPct);
  minReachRef.current = minReachabilityPct;
  const bubbleShapeRef = useRef<BubbleShape>(bubbleShape);
  bubbleShapeRef.current = bubbleShape;
  const sampleCountRef = useRef<number>(sampleCount);
  sampleCountRef.current = sampleCount;

  const flashSolvedBanner = useCallback((elapsedMs: number) => {
    setLastSolveMs(elapsedMs);
    setShowSolvedBanner(true);
    if (solvedBannerTimerRef.current) clearTimeout(solvedBannerTimerRef.current);
    solvedBannerTimerRef.current = setTimeout(() => setShowSolvedBanner(false), 4500);
  }, []);

  const handleAnalyzeWorkpiece = useCallback(
    async (spec: {
      preset_id?: string;
      custom_mesh_bytes?: string;
      filename?: string;
      position?: [number, number, number];
      rpy?: [number, number, number];
      scale?: number;
      target_count?: number;
      clear?: boolean;
    }) => {
      if (!clientRef.current) return;
      setIsAnalyzingWorkpiece(true);
      try {
        const res = await clientRef.current.analyzeWorkpiece(spec);
        if (spec.clear) {
          setWorkpieceResult(null);
        } else if (res.success) {
          setWorkpieceResult(res);
          setWorkpiecePose((prev) => ({
            position: spec.position ?? prev.position,
            rpy: spec.rpy ?? prev.rpy,
            scale: spec.scale ?? prev.scale,
            presetId: spec.preset_id ?? prev.presetId,
          }));
          setShowWorkpiece(true);
          setClickToIkEnabled(false);
          setWaypoints([]);
        }
      } finally {
        setIsAnalyzingWorkpiece(false);
      }
    },
    []
  );

  const handleComputeBasePlacement = useCallback(
    async (clear = false) => {
      if (!clientRef.current) return;
      setIsComputingBaseMap(true);
      try {
        const res = await clientRef.current.computeBasePlacement({
          use_active_workpiece: Boolean(workpieceResult),
          clear,
        });
        if (clear) {
          setBasePlacementResult(null);
        } else if (res.success) {
          setBasePlacementResult(res);
          setShowBaseGrid(true);
        }
      } finally {
        setIsComputingBaseMap(false);
      }
    },
    [workpieceResult]
  );

  const handleExportMap = useCallback(
    async (format: "pcd" | "csv" | "ply" | "workpiece_ply") => {
      if (!clientRef.current) return;
      const res = await clientRef.current.exportMap(format);
      if (!res.success || !res.content) return;
      const blob = new Blob([res.content], { type: res.mime_type || "text/plain" });
      const url = URL.createObjectURL(blob);
      const a = document.createElement("a");
      a.href = url;
      a.download = res.filename || `magicreach.${format}`;
      a.click();
      URL.revokeObjectURL(url);
    },
    []
  );

  // Parse optional ?router=ws://... and shareable workspace permalink params once on mount
  useEffect(() => {
    if (typeof window === "undefined" || urlParsedOnceRef.current) return;
    urlParsedOnceRef.current = true;
    const params = new URLSearchParams(window.location.search);
    const routerParam = params.get("router");
    if (routerParam) setWsUrl(routerParam);
    const decoded = decodeWorkspaceUrl(window.location.search);
    if (decoded) {
      pendingUrlStateRef.current = decoded;
      if (decoded.robotId) setActiveRobotId(decoded.robotId);
      if (decoded.mountPatch) {
        setMount((prev) => ({ ...prev, ...decoded.mountPatch }));
      }
      if (decoded.taskPatch) {
        setTask((prev) => ({
          ...prev,
          ...decoded.taskPatch,
          approach: decoded.taskPatch?.approach ?? prev.approach,
          targetZone: decoded.taskPatch?.targetZone ?? prev.targetZone,
        }));
      }
      if (typeof decoded.minReachabilityPct === "number") {
        setMinReachabilityPct(decoded.minReachabilityPct);
      }
      if (decoded.bubbleShape) {
        setBubbleShape(decoded.bubbleShape);
      }
      if (typeof decoded.sampleCount === "number") {
        setSampleCount(decoded.sampleCount);
        sampleCountRef.current = decoded.sampleCount;
      }
      if (decoded.autoSolve) {
        setActiveStep("workspace");
        activeStepRef.current = "workspace";
      }
    }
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
          setWorkspaceSolved(Boolean(rosState.workspace_solved));
          setVolumeTours(Array.from(rosState.volume_tours ?? []));
          if (!pendingUrlStateRef.current?.robotId) {
            setActiveRobotId(rosState.active_robot.id);
          }
          setLiveCollisionLabel(
            rosState.live_collision_free ? null : rosState.live_colliding_object || "Self-collision"
          );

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

        // Subscribe to real-time /magicreach/solve_progress from C++20 node
        client.subscribeProgress((prog) => {
          if (cancelled) return;
          setSolveProgress(prog);
          if (prog.active) {
            setIsComputing(true);
            setShowSolvedBanner(false);
          } else if (prog.done) {
            setIsComputing(false);
            if (prog.progress_pct >= 99) {
              flashSolvedBanner(prog.elapsed_ms);
            }
          }
        });

        // Subscribe to live /magicreach/replay_status from C++20 node
        client.subscribeReplayStatus((st) => {
          if (cancelled) return;
          setReplayStatus(st);
        });

        // Subscribe to live /magicreach/workpiece_status so 3D drags sync sidebar coordinates & score
        client.subscribeWorkpieceStatus((st) => {
          if (cancelled) return;
          if (!st.active) {
            setWorkpieceResult(null);
            return;
          }
          setWorkpiecePose({
            position: [st.position[0], st.position[1], st.position[2]],
            rpy: [st.rpy[0], st.rpy[1], st.rpy[2]],
            scale: st.scale,
            presetId: st.preset_id || "curved-panel",
          });
          setWorkpieceResult({
            success: true,
            message: "Workpiece updated",
            name: st.name,
            vertex_count: st.vertex_count,
            triangle_count: st.triangle_count,
            target_count: st.target_count,
            reachable_count: st.reachable_count,
            feasible_count: st.feasible_count,
            coverage_pct: st.coverage_pct,
            mean_reach_score: st.mean_reach_score,
            mean_clearance_m: st.mean_clearance_m,
            compute_time_ms: st.compute_time_ms,
            note: st.note,
          });
        });

        // Subscribe to live /joint_states — throttled & diff-checked so idle 2 Hz heartbeat NEVER re-renders React!
        let lastJointSyncMs = 0;
        let lastJointArr: number[] = [];
        client.subscribeJointStates((js) => {
          if (cancelled) return;
          const now = performance.now();
          if (now - lastJointSyncMs < 250) return;
          const pos = js.position;
          let changed = pos.length !== lastJointArr.length;
          if (!changed) {
            for (let i = 0; i < pos.length; i++) {
              if (Math.abs(pos[i] - lastJointArr[i]) > 0.002) {
                changed = true;
                break;
              }
            }
          }
          if (!changed) return;
          lastJointSyncMs = now;
          lastJointArr = Array.from(pos);
          setJointAngles(lastJointArr);
        });

        // Reset any stale ROS 2 slice plane once on initial page load so viewport matches Slice: 3D
        client.setSlice("none", 0.0).catch(() => {});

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

        // Hydrate shareable permalink URL state once connected to ROS 2
        if (!cancelled && pendingUrlStateRef.current) {
          const decoded = pendingUrlStateRef.current;
          pendingUrlStateRef.current = null;
          readyForCommandsRef.current = true;

          const nextMount: MountConfig = decoded.mountPatch
            ? { ...mountRef.current, ...decoded.mountPatch }
            : mountRef.current;
          const nextTask: TaskConstraintSpec = decoded.taskPatch
            ? {
                ...taskRef.current,
                ...decoded.taskPatch,
                approach: decoded.taskPatch.approach ?? taskRef.current.approach,
                targetZone: decoded.taskPatch.targetZone ?? taskRef.current.targetZone,
              }
            : taskRef.current;
          const nextPct = decoded.minReachabilityPct ?? minReachRef.current;
          const nextShape = decoded.bubbleShape ?? bubbleShapeRef.current;
          const nextSamples = decoded.sampleCount ?? sampleCountRef.current;

          try {
            if (decoded.robotId) {
              await client.selectRobot(decoded.robotId);
            }
            if (decoded.autoSolve) {
              setActiveStep("workspace");
              activeStepRef.current = "workspace";
              const t0 = performance.now();
              setIsComputing(true);
              setShowSolvedBanner(false);
              const res = await client.analyzeWorkspace(
                uiMountToRos(nextMount),
                uiTaskToRos(nextTask, nextPct, nextShape),
                nextSamples,
                false
              );
              if (!cancelled && res.ok) {
                const mapped = rosStateToUiAnalysis(res.state);
                setAnalysis(mapped.analysis);
                setSolvedVolume(mapped.solvedVolume);
                setWorkspaceSolved(Boolean(res.state.workspace_solved));
                setVolumeTours(Array.from(res.state.volume_tours ?? []));
                flashSolvedBanner(Math.round(performance.now() - t0));
              }
              if (!cancelled) setIsComputing(false);
            } else {
              await client.analyzeWorkspace(
                uiMountToRos(nextMount),
                uiTaskToRos(nextTask, nextPct, nextShape),
                1400,
                true
              );
            }
          } catch {
            if (!cancelled) setIsComputing(false);
          }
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
      if (solvedBannerTimerRef.current) clearTimeout(solvedBannerTimerRef.current);
      if (wpNoticeTimerRef.current) clearTimeout(wpNoticeTimerRef.current);
      clientRef.current?.close();
      clientRef.current = null;
      readyForCommandsRef.current = false;
    };
  }, [wsUrl, flashSolvedBanner]);

  // Lightweight (< 2 ms) Stage 1 & Stage 2 preview update (updates gizmos, mount, obstacles WITHOUT solving)
  const previewTimerRef = useRef<ReturnType<typeof setTimeout> | null>(null);
  const schedulePreview = useCallback(
    (m: MountConfig, t: TaskConstraintSpec, pct: number, shape: BubbleShape) => {
      setWorkspaceSolved(false);
      setShowSolvedBanner(false);
      setVolumeTours([]);
      if (previewTimerRef.current) clearTimeout(previewTimerRef.current);
      previewTimerRef.current = setTimeout(() => {
        const client = clientRef.current;
        if (!client || !readyForCommandsRef.current) return;
        client
          .analyzeWorkspace(uiMountToRos(m), uiTaskToRos(t, pct, shape), 1400, true)
          .catch(() => {});
      }, 60);
    },
    []
  );

  // Full Stage 3 workspace solve with real-time progress bar
  const sendSolveWorkspace = useCallback(
    (
      m: MountConfig,
      t: TaskConstraintSpec,
      pct: number,
      shape: BubbleShape,
      samplesOverride?: number
    ) => {
      const client = clientRef.current;
      if (!client || !readyForCommandsRef.current) return;
      const targetSamples = samplesOverride ?? sampleCountRef.current;
      const t0 = performance.now();
      setIsComputing(true);
      setShowSolvedBanner(false);
      setSolveProgress({
        active: true,
        done: false,
        progress_pct: 4,
        phase: "Dispatching workspace solve to C++20 ROS 2 node...",
        samples_done: 0,
        samples_total: targetSamples,
        elapsed_ms: 0,
        feasible_volume_liters: 0,
      });
      // Ensure ROS 2 node slice state matches UI's active Slice pill (prevents stale slice plane after page reload)
      client.setSlice(sliceAxisRef.current, slicePositionRef.current).catch(() => {});
      client
        .analyzeWorkspace(uiMountToRos(m), uiTaskToRos(t, pct, shape), targetSamples, false)
        .then((res) => {
          if (res.ok) {
            const mapped = rosStateToUiAnalysis(res.state);
            setAnalysis(mapped.analysis);
            setSolvedVolume(mapped.solvedVolume);
            setWorkspaceSolved(Boolean(res.state.workspace_solved));
            setVolumeTours(Array.from(res.state.volume_tours ?? []));
            setLiveCollisionLabel(
              res.state.live_collision_free
                ? null
                : res.state.live_colliding_object || "Self-collision"
            );
            flashSolvedBanner(Math.round(performance.now() - t0));
          }
          setIsComputing(false);
        })
        .catch(() => setIsComputing(false));
    },
    [flashSolvedBanner]
  );

  const solveTimerRef = useRef<ReturnType<typeof setTimeout> | null>(null);
  const scheduleStage3Solve = useCallback(
    (m: MountConfig, t: TaskConstraintSpec, pct: number, shape: BubbleShape) => {
      if (solveTimerRef.current) clearTimeout(solveTimerRef.current);
      solveTimerRef.current = setTimeout(() => {
        sendSolveWorkspace(m, t, pct, shape);
      }, 90);
    },
    [sendSolveWorkspace]
  );

  // Stage 1 & 2 changes ONLY preview live; Stage 3 changes re-solve!
  const handleTaskChange = useCallback(
    (nextTask: TaskConstraintSpec) => {
      setTask(nextTask);
      setCandidates([]);
      if (nextTask.targetZone.shape !== "none" && taskRef.current.targetZone.shape === "none") {
        setShowTargetGrid(true);
      }
      if (activeStepRef.current === "workspace") {
        scheduleStage3Solve(mount, nextTask, minReachabilityPct, bubbleShape);
      } else {
        schedulePreview(mount, nextTask, minReachabilityPct, bubbleShape);
      }
    },
    [mount, minReachabilityPct, bubbleShape, schedulePreview, scheduleStage3Solve]
  );

  const handleMountChange = useCallback(
    (nextMount: MountConfig) => {
      setMount(nextMount);
      setCandidates([]);
      if (activeStepRef.current === "workspace") {
        scheduleStage3Solve(nextMount, task, minReachabilityPct, bubbleShape);
      } else {
        schedulePreview(nextMount, task, minReachabilityPct, bubbleShape);
      }
    },
    [task, minReachabilityPct, bubbleShape, schedulePreview, scheduleStage3Solve]
  );

  const handleMinReachabilityChange = useCallback(
    (pct: number) => {
      setMinReachabilityPct(pct);
      if (activeStepRef.current === "workspace" || workspaceSolved) {
        scheduleStage3Solve(mount, task, pct, bubbleShape);
      }
    },
    [mount, task, bubbleShape, workspaceSolved, scheduleStage3Solve]
  );

  const handleBubbleShapeChange = useCallback(
    (shape: BubbleShape) => {
      setBubbleShape(shape);
      if (activeStepRef.current === "workspace" || workspaceSolved) {
        scheduleStage3Solve(mount, task, minReachabilityPct, shape);
      }
    },
    [mount, task, minReachabilityPct, workspaceSolved, scheduleStage3Solve]
  );

  const handleSampleCountChange = useCallback(
    (nextCount: number) => {
      setSampleCount(nextCount);
      sampleCountRef.current = nextCount;
      if (activeStepRef.current === "workspace" || workspaceSolved) {
        sendSolveWorkspace(mount, task, minReachabilityPct, bubbleShape, nextCount);
      }
    },
    [mount, task, minReachabilityPct, bubbleShape, workspaceSolved, sendSolveWorkspace]
  );

  const handleSelectRobot = useCallback(async (r: RobotModel) => {
    if (previewTimerRef.current) {
      clearTimeout(previewTimerRef.current);
      previewTimerRef.current = null;
    }
    if (solveTimerRef.current) {
      clearTimeout(solveTimerRef.current);
      solveTimerRef.current = null;
    }
    setActiveRobotId(r.id);
    setMount(DEFAULT_MOUNT);
    setLastIk(null);
    setGhostCandidate(null);
    setWorkspaceSolved(false);
    setShowSolvedBanner(false);
    setVolumeTours([]);
    setCandidates([]);
    const client = clientRef.current;
    if (!client) return;
    try {
      const res = await client.selectRobot(r.id);
      if (!res.ok) {
        setWaypointNotice(res.message || `Failed to load ${r.name}`);
        if (wpNoticeTimerRef.current) clearTimeout(wpNoticeTimerRef.current);
        wpNoticeTimerRef.current = setTimeout(() => setWaypointNotice(null), 4000);
      }
    } catch (err) {
      setWaypointNotice(
        `Failed to switch to ${r.name}: ${err instanceof Error ? err.message : "ROS 2 service error"}`
      );
      if (wpNoticeTimerRef.current) clearTimeout(wpNoticeTimerRef.current);
      wpNoticeTimerRef.current = setTimeout(() => setWaypointNotice(null), 4000);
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
      setWorkspaceSolved(false);
      setVolumeTours([]);
      const res = await client.selectRobot(
        "",
        urdfXml,
        file.name.replace(/\.(urdf|xml|zip)$/i, "")
      );
      if (!res.ok) throw new Error(res.message);
    } catch (err) {
      setUploadError(err instanceof Error ? err.message : "Failed to load URDF on ROS 2 node.");
    }
  }, []);

  const handlePointClicked = useCallback(
    async (pt: Vec3) => {
      const client = clientRef.current;
      if (!client) return;

      // Guard against horizon ray-plane clicks shooting 20+ meters away from the robot
      const distFromBase = Math.hypot(
        pt[0] - mount.basePosition[0],
        pt[1] - mount.basePosition[1],
        pt[2] - mount.basePosition[2]
      );
      const maxClickRadius = Math.max(2.2, activeRobot.maxReachM * 2.5);
      if (distFromBase > maxClickRadius) {
        setWaypointNotice(
          `Click landed ${distFromBase.toFixed(1)} m away — click closer to the robot (< ${maxClickRadius.toFixed(1)} m)`
        );
        if (wpNoticeTimerRef.current) clearTimeout(wpNoticeTimerRef.current);
        wpNoticeTimerRef.current = setTimeout(() => setWaypointNotice(null), 3000);
        return;
      }

      try {
        const resp = await client.solveIk(pt, true, true);
        const uiIk = rosIkToUi(resp);
        setLastIk(uiIk);
        setLiveCollisionLabel(
          resp.collision_free ? null : resp.colliding_object || "Collision"
        );
        // IK Probe click poses the arm AND drops a single clean measurement marker from Robot Base
        setWaypoints([
          {
            id: "ik-probe",
            label: "Probe",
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
      } catch {
        // ignore transient timeout
      }
    },
    [interactionMode, mount.basePosition, activeRobot.maxReachM]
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

  const handleStepChange = useCallback(
    (nextStep: SidebarStep) => {
      setActiveStep(nextStep);
      if (nextStep !== "workspace" && replayStatus?.playing) {
        clientRef.current?.controlReplay(false).catch(() => {});
      }
      if (nextStep === "workspace") {
        if (!workspaceSolved && !isComputing) {
          sendSolveWorkspace(mount, task, minReachabilityPct, bubbleShape);
        }
      }
    },
    [
      replayStatus?.playing,
      workspaceSolved,
      isComputing,
      sendSolveWorkspace,
      mount,
      task,
      minReachabilityPct,
      bubbleShape,
    ]
  );

  const handleToggleReplay = useCallback(() => {
    const client = clientRef.current;
    if (!client) return;
    const start = !replayStatus?.playing;
    client
      .controlReplay(start, selectedReplayVolume, 1.0)
      .then((res) => {
        if (!res.playing && start) {
          setWaypointNotice(res.message || "No continuous volumes available to replay");
          if (wpNoticeTimerRef.current) clearTimeout(wpNoticeTimerRef.current);
          wpNoticeTimerRef.current = setTimeout(() => setWaypointNotice(null), 3000);
        }
      })
      .catch((err) => {
        setWaypointNotice(
          `Replay failed: ${err instanceof Error ? err.message : "ROS 2 service timeout"}`
        );
        if (wpNoticeTimerRef.current) clearTimeout(wpNoticeTimerRef.current);
        wpNoticeTimerRef.current = setTimeout(() => setWaypointNotice(null), 3500);
      });
  }, [replayStatus?.playing, selectedReplayVolume]);

  const handleSelectReplayVolume = useCallback(
    (idx: number) => {
      setSelectedReplayVolume(idx);
      if (replayStatus?.playing) {
        clientRef.current?.controlReplay(true, idx, 1.0).catch(() => {});
      }
    },
    [replayStatus?.playing]
  );

  const handleApplyCandidate = useCallback(
    async (c: ConfigCandidate) => {
      const client = clientRef.current;
      if (!client) return;
      if (c.robotId !== activeRobotId) {
        await client.selectRobot(c.robotId);
      }
      setMount(c.mount);
      sendSolveWorkspace(c.mount, task, minReachabilityPct, bubbleShape);
    },
    [activeRobotId, task, minReachabilityPct, bubbleShape, sendSolveWorkspace]
  );

  // Publish live cross-section slice plane ONLY on explicit user interaction (never on passive reconnect)
  const handleSliceAxisChange = useCallback(
    (axis: SliceAxis) => {
      setSliceAxis(axis);
      const client = clientRef.current;
      if (client && readyForCommandsRef.current) {
        client.setSlice(axis, slicePosition).catch(() => {});
      }
    },
    [slicePosition]
  );

  const handleSlicePositionChange = useCallback(
    (pos: number) => {
      setSlicePosition(pos);
      const client = clientRef.current;
      if (client && readyForCommandsRef.current) {
        client.setSlice(sliceAxis, pos).catch(() => {});
      }
    },
    [sliceAxis]
  );

  // Publish pinned 3D waypoints + datum X/Y/Z measurement lines to ROS 2 (/magicreach/waypoints)
  useEffect(() => {
    const client = clientRef.current;
    if (!client || rosStatus !== "open") return;
    const datum: Vec3 = waypointDatum === "base" ? mount.basePosition : [0, 0, 0];
    const datumLabel = waypointDatum === "base" ? "Base" : "World";
    client.publishWaypointMarkers(waypoints, datum, datumLabel);
  }, [waypoints, waypointDatum, mount.basePosition, rosStatus]);

  const handleJointChange = useCallback((idx: number, val: number) => {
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
  }, []);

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

  const copyTextToClipboard = useCallback(async (text: string): Promise<boolean> => {
    try {
      if (navigator.clipboard && window.isSecureContext) {
        await navigator.clipboard.writeText(text);
        return true;
      }
    } catch {
      // fall through to textarea fallback
    }
    try {
      const ta = document.createElement("textarea");
      ta.value = text;
      ta.style.position = "fixed";
      ta.style.left = "-9999px";
      document.body.appendChild(ta);
      ta.focus();
      ta.select();
      const ok = document.execCommand("copy");
      document.body.removeChild(ta);
      return ok;
    } catch {
      return false;
    }
  }, []);

  const buildCurrentShareUrl = useCallback(() => {
    const baseHref = typeof window !== "undefined" ? window.location.href : "http://localhost:3005/";
    return encodeWorkspaceUrl(baseHref, {
      robotId: activeRobot.id,
      mount,
      task,
      minReachabilityPct,
      bubbleShape,
      sampleCount,
      autoSolve: true,
    });
  }, [activeRobot.id, mount, task, minReachabilityPct, bubbleShape, sampleCount]);

  const handleShareLink = useCallback(async () => {
    const shareUrl = buildCurrentShareUrl();
    if (typeof window !== "undefined") {
      try {
        window.history.replaceState(null, "", shareUrl);
      } catch {
        // ignore history error
      }
    }
    return copyTextToClipboard(shareUrl);
  }, [buildCurrentShareUrl, copyTextToClipboard]);

  const handleCopyMarkdown = useCallback(async () => {
    const shareUrl = buildCurrentShareUrl();
    const md = buildMarkdownSpec(
      activeRobot,
      mount,
      task,
      analysis,
      solvedVolume,
      minReachabilityPct,
      bubbleShape,
      shareUrl
    );
    return copyTextToClipboard(md);
  }, [
    buildCurrentShareUrl,
    activeRobot,
    mount,
    task,
    analysis,
    solvedVolume,
    minReachabilityPct,
    bubbleShape,
    copyTextToClipboard,
  ]);

  const handleCameraPreset = useCallback((preset: CameraPreset) => {
    viewportRef.current?.setCameraPreset(preset);
  }, []);

  const handleCaptureSnapshot = useCallback(async () => {
    if (!viewportRef.current) return false;
    const activeVol = solvedVolume?.shapes[bubbleShape];
    const feasibleLabel =
      workspaceSolved && activeVol
        ? `Feasible (ρ≥${minReachabilityPct}%): ${activeVol.volumeLiters} L (${activeVol.label})`
        : "Preview Mode (Unsolved)";
    const maxReachLabel = analysis?.metrics
      ? `Max Reach: ${analysis.metrics.totalReachableVolumeLiters} L`
      : "";
    const parts: string[] = [];
    if (task.approach.mode !== "any") {
      parts.push(`${task.approach.mode} ±${Math.round(task.approach.maxTiltDeg)}°`);
    }
    if ((task.requiredEeRollDeg ?? 0) > 0) parts.push(`Rz ±${Math.round(task.requiredEeRollDeg ?? 0)}°`);
    if (task.payloadKg > 0) parts.push(`${task.payloadKg.toFixed(1)} kg`);
    if ((task.maxCartesianSpeedMs ?? 0) > 0) parts.push(`v≥${(task.maxCartesianSpeedMs ?? 0).toFixed(2)}m/s`);
    if ((task.maxAngularSpeedDegS ?? 0) > 0) parts.push(`ω≥${Math.round(task.maxAngularSpeedDegS ?? 0)}°/s`);
    if (task.enforceSingleBranch) parts.push("1-Branch");
    const constraintsLabel = parts.length > 0 ? parts.join(" · ") : "Unconstrained nominal reach";

    return viewportRef.current.captureSnapshot({
      robotName: activeRobot.name,
      robotSpec: `${activeRobot.dof} DOF · ${(activeRobot.maxReachM * 1000).toFixed(0)} mm · ${activeRobot.payloadKg} kg`,
      feasibleLabel,
      maxReachLabel,
      constraintsLabel,
      filename: `magicreach-${activeRobot.id}-${bubbleShape}.png`,
    });
  }, [
    activeRobot,
    analysis,
    solvedVolume,
    bubbleShape,
    workspaceSolved,
    minReachabilityPct,
    task,
  ]);

  // Pro CAD keyboard shortcuts (1/2/3, Space, R/T/F/V, M, S, ?, Esc)
  useEffect(() => {
    const onKeyDown = (e: KeyboardEvent) => {
      if (e.metaKey || e.ctrlKey || e.altKey) return;
      const target = e.target as HTMLElement | null;
      if (
        target &&
        (target.tagName === "INPUT" ||
          target.tagName === "TEXTAREA" ||
          target.tagName === "SELECT" ||
          target.isContentEditable)
      ) {
        return;
      }

      if (e.key === "Escape") {
        if (showShortcuts) setShowShortcuts(false);
        if (reportOpen) setReportOpen(false);
        return;
      }
      if (e.key === "?") {
        e.preventDefault();
        setShowShortcuts((v) => !v);
        return;
      }
      if (e.key === "1") {
        handleStepChange("motion");
      } else if (e.key === "2") {
        handleStepChange("scene");
      } else if (e.key === "3") {
        handleStepChange("workspace");
      } else if (e.key === " ") {
        if (activeStepRef.current === "workspace" && workspaceSolved && volumeTours.length > 0) {
          e.preventDefault();
          handleToggleReplay();
        }
      } else if (e.key === "r" || e.key === "R") {
        viewportRef.current?.setCameraPreset("iso");
      } else if (e.key === "t" || e.key === "T") {
        viewportRef.current?.setCameraPreset("top");
      } else if (e.key === "f" || e.key === "F") {
        viewportRef.current?.setCameraPreset("front");
      } else if (e.key === "v" || e.key === "V") {
        viewportRef.current?.setCameraPreset("side");
      } else if (e.key === "m" || e.key === "M") {
        setShowReachEnvelope((v) => !v);
      } else if (e.key === "s" || e.key === "S") {
        void handleCaptureSnapshot();
      }
    };
    window.addEventListener("keydown", onKeyDown);
    return () => window.removeEventListener("keydown", onKeyDown);
  }, [
    showShortcuts,
    reportOpen,
    workspaceSolved,
    volumeTours.length,
    handleStepChange,
    handleToggleReplay,
    handleCaptureSnapshot,
  ]);

  const bestCandidate = candidates[0] ?? null;

  return (
    <div className="flex h-screen w-screen flex-col overflow-hidden bg-[#0e1014]">
      <HeaderBar
        robot={activeRobot}
        analysis={analysis}
        solvedVolume={solvedVolume}
        workspaceSolved={workspaceSolved}
        isComputing={isComputing}
        minReachabilityPct={minReachabilityPct}
        bubbleShape={bubbleShape}
        bestCandidate={bestCandidate}
        rosStatus={rosStatus}
        onOpenReport={() => setReportOpen(true)}
        onOpenEnvision={() => handleStepChange("workspace")}
        onDownloadUrdf={handleDownloadUrdf}
        onShareLink={handleShareLink}
        onCopyMarkdown={handleCopyMarkdown}
      />

      <div className="flex min-h-0 flex-1 overflow-hidden">
        <LeftSidebar
          activeStep={activeStep}
          onStepChange={handleStepChange}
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
          sampleCount={sampleCount}
          solvedSampleCount={
            solveProgress && solveProgress.done && solveProgress.samples_total > 0
              ? solveProgress.samples_total
              : (solvedVolume?.shapes.organic.sampleCount ?? 0)
          }
          onSampleCountChange={handleSampleCountChange}
          onSelectPresetViz={(v) => {
            if (v === "bubbles") {
              setShowIsoSurface(true);
            } else if (v === "useful" || v === "roll") {
              setShowPoints(true);
              setPointColorMode(v);
            }
          }}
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
          workspaceSolved={workspaceSolved}
          isComputing={isComputing}
          solveProgress={solveProgress}
          bottleneck={analysis?.metrics.bottlenecks?.[0]}
          lastSolveMs={lastSolveMs}
          onSolveWorkspace={() =>
            sendSolveWorkspace(mount, task, minReachabilityPct, bubbleShape)
          }
          volumeTours={volumeTours}
          replayStatus={replayStatus}
          selectedReplayVolume={selectedReplayVolume}
          onSelectReplayVolume={handleSelectReplayVolume}
          onToggleReplay={handleToggleReplay}
          workpieceResult={workpieceResult}
          workpiecePose={workpiecePose}
          isAnalyzingWorkpiece={isAnalyzingWorkpiece}
          onAnalyzeWorkpiece={handleAnalyzeWorkpiece}
          onExportWorkpiecePly={() => handleExportMap("workpiece_ply")}
          basePlacementResult={basePlacementResult}
          isComputingBaseMap={isComputingBaseMap}
          onComputeBasePlacement={handleComputeBasePlacement}
          onApplyOptimalBase={() => {
            if (!basePlacementResult) return;
            const nextMount: MountConfig = {
              ...mount,
              label: "IRM Optimal",
              basePosition: [
                Number(basePlacementResult.best_position[0]),
                Number(basePlacementResult.best_position[1]),
                Number(basePlacementResult.best_position[2]),
              ],
              baseRpy: [mount.baseRpy[0], mount.baseRpy[1], basePlacementResult.best_yaw_rad],
            };
            setMount(nextMount);
            sendSolveWorkspace(nextMount, task, minReachabilityPct, bubbleShape);
          }}
        />

        <main className="relative min-w-0 flex-1 bg-[#0e1014]">
          <ZenohViewport
            ref={viewportRef}
            wsUrl={wsUrl}
            showIsoSurface={showIsoSurface}
            showReachEnvelope={showReachEnvelope}
            showPoints={showPoints}
            pointColorMode={pointColorMode}
            showSingularities={showSingularities}
            showFloorGrid={showFloorGrid}
            showTargetGrid={showTargetGrid}
            showBaseGrid={showBaseGrid}
            showWorkpiece={showWorkpiece}
            showGizmos={showGizmos}
            showObstacles={showObstacles}
            publishPointActive={clickToIkEnabled}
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
                  <button
                    onClick={() => setWaypoints([])}
                    className="ml-1 text-[10px] text-zinc-500 hover:text-zinc-200"
                    title="Clear probe marker"
                  >
                    ×
                  </button>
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
            showIsoSurface={showIsoSurface}
            onToggleIsoSurface={() => setShowIsoSurface((v) => !v)}
            showReachEnvelope={showReachEnvelope}
            onToggleReachEnvelope={() => setShowReachEnvelope((v) => !v)}
            showPoints={showPoints}
            onTogglePoints={() => setShowPoints((v) => !v)}
            pointColorMode={pointColorMode}
            onPointColorModeChange={setPointColorMode}
            showFloorGrid={showFloorGrid}
            onToggleFloorGrid={() => setShowFloorGrid((v) => !v)}
            showTargetGrid={showTargetGrid}
            onToggleTargetGrid={() => setShowTargetGrid((v) => !v)}
            hasTargetGrid={task.targetZone.shape !== "none"}
            showBaseGrid={showBaseGrid}
            onToggleBaseGrid={() => setShowBaseGrid((v) => !v)}
            hasBaseGrid={Boolean(basePlacementResult)}
            showWorkpiece={showWorkpiece}
            onToggleWorkpiece={() => setShowWorkpiece((v) => !v)}
            hasWorkpiece={Boolean(workpieceResult)}
            showGizmos={showGizmos}
            onToggleGizmos={() => setShowGizmos((v) => !v)}
            showSingularities={showSingularities}
            onToggleSingularities={() => setShowSingularities((v) => !v)}
            showObstacles={showObstacles}
            onToggleObstacles={() => setShowObstacles((v) => !v)}
            onShowAllLayers={() => {
              setShowIsoSurface(true);
              setShowReachEnvelope(true);
              setShowPoints(true);
              setShowSingularities(true);
              setShowFloorGrid(true);
              setShowTargetGrid(true);
              setShowBaseGrid(true);
              setShowWorkpiece(true);
              setShowGizmos(true);
              setShowObstacles(true);
            }}
            onRobotOnlyLayers={() => {
              setShowIsoSurface(false);
              setShowReachEnvelope(false);
              setShowPoints(false);
              setShowSingularities(false);
              setShowFloorGrid(false);
              setShowTargetGrid(false);
              setShowBaseGrid(false);
              setShowWorkpiece(false);
              setShowGizmos(false);
              setShowObstacles(false);
            }}
            bubbleShape={bubbleShape}
            onBubbleShapeChange={handleBubbleShapeChange}
            solvedVolume={solvedVolume}
            sliceAxis={sliceAxis}
            onSliceAxisChange={handleSliceAxisChange}
            slicePosition={slicePosition}
            onSlicePositionChange={handleSlicePositionChange}
            clickToIkEnabled={clickToIkEnabled}
            onToggleClickToIk={() => setClickToIkEnabled((v) => !v)}
            interactionMode={interactionMode}
            onInteractionModeChange={setInteractionMode}
            lastIk={lastIk}
            liveCollisionLabel={liveCollisionLabel}
            analysis={analysis}
            isComputing={isComputing}
            workspaceSolved={workspaceSolved}
            activeStep={activeStep}
            solveProgress={solveProgress}
            showSolvedBanner={showSolvedBanner}
            lastSolveMs={lastSolveMs}
            replayStatus={replayStatus}
            waypointNotice={waypointNotice}
            onGoToSolveStep={() => handleStepChange("workspace")}
            onStopReplay={() => clientRef.current?.controlReplay(false).catch(() => {})}
            onCameraPreset={handleCameraPreset}
            onCaptureSnapshot={handleCaptureSnapshot}
            showShortcuts={showShortcuts}
            onToggleShortcuts={() => setShowShortcuts((v) => !v)}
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
        onExportMap={handleExportMap}
      />
    </div>
  );
}
