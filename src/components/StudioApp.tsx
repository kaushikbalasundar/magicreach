"use client";

import React, { useCallback, useEffect, useMemo, useRef, useState } from "react";
import {
  analyzeWorkspace,
  DEFAULT_MOUNT,
  DEFAULT_TASK,
  envisionConfigurations,
  parseUrdf,
  parseUrdfFromZip,
  solveInverseKinematics,
  type ConfigCandidate,
  type IKSolution,
  type MountConfig,
  type RobotModel,
  type TaskConstraintSpec,
  type Vec3,
  type WorkspaceAnalysisResult,
} from "@/lib/kinematics";
import { getRobotCatalog } from "@/lib/robots/catalog";
import type {
  AssistantApiResponse,
  AssistantChatMessage,
} from "@/lib/assistant/types";
import type { WorkerRequest, WorkerResponse } from "@/workers/kinematics.worker";
import { HeaderBar } from "./HeaderBar";
import { LeftSidebar, type SidebarTab } from "./LeftSidebar";
import { Viewport3D, type SliceAxis, type VizMode } from "./Viewport3D";
import { ViewportOverlay } from "./ViewportOverlay";
import { ReportDrawer } from "./ReportDrawer";
import { SettingsModal, type LlmUiSettings } from "./SettingsModal";

const INITIAL_WELCOME: AssistantChatMessage = {
  id: "welcome",
  role: "assistant",
  content:
    "Describe your robotic manipulation task in plain English — reach area, payload, approach direction, or surrounding obstacles. I'll ask clarifying questions, map the 3D useful workspace, and envision optimal mounts and arm alternatives.",
  timestamp: 0,
};

export function StudioApp() {
  const catalog = useMemo(() => getRobotCatalog(), []);
  const [robots, setRobots] = useState<RobotModel[]>(catalog);
  const [activeRobotId, setActiveRobotId] = useState<string>("ur5e");
  const activeRobot = useMemo(
    () => robots.find((r) => r.id === activeRobotId) || robots[0],
    [robots, activeRobotId]
  );

  const [mount, setMount] = useState<MountConfig>(DEFAULT_MOUNT);
  const [task, setTask] = useState<TaskConstraintSpec>(DEFAULT_TASK);
  const [jointAngles, setJointAngles] = useState<number[]>(() => [...catalog[0].homeAngles]);

  const [activeTab, setActiveTab] = useState<SidebarTab>("assistant");
  const [analysis, setAnalysis] = useState<WorkspaceAnalysisResult | null>(null);
  const [isComputing, setIsComputing] = useState<boolean>(false);

  const [candidates, setCandidates] = useState<ConfigCandidate[]>([]);
  const [isEnvisioning, setIsEnvisioning] = useState<boolean>(false);
  const [ghostCandidate, setGhostCandidate] = useState<ConfigCandidate | null>(null);

  const [vizMode, setVizMode] = useState<VizMode>("useful");
  const [sliceAxis, setSliceAxis] = useState<SliceAxis>("none");
  const [slicePosition, setSlicePosition] = useState<number>(0.15);
  const [showEllipsoid, setShowEllipsoid] = useState<boolean>(true);
  const [showObstacles, setShowObstacles] = useState<boolean>(true);
  const [clickToIkEnabled, setClickToIkEnabled] = useState<boolean>(true);
  const [ikTarget, setIkTarget] = useState<Vec3 | null>(null);
  const [lastIk, setLastIk] = useState<IKSolution | null>(null);

  const [reportOpen, setReportOpen] = useState<boolean>(false);
  const [settingsOpen, setSettingsOpen] = useState<boolean>(false);
  const [uploadError, setUploadError] = useState<string | null>(null);

  const [messages, setMessages] = useState<AssistantChatMessage[]>([INITIAL_WELCOME]);
  const [isAssistantThinking, setIsAssistantThinking] = useState<boolean>(false);
  const [llmSettings, setLlmSettings] = useState<LlmUiSettings>({
    provider: "auto",
    apiKey: "",
    model: "",
  });
  const [activeProviderLabel, setActiveProviderLabel] = useState<string>("Built-in AI");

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

  // Strip meshBuffers before posting to Web Worker (meshes are only needed for Three.js visuals)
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

    const timer = setTimeout(() => {
      if (workerRef.current) {
        const payload: WorkerRequest = {
          type: "analyze",
          requestId: reqId,
          robot: stripMeshes(activeRobot),
          mount,
          task,
          sampleCount: 2400,
        };
        workerRef.current.postMessage(payload);
      } else {
        const res = analyzeWorkspace(activeRobot, mount, task, { sampleCount: 2000 });
        setAnalysis(res);
        setIsComputing(false);
      }
    }, 80);

    return () => clearTimeout(timer);
  }, [activeRobot, mount, task, stripMeshes]);

  // Run Configuration Envisioner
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

  // Automatically trigger Envision once initial analysis arrives or when task changes
  useEffect(() => {
    if (!analysis) return;
    const t = setTimeout(() => {
      runEnvision(analysis.metrics.targetCoveragePct);
    }, 180);
    return () => clearTimeout(t);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [analysis?.robotId, analysis?.task.summary, analysis?.task.payloadKg, analysis?.task.approach.mode, analysis?.task.approach.maxTiltDeg, analysis?.task.obstacles.length, analysis?.task.targetZone.center[0], analysis?.task.targetZone.size[0]]);

  // Select Robot (reset mount cleanly to standard tabletop so previous arm's bespoke TCP/pedestal doesn't carry over)
  const handleSelectRobot = useCallback((r: RobotModel) => {
    setActiveRobotId(r.id);
    setMount(DEFAULT_MOUNT);
    setJointAngles([...r.homeAngles]);
    setIkTarget(null);
    setLastIk(null);
    setGhostCandidate(null);
  }, []);

  // Upload custom .urdf or .zip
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
      // Ensure unique ID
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

  // Click-to-IK in 3D Viewport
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
      setJointAngles(sol.jointAngles);
      setLastIk(sol);
    },
    [activeRobot, mount, task, jointAngles]
  );

  // Send NL message to AI Assistant API route
  const handleSendMessage = useCallback(
    async (text: string) => {
      const userMsg: AssistantChatMessage = {
        id: `u-${Date.now()}`,
        role: "user",
        content: text,
        timestamp: Date.now(),
      };
      setMessages((prev) => [...prev, userMsg]);
      setIsAssistantThinking(true);

      try {
        const res = await fetch("/api/assistant", {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify({
            message: text,
            history: messages.slice(-6).map((m) => ({ role: m.role, content: m.content })),
            currentTask: task,
            robotSummary: {
              id: activeRobot.id,
              name: activeRobot.name,
              category: activeRobot.category,
              dof: activeRobot.dof,
              maxReachM: activeRobot.maxReachM,
              payloadKg: activeRobot.payloadKg,
            },
            llmConfig: {
              provider: llmSettings.provider,
              apiKey: llmSettings.apiKey || undefined,
              model: llmSettings.model || undefined,
            },
          }),
        });

        if (!res.ok) throw new Error(`Assistant HTTP ${res.status}`);
        const data = (await res.json()) as AssistantApiResponse;

        setTask(data.updatedTask);
        setActiveProviderLabel(data.mode === "llm" ? data.provider : "Built-in AI");
        const aiMsg: AssistantChatMessage = {
          id: `a-${Date.now()}`,
          role: "assistant",
          content: data.reply,
          parsedSignals: data.parsedSignals,
          clarifyingQuestions: data.clarifyingQuestions,
          mode: data.mode,
          provider: data.provider,
          timestamp: Date.now(),
        };
        setMessages((prev) => [...prev, aiMsg]);
      } catch (err) {
        setMessages((prev) => [
          ...prev,
          {
            id: `err-${Date.now()}`,
            role: "assistant",
            content: `Could not reach assistant endpoint (${err instanceof Error ? err.message : "error"}). You can also adjust constraints directly in the drawer below.`,
            timestamp: Date.now(),
          },
        ]);
      } finally {
        setIsAssistantThinking(false);
      }
    },
    [messages, task, activeRobot, llmSettings]
  );

  // Apply an Envisioned Configuration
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

  // Download active robot's URDF XML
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
    <div className="flex h-screen w-screen flex-col overflow-hidden bg-[#070b14]">
      <HeaderBar
        robot={activeRobot}
        analysis={analysis}
        bestCandidate={bestCandidate}
        onOpenReport={() => setReportOpen(true)}
        onOpenEnvision={() => setActiveTab("envision")}
        onOpenSettings={() => setSettingsOpen(true)}
        onDownloadUrdf={handleDownloadUrdf}
        llmLabel={activeProviderLabel}
      />

      <div className="flex min-h-0 flex-1 overflow-hidden">
        <LeftSidebar
          activeTab={activeTab}
          onTabChange={setActiveTab}
          robots={robots}
          activeRobot={activeRobot}
          onSelectRobot={handleSelectRobot}
          onUploadFile={handleUploadFile}
          uploadError={uploadError}
          mount={mount}
          onMountChange={setMount}
          task={task}
          onTaskChange={setTask}
          messages={messages}
          onSendMessage={handleSendMessage}
          isAssistantThinking={isAssistantThinking}
          candidates={candidates}
          isEnvisioning={isEnvisioning}
          ghostCandidateId={ghostCandidate?.id ?? null}
          onHoverGhost={setGhostCandidate}
          onApplyCandidate={handleApplyCandidate}
          onRunEnvision={() => runEnvision()}
        />

        <main className="relative min-w-0 flex-1 bg-[#070b14]">
          <Viewport3D
            robot={activeRobot}
            mount={mount}
            jointAngles={jointAngles}
            task={task}
            analysis={analysis}
            ghostCandidate={ghostCandidate}
            ghostRobot={ghostRobot}
            vizMode={vizMode}
            sliceAxis={sliceAxis}
            slicePosition={slicePosition}
            sliceThickness={0.14}
            showEllipsoid={showEllipsoid}
            showObstacles={showObstacles}
            clickToIkEnabled={clickToIkEnabled}
            ikTarget={ikTarget}
            onSelectIkTarget={handleSelectIkTarget}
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
            lastIk={lastIk}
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

      <SettingsModal
        open={settingsOpen}
        settings={llmSettings}
        onChange={setLlmSettings}
        onClose={() => setSettingsOpen(false)}
      />
    </div>
  );
}
