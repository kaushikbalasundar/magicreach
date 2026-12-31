import {
  analyzeWorkspace,
  envisionConfigurations,
  type ConfigCandidate,
  type MountConfig,
  type RobotModel,
  type TaskConstraintSpec,
  type WorkspaceAnalysisResult,
} from "../lib/kinematics";

export type WorkerRequest =
  | {
      type: "analyze";
      requestId: number;
      robot: RobotModel;
      mount: MountConfig;
      task: TaskConstraintSpec;
      sampleCount?: number;
    }
  | {
      type: "envision";
      requestId: number;
      robot: RobotModel;
      currentMount: MountConfig;
      baselineCoveragePct: number;
      task: TaskConstraintSpec;
      libraryArms: RobotModel[];
    };

export type WorkerResponse =
  | {
      type: "analyze-result";
      requestId: number;
      result: WorkspaceAnalysisResult;
    }
  | {
      type: "envision-result";
      requestId: number;
      candidates: ConfigCandidate[];
    }
  | {
      type: "error";
      requestId: number;
      message: string;
    };

self.onmessage = (event: MessageEvent<WorkerRequest>) => {
  const msg = event.data;
  try {
    if (msg.type === "analyze") {
      const result = analyzeWorkspace(msg.robot, msg.mount, msg.task, {
        sampleCount: msg.sampleCount ?? 2400,
        targetGridDims: [4, 4, 3],
      });
      const res: WorkerResponse = {
        type: "analyze-result",
        requestId: msg.requestId,
        result,
      };
      self.postMessage(res);
    } else if (msg.type === "envision") {
      const candidates = envisionConfigurations(msg.robot, msg.task, {
        currentMount: msg.currentMount,
        baselineCoveragePct: msg.baselineCoveragePct,
        libraryArms: msg.libraryArms,
        includeArmComparison: true,
      });
      const res: WorkerResponse = {
        type: "envision-result",
        requestId: msg.requestId,
        candidates,
      };
      self.postMessage(res);
    }
  } catch (err) {
    const res: WorkerResponse = {
      type: "error",
      requestId: msg.requestId,
      message: err instanceof Error ? err.message : String(err),
    };
    self.postMessage(res);
  }
};
