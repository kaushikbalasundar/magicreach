import type { TaskConstraintSpec } from "../kinematics/types";

export interface ClarifyingOption {
  label: string;
  answerText: string;
  badge?: string;
}

export interface ClarifyingQuestion {
  id: string;
  field: "payload" | "approach" | "obstacles" | "dimensions" | "dexterity" | "mounting";
  question: string;
  options: ClarifyingOption[];
}

export interface AssistantChatMessage {
  id: string;
  role: "user" | "assistant";
  content: string;
  parsedSignals?: string[];
  clarifyingQuestions?: ClarifyingQuestion[];
  mode?: "llm" | "deterministic";
  provider?: string;
  timestamp: number;
}

export interface AssistantApiRequest {
  message: string;
  history: Array<{ role: "user" | "assistant"; content: string }>;
  currentTask: TaskConstraintSpec;
  robotSummary: {
    id: string;
    name: string;
    category: string;
    dof: number;
    maxReachM: number;
    payloadKg: number;
  };
  llmConfig?: {
    provider: "auto" | "gemini" | "openai" | "anthropic" | "local";
    apiKey?: string;
    model?: string;
  };
}

export interface AssistantApiResponse {
  reply: string;
  updatedTask: TaskConstraintSpec;
  parsedSignals: string[];
  clarifyingQuestions: ClarifyingQuestion[];
  shouldEnvisionConfigs: boolean;
  mode: "llm" | "deterministic";
  provider: string;
}
