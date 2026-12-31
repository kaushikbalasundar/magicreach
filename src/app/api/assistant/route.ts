import { NextResponse } from "next/server";
import { runTaskAssistant } from "@/lib/assistant/llm-client";
import type { AssistantApiRequest } from "@/lib/assistant/types";

export async function POST(request: Request) {
  try {
    const body = (await request.json()) as AssistantApiRequest;
    if (!body?.message || !body?.currentTask || !body?.robotSummary) {
      return NextResponse.json(
        { error: "Missing required fields: message, currentTask, robotSummary" },
        { status: 400 }
      );
    }
    const result = await runTaskAssistant(body);
    return NextResponse.json(result);
  } catch (err) {
    return NextResponse.json(
      { error: err instanceof Error ? err.message : "Assistant request failed" },
      { status: 500 }
    );
  }
}
