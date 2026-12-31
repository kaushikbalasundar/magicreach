"use client";

import React from "react";
import { X } from "lucide-react";

export interface LlmUiSettings {
  provider: "auto" | "gemini" | "openai" | "anthropic" | "local";
  apiKey: string;
  model: string;
}

interface SettingsModalProps {
  open: boolean;
  settings: LlmUiSettings;
  onChange: (next: LlmUiSettings) => void;
  onClose: () => void;
}

export function SettingsModal({
  open,
  settings,
  onChange,
  onClose,
}: SettingsModalProps) {
  if (!open) return null;

  return (
    <div className="fixed inset-0 z-50 flex items-center justify-center bg-black/65 p-4">
      <div className="w-full max-w-md rounded border border-[#2d323e] bg-[#13151a] p-4 text-xs">
        <div className="mb-3 flex items-center justify-between border-b border-[#252830] pb-2.5">
          <h2 className="text-sm font-semibold text-zinc-100">
            Constraint Parser Settings
          </h2>
          <button
            onClick={onClose}
            className="rounded p-1 text-zinc-400 hover:bg-[#222630] hover:text-white"
          >
            <X className="h-4 w-4" />
          </button>
        </div>

        <p className="mb-3 text-[11px] leading-relaxed text-zinc-400">
          Kinematics, IK, collision checking, and workspace sampling always run locally in your
          browser Web Worker. Optionally configure an LLM key for open-ended natural-language
          task descriptions (or set keys in <code className="text-zinc-200">.env.local</code>).
        </p>

        <div className="space-y-3">
          <div>
            <label className="mb-1 block text-[11px] font-medium text-zinc-300">
              Parser Backend
            </label>
            <select
              value={settings.provider}
              onChange={(e) =>
                onChange({
                  ...settings,
                  provider: e.target.value as LlmUiSettings["provider"],
                })
              }
              className="w-full rounded border border-[#2d323e] bg-[#0e1014] px-2.5 py-1.5 text-xs text-zinc-100 outline-none focus:border-blue-500"
            >
              <option value="auto">Auto (.env key → Built-in parser)</option>
              <option value="local">Built-in Robotics Parser (Offline)</option>
              <option value="gemini">Google Gemini (Session key)</option>
              <option value="openai">OpenAI (Session key)</option>
              <option value="anthropic">Anthropic Claude (Session key)</option>
            </select>
          </div>

          {settings.provider !== "local" && settings.provider !== "auto" && (
            <>
              <div>
                <label className="mb-1 block text-[11px] font-medium text-zinc-300">
                  API Key (session memory only)
                </label>
                <input
                  type="password"
                  placeholder="Paste API key..."
                  value={settings.apiKey}
                  onChange={(e) => onChange({ ...settings, apiKey: e.target.value })}
                  className="w-full rounded border border-[#2d323e] bg-[#0e1014] px-2.5 py-1.5 text-xs text-zinc-100 outline-none focus:border-blue-500"
                />
              </div>

              <div>
                <label className="mb-1 block text-[11px] font-medium text-zinc-300">
                  Model Override (optional)
                </label>
                <input
                  type="text"
                  placeholder={
                    settings.provider === "gemini"
                      ? "gemini-2.5-flash"
                      : settings.provider === "openai"
                      ? "gpt-4o-mini"
                      : "claude-3-5-haiku-latest"
                  }
                  value={settings.model}
                  onChange={(e) => onChange({ ...settings, model: e.target.value })}
                  className="w-full rounded border border-[#2d323e] bg-[#0e1014] px-2.5 py-1.5 text-xs text-zinc-100 outline-none focus:border-blue-500"
                />
              </div>
            </>
          )}
        </div>

        <div className="mt-4 flex justify-end border-t border-[#252830] pt-3">
          <button
            onClick={onClose}
            className="rounded bg-blue-600 px-3.5 py-1.5 text-xs font-medium text-white transition hover:bg-blue-500"
          >
            Done
          </button>
        </div>
      </div>
    </div>
  );
}
