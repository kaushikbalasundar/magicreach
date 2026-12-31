"use client";

import React from "react";
import { Cpu, KeyRound, ShieldCheck, X } from "lucide-react";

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
    <div className="fixed inset-0 z-50 flex items-center justify-center bg-black/70 p-4 backdrop-blur-sm">
      <div className="w-full max-w-md rounded-2xl border border-slate-800 bg-[#0b1120] p-5 shadow-2xl">
        <div className="mb-4 flex items-center justify-between">
          <div className="flex items-center gap-2">
            <Cpu className="h-5 w-5 text-sky-400" />
            <h2 className="text-sm font-bold text-white">
              Natural Language AI Settings
            </h2>
          </div>
          <button
            onClick={onClose}
            className="rounded-lg p-1 text-slate-400 hover:bg-slate-800 hover:text-white"
          >
            <X className="h-4 w-4" />
          </button>
        </div>

        <p className="mb-4 text-xs leading-relaxed text-slate-400">
          MagicReach works out of the box using its built-in robotics constraint parser.
          Optionally connect Google Gemini, OpenAI, or Anthropic for richer open-ended
          conversations (or set keys in <code className="text-sky-300">.env.local</code>).
        </p>

        <div className="space-y-3">
          <div>
            <label className="mb-1 block text-xs font-medium text-slate-300">
              AI Provider
            </label>
            <select
              value={settings.provider}
              onChange={(e) =>
                onChange({
                  ...settings,
                  provider: e.target.value as LlmUiSettings["provider"],
                })
              }
              className="w-full rounded-lg border border-slate-700 bg-slate-900 px-3 py-2 text-xs text-slate-100 outline-none focus:border-sky-500"
            >
              <option value="auto">Auto (Server .env key → Built-in Fallback)</option>
              <option value="local">Built-in Robotics NLP Engine (No API Key)</option>
              <option value="gemini">Google Gemini (BYOK)</option>
              <option value="openai">OpenAI (BYOK)</option>
              <option value="anthropic">Anthropic Claude (BYOK)</option>
            </select>
          </div>

          {settings.provider !== "local" && settings.provider !== "auto" && (
            <>
              <div>
                <label className="mb-1 flex items-center gap-1.5 text-xs font-medium text-slate-300">
                  <KeyRound className="h-3.5 w-3.5 text-amber-400" />
                  API Key (stored only in memory / browser session)
                </label>
                <input
                  type="password"
                  placeholder="Paste API key..."
                  value={settings.apiKey}
                  onChange={(e) => onChange({ ...settings, apiKey: e.target.value })}
                  className="w-full rounded-lg border border-slate-700 bg-slate-900 px-3 py-2 text-xs text-slate-100 outline-none focus:border-sky-500"
                />
              </div>

              <div>
                <label className="mb-1 block text-xs font-medium text-slate-300">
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
                  className="w-full rounded-lg border border-slate-700 bg-slate-900 px-3 py-2 text-xs text-slate-100 outline-none focus:border-sky-500"
                />
              </div>
            </>
          )}

          <div className="flex items-start gap-2 rounded-xl border border-emerald-500/20 bg-emerald-500/10 p-3 text-[11px] text-emerald-200">
            <ShieldCheck className="mt-0.5 h-4 w-4 shrink-0 text-emerald-400" />
            <span>
              All kinematics, IK, collision checking, and 3D workspace sampling run 100% locally
              in your browser Web Worker.
            </span>
          </div>
        </div>

        <div className="mt-5 flex justify-end">
          <button
            onClick={onClose}
            className="rounded-lg bg-sky-500 px-4 py-2 text-xs font-semibold text-slate-950 transition hover:bg-sky-400"
          >
            Save &amp; Continue
          </button>
        </div>
      </div>
    </div>
  );
}
