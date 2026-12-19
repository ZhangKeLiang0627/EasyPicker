// Local preferences for the desktop host (persisted in localStorage).

export type ThemePref = "system" | "light" | "dark";
export type ResolvedTheme = "light" | "dark";

export interface Settings {
  theme: ThemePref;
  logMaxLines: number;
  logAutoScroll: boolean;
  logShowTime: boolean;
  chartOpen: boolean;
  chartForce: boolean;
  chartCurrent: boolean;
  chartWindowSec: number;
  showGrid: boolean;
  showGlow: boolean;
  autoReconnect: boolean;
  autoStream: boolean;
  streamHz: number;
  replaySpeed: number;
  exportDir: string;
}

export const SETTINGS_KEY = "easypicker.settings.v1";
const AUTO_KEY = "easypicker.autoReconnect";

export const LOG_LINE_CHOICES = [200, 420, 800, 2000];
export const STREAM_HZ_MIN = 5;
export const STREAM_HZ_MAX = 50;
export const STREAM_HZ_STEP = 5;
export const REPLAY_SPEEDS = [0.5, 1, 2, 4];
export const CHART_WINDOW_CHOICES = [15, 30, 60, 120];

export const DEFAULT_SETTINGS: Settings = {
  theme: "system",
  logMaxLines: 420,
  logAutoScroll: true,
  logShowTime: true,
  chartOpen: true,
  chartForce: true,
  chartCurrent: true,
  chartWindowSec: 60,
  showGrid: true,
  showGlow: true,
  autoReconnect: true,
  autoStream: true,
  streamHz: 20,
  replaySpeed: 1,
  exportDir: "",
};

export const EXPORT_DIR_MAX = 240;

export function normalizeExportDir(raw: string): string {
  const unquoted = raw.trim().replace(/^"(.*)"$/, "$1").replace(/^'(.*)'$/, "$1").trim();
  return unquoted.slice(0, EXPORT_DIR_MAX);
}

export function isValidExportDir(value: string): boolean {
  if (!value) return true;
  return /^(?:[A-Za-z]:[\\/]|\\\\|\/|~($|[\\/]))/.test(value);
}

function clamp(value: number, lo: number, hi: number): number {
  return Math.min(hi, Math.max(lo, value));
}

function validStreamHz(value: unknown): number | null {
  if (typeof value !== "number" || !Number.isFinite(value)) return null;
  const stepped = Math.round(value / STREAM_HZ_STEP) * STREAM_HZ_STEP;
  return clamp(stepped, STREAM_HZ_MIN, STREAM_HZ_MAX);
}

function loadSettings(): Settings {
  const result: Settings = { ...DEFAULT_SETTINGS };
  try {
    const raw = localStorage.getItem(SETTINGS_KEY);
    if (raw) {
      const saved = JSON.parse(raw) as Partial<Record<keyof Settings, unknown>>;
      if (saved.theme === "system" || saved.theme === "light" || saved.theme === "dark") result.theme = saved.theme;
      if (typeof saved.logMaxLines === "number" && LOG_LINE_CHOICES.includes(saved.logMaxLines)) result.logMaxLines = saved.logMaxLines;
      for (const key of ["logAutoScroll", "logShowTime", "chartOpen", "chartForce", "chartCurrent", "showGrid", "showGlow", "autoStream"] as const) {
        if (typeof saved[key] === "boolean") result[key] = saved[key] as boolean;
      }
      if (typeof saved.autoReconnect === "boolean") result.autoReconnect = saved.autoReconnect;
      const hz = validStreamHz(saved.streamHz);
      if (hz !== null) result.streamHz = hz;
      if (typeof saved.replaySpeed === "number" && REPLAY_SPEEDS.includes(saved.replaySpeed)) result.replaySpeed = saved.replaySpeed;
      if (typeof saved.chartWindowSec === "number" && CHART_WINDOW_CHOICES.includes(saved.chartWindowSec)) result.chartWindowSec = saved.chartWindowSec;
      if (typeof saved.exportDir === "string") {
        const dir = normalizeExportDir(saved.exportDir);
        if (isValidExportDir(dir)) result.exportDir = dir;
      }
    } else {
      const legacy = localStorage.getItem(AUTO_KEY);
      if (legacy === "0") result.autoReconnect = false;
    }
  } catch {
    /* ignore corrupt preferences */
  }
  return result;
}

function persist(): void {
  try {
    localStorage.setItem(SETTINGS_KEY, JSON.stringify(settings));
    localStorage.setItem(AUTO_KEY, settings.autoReconnect ? "1" : "0");
  } catch {
    /* ignore quota / privacy mode */
  }
}

export let settings: Settings = loadSettings();

type Listener = (changed: (keyof Settings)[], themeChanged: boolean) => void;
const listeners = new Set<Listener>();

const darkQuery = window.matchMedia("(prefers-color-scheme: dark)");

export function systemTheme(): ResolvedTheme {
  return darkQuery.matches ? "dark" : "light";
}

export function resolveTheme(pref: ThemePref = settings.theme): ResolvedTheme {
  return pref === "system" ? systemTheme() : pref;
}

export function applyTheme(): ResolvedTheme {
  const resolved = resolveTheme();
  const root = document.documentElement;
  root.dataset.theme = resolved;
  root.style.colorScheme = resolved;
  return resolved;
}

export function onSettingsChange(listener: Listener): void {
  listeners.add(listener);
}

export function initSettings(): void {
  applyTheme();
  darkQuery.addEventListener("change", () => {
    if (settings.theme !== "system") return;
    const before = document.documentElement.dataset.theme;
    const resolved = applyTheme();
    if (resolved !== before) {
      for (const listener of listeners) listener([], true);
    }
  });
}

export function updateSettings(patch: Partial<Settings>): void {
  const before = document.documentElement.dataset.theme;
  Object.assign(settings, patch);
  persist();
  const resolved = applyTheme();
  const changed = Object.keys(patch) as (keyof Settings)[];
  const themeChanged = resolved !== before;
  for (const listener of listeners) listener(changed, themeChanged);
}

export function resetSettings(): void {
  settings = { ...DEFAULT_SETTINGS };
  persist();
  const before = document.documentElement.dataset.theme;
  const resolved = applyTheme();
  const changed = Object.keys(DEFAULT_SETTINGS) as (keyof Settings)[];
  for (const listener of listeners) listener(changed, resolved !== before);
}
