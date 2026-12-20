// Local preferences for the desktop host (persisted in localStorage).

import type { LanguagePref } from "./i18n";

export type ThemePref = "system" | "light" | "dark";
export type ResolvedTheme = "light" | "dark";

export type SkinPart = "gripL" | "gripR" | "body" | "gear" | "ring";
export type SkinColors = Record<SkinPart, string>;

export interface SkinPreset {
  id: string;
  colors: SkinColors;
}

export const SKIN_PART_ORDER: SkinPart[] = ["gripL", "gripR", "body", "gear", "ring"];

export const DEFAULT_SKIN_COLORS: SkinColors = {
  gripL: "#FA8524",
  gripR: "#FA8524",
  body: "#4C525C",
  gear: "#CC9E3D",
  ring: "#4A5260",
};

export const SKIN_PRESETS: SkinPreset[] = [
  { id: "factory", colors: { gripL: "#FA8524", gripR: "#FA8524", body: "#4C525C", gear: "#CC9E3D", ring: "#4A5260" } },
  { id: "glacier", colors: { gripL: "#A9DCFF", gripR: "#A9DCFF", body: "#8FA6BC", gear: "#D7E8F7", ring: "#5C7A93" } },
  { id: "aurora", colors: { gripL: "#2EE6C8", gripR: "#2EE6C8", body: "#22454F", gear: "#8DF5E4", ring: "#1F5E66" } },
  { id: "obsidian", colors: { gripL: "#F6B23C", gripR: "#F6B23C", body: "#23262E", gear: "#FFD166", ring: "#3B2E1E" } },
  { id: "cyber", colors: { gripL: "#B487FF", gripR: "#B487FF", body: "#2C2542", gear: "#FF7AD9", ring: "#4B3C78" } },
  { id: "coral", colors: { gripL: "#FF7E8A", gripR: "#FF7E8A", body: "#4A3B44", gear: "#FFC27A", ring: "#6E4A52" } },
];

export const SKIN_SWATCHES = [
  "#FA8524", "#F6B23C", "#FFD166", "#FF7E8A", "#FF5C5E", "#FF7AD9", "#B487FF", "#6C8CFF",
  "#4DB7FF", "#2EE6C8", "#00C2A8", "#7FE36B", "#F2F3F5", "#B8BDC7", "#6B7684", "#2B323D",
];

export function cloneSkinColors(colors: SkinColors): SkinColors {
  return { gripL: colors.gripL, gripR: colors.gripR, body: colors.body, gear: colors.gear, ring: colors.ring };
}

export function normalizeHexColor(raw: unknown): string | null {
  if (typeof raw !== "string") return null;
  const trimmed = raw.trim();
  const candidate = trimmed.startsWith("#") ? trimmed : `#${trimmed}`;
  return /^#[0-9a-fA-F]{6}$/.test(candidate) ? candidate.toUpperCase() : null;
}

function loadSkinColors(raw: unknown): SkinColors {
  const colors = cloneSkinColors(DEFAULT_SKIN_COLORS);
  if (!raw || typeof raw !== "object") return colors;
  const record = raw as Partial<Record<SkinPart, unknown>>;
  for (const part of SKIN_PART_ORDER) {
    const hex = normalizeHexColor(record[part]);
    if (hex) colors[part] = hex;
  }
  return colors;
}

export interface Settings {
  theme: ThemePref;
  language: LanguagePref;
  skinColors: SkinColors;
  skinGripLinked: boolean;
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
  language: "system",
  skinColors: cloneSkinColors(DEFAULT_SKIN_COLORS),
  skinGripLinked: true,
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
  const result: Settings = { ...DEFAULT_SETTINGS, skinColors: cloneSkinColors(DEFAULT_SKIN_COLORS) };
  try {
    const raw = localStorage.getItem(SETTINGS_KEY);
    if (raw) {
      const saved = JSON.parse(raw) as Partial<Record<keyof Settings, unknown>>;
      if (saved.theme === "system" || saved.theme === "light" || saved.theme === "dark") result.theme = saved.theme;
      if (saved.language === "system" || saved.language === "zh" || saved.language === "en") result.language = saved.language;
      result.skinColors = loadSkinColors(saved.skinColors);
      if (typeof saved.skinGripLinked === "boolean") result.skinGripLinked = saved.skinGripLinked;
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
  settings = { ...DEFAULT_SETTINGS, skinColors: cloneSkinColors(DEFAULT_SKIN_COLORS) };
  persist();
  const before = document.documentElement.dataset.theme;
  const resolved = applyTheme();
  const changed = Object.keys(DEFAULT_SETTINGS) as (keyof Settings)[];
  for (const listener of listeners) listener(changed, resolved !== before);
}
