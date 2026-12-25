// Settings dialog: local preferences (theme, workspace, curves, connection) plus the
// gripper parameter page backed by DeviceStore.

import {
  CHART_WINDOW_CHOICES,
  DEFAULT_SKIN_COLORS,
  LOG_LINE_CHOICES,
  REPLAY_SPEEDS,
  SKIN_PART_ORDER,
  SKIN_PRESETS,
  SKIN_SWATCHES,
  STREAM_HZ_MAX,
  STREAM_HZ_MIN,
  STREAM_HZ_STEP,
  isValidExportDir,
  normalizeExportDir,
  normalizeHexColor,
  onSettingsChange,
  resetSettings,
  resolveTheme,
  settings,
  updateSettings,
  type Settings,
  type SkinPart,
} from "./settings";
import { t, type LanguagePref, type MessageKey } from "./i18n";
import {
  DEVICE_GROUPS,
  PARAM_SPECS,
  formatParam,
  specOf,
  type DeviceGroup,
  type DeviceStore,
  type ParamKey,
  type ParamSpec,
} from "./device-config";
import { isMac } from "./platform";

export interface LayoutBridge {
  get(): { panelW: number; logH: number };
  bounds(): { panelMin: number; panelMax: number; logMin: number; logMax: number };
  setPanelW(value: number): void;
  setLogH(value: number): void;
  reset(): void;
}

export interface ExportResult {
  ok: boolean;
  message: string;
}

export interface SettingsPanelDeps {
  layout: LayoutBridge;
  device: DeviceStore;
  lastDeviceLabel(): string;
  forgetLastDevice(): void;
  exportLog(): Promise<ExportResult>;
  exportCurveCsv(): Promise<ExportResult>;
  canPickExportDir: boolean;
  pickExportDir(current: string): Promise<string | null>;
  showTwinPreview(active: boolean): void;
  toast(message: string): void;
  focusUnlock(): void;
  confirm(title: string, text: string, onOk: () => void): void;
}

const TAB_TITLE_KEYS: Record<string, MessageKey> = {
  appearance: "settings.tab.appearance",
  workspace: "settings.tab.workspace",
  curves: "settings.tab.curves",
  connection: "settings.tab.connection",
  device: "settings.tab.device",
  language: "settings.tab.language",
  about: "settings.tab.about",
};

const GROUP_TITLE_KEYS: Record<DeviceGroup, MessageKey> = {
  motion: "device.group.motion",
  torque: "device.group.torque",
  led: "device.group.led",
  comm: "device.group.comm",
};

const DEFAULT_RECORDINGS_LABEL = "Documents\\EasyPicker\\recordings";

function effectiveSaveDir(): string {
  return settings.exportDir || `%USERPROFILE%\\${DEFAULT_RECORDINGS_LABEL}`;
}

function byId<T extends HTMLElement>(id: string): T {
  const node = document.getElementById(id);
  if (!node) throw new Error(`missing element #${id}`);
  return node as T;
}

function clamp(value: number, lo: number, hi: number): number {
  return Math.min(hi, Math.max(lo, value));
}

function svgStepIcon(dir: 1 | -1): string {
  return dir === 1
    ? '<svg viewBox="0 0 8 5"><path d="M0.6 4.2 4 0.8l3.4 3.4" /></svg>'
    : '<svg viewBox="0 0 8 5"><path d="M0.6 0.8 4 4.2l3.4-3.4" /></svg>';
}

export interface SettingsPanel {
  open(tab?: string): void;
  openSkinPart(part: SkinPart): void;
  onDeviceUpdate(): void;
  onLayoutChange(): void;
  refreshLanguage(): void;
  syncSettingsUI(): void;
  handleTick(): void;
}

export function initSettingsPanel(deps: SettingsPanelDeps): SettingsPanel {
  const dialog = byId<HTMLDialogElement>("dlg-settings");
  const title = byId<HTMLHeadingElement>("set-title");
  const footerStatus = byId<HTMLSpanElement>("set-status");
  const tabs = [...document.querySelectorAll<HTMLButtonElement>(".set-tab")];
  const pages = [...document.querySelectorAll<HTMLDivElement>(".set-page")];

  const SWITCHES: [string, keyof Settings][] = [
    ["set-log-scroll", "logAutoScroll"],
    ["set-log-time", "logShowTime"],
    ["set-chart-open", "chartOpen"],
    ["set-chart-force", "chartForce"],
    ["set-chart-current", "chartCurrent"],
    ["set-show-grid", "showGrid"],
    ["set-show-glow", "showGlow"],
    ["set-auto-reconnect", "autoReconnect"],
    ["set-auto-stream", "autoStream"],
  ];

  let activeTab = "appearance";
  let statusTimer = 0;

  function flashStatus(text: string, kind: "" | "ok" | "warn" | "err" = "", ms = 2600): void {
    footerStatus.textContent = text;
    footerStatus.className = `set-status ${kind}`;
    if (statusTimer) clearTimeout(statusTimer);
    if (ms > 0) {
      statusTimer = window.setTimeout(() => {
        footerStatus.textContent = "";
        footerStatus.className = "set-status";
      }, ms);
    }
  }

  // ---------------------------------------------------------------- tabs

  function activateTab(tab: string): void {
    activeTab = tab;
    for (const btn of tabs) {
      const active = btn.dataset.tab === tab;
      btn.classList.toggle("active", active);
      btn.setAttribute("aria-selected", String(active));
      btn.tabIndex = active ? 0 : -1;
    }
    for (const page of pages) page.classList.toggle("active", page.dataset.page === tab);
    const previewOn = dialog.open && tab === "appearance";
    dialog.classList.toggle("preview-tab", previewOn);
    deps.showTwinPreview(previewOn);
    if (tab !== "appearance") closeSkinPopover();
    const titleKey = TAB_TITLE_KEYS[tab];
    title.textContent = titleKey ? t(titleKey) : "";
    if (tab === "workspace") syncLayoutUI();
    if (tab === "device") {
      if (deps.device.canRead() && deps.device.calibration === null && deps.device.config.force === undefined) {
        deps.device.read();
      }
      renderDevice();
    }
    if (tab === "about") renderAbout();
    byId<HTMLDivElement>("set-body").scrollTop = 0;
  }

  for (const btn of tabs) {
    btn.addEventListener("click", () => activateTab(btn.dataset.tab ?? "appearance"));
  }
  const nav = document.querySelector<HTMLElement>(".set-nav");
  nav?.addEventListener("keydown", (event) => {
    if (event.key !== "ArrowDown" && event.key !== "ArrowUp" && event.key !== "Home" && event.key !== "End") return;
    event.preventDefault();
    const index = tabs.findIndex((btn) => btn.dataset.tab === activeTab);
    let next = index;
    if (event.key === "ArrowDown") next = (index + 1) % tabs.length;
    else if (event.key === "ArrowUp") next = (index - 1 + tabs.length) % tabs.length;
    else if (event.key === "Home") next = 0;
    else next = tabs.length - 1;
    const target = tabs[next]!;
    activateTab(target.dataset.tab ?? "appearance");
    target.focus();
  });
  for (const btn of tabs) {
    btn.tabIndex = btn.classList.contains("active") ? 0 : -1;
  }

  // ---------------------------------------------------------------- theme

  const themeCards = [...document.querySelectorAll<HTMLButtonElement>("#theme-grid .theme-card")];
  const themeHint = byId<HTMLDivElement>("theme-hint");

  function syncThemeUI(): void {
    for (const card of themeCards) {
      const active = card.dataset.theme === settings.theme;
      card.classList.toggle("active", active);
      card.setAttribute("aria-checked", String(active));
    }
    const resolved = resolveTheme();
    const modeLabel = t(resolved === "dark" ? "theme.dark" : "theme.light");
    if (settings.theme === "system") {
      themeHint.textContent = t("settings.appearance.themeHintSystem", { mode: modeLabel });
    } else {
      themeHint.textContent = t("settings.appearance.themeHintFixed", { mode: modeLabel });
    }
  }

  for (const card of themeCards) {
    card.addEventListener("click", () => {
      const theme = card.dataset.theme;
      if (theme === "system" || theme === "light" || theme === "dark") updateSettings({ theme });
    });
  }

  const languageSeg = byId<HTMLDivElement>("set-language");
  const languageChoices: { pref: LanguagePref; key: MessageKey; btn: HTMLButtonElement }[] = [];

  function syncLanguageUI(): void {
    for (const item of languageChoices) {
      item.btn.textContent = t(item.key);
      const active = settings.language === item.pref;
      item.btn.classList.toggle("active", active);
      item.btn.setAttribute("aria-checked", String(active));
    }
  }

  for (const [pref, key] of [
    ["system", "settings.language.system"],
    ["zh", "settings.language.zh"],
    ["en", "settings.language.en"],
  ] as const) {
    const btn = document.createElement("button");
    btn.type = "button";
    btn.dataset.value = pref;
    btn.setAttribute("role", "radio");
    btn.addEventListener("click", () => updateSettings({ language: pref }));
    languageSeg.appendChild(btn);
    languageChoices.push({ pref, key, btn });
  }

  // ---------------------------------------------------------------- 3D skin colors

  const SKIN_PART_META: Record<SkinPart, { nameKey: MessageKey; subKey: MessageKey; badgeKey?: MessageKey }> = {
    gripL: { nameKey: "skin.part.gripL.name", subKey: "skin.part.gripL.sub" },
    gripR: { nameKey: "skin.part.gripR.name", subKey: "skin.part.gripR.sub" },
    body: { nameKey: "skin.part.body.name", subKey: "skin.part.body.sub" },
    gear: { nameKey: "skin.part.gear.name", subKey: "skin.part.gear.sub" },
    ring: { nameKey: "skin.part.ring.name", subKey: "skin.part.ring.sub", badgeKey: "skin.part.ring.badge" },
  };

  const skinPresetsEl = byId<HTMLDivElement>("skin-presets");
  const skinPartsEl = byId<HTMLDivElement>("skin-parts");
  const skinLinkInput = byId<HTMLInputElement>("skin-grip-linked");
  const skinPop = byId<HTMLDivElement>("skin-pop");
  const skinNative = byId<HTMLInputElement>("skin-native-color");
  const setBodyEl = byId<HTMLDivElement>("set-body");
  const skinRowByPart = new Map<SkinPart, HTMLDivElement>();
  let skinPopPart: SkinPart | null = null;

  function sameHex(a: string, b: string): boolean {
    return a.toUpperCase() === b.toUpperCase();
  }

  function activeSkinPreset(): string | null {
    for (const preset of SKIN_PRESETS) {
      if (SKIN_PART_ORDER.every((part) => sameHex(preset.colors[part], settings.skinColors[part]))) return preset.id;
    }
    return null;
  }

  function skinSwatchOf(part: SkinPart): HTMLButtonElement | null {
    return skinRowByPart.get(part)?.querySelector<HTMLButtonElement>(".skin-swatch") ?? null;
  }

  function updateSkinPopSelection(): void {
    if (!skinPopPart) return;
    const current = settings.skinColors[skinPopPart];
    for (const btn of skinPop.querySelectorAll<HTMLButtonElement>(".skin-pop-swatch")) {
      btn.classList.toggle("selected", sameHex(btn.dataset.color ?? "", current));
    }
    const hexEl = skinPop.querySelector<HTMLSpanElement>(".skin-pop-hex");
    if (hexEl) hexEl.textContent = current;
  }

  function positionSkinPop(anchor: HTMLButtonElement): void {
    const rect = anchor.getBoundingClientRect();
    const popRect = skinPop.getBoundingClientRect();
    const left = Math.max(8, Math.min(rect.left, window.innerWidth - popRect.width - 8));
    let top = rect.bottom + 8;
    if (top + popRect.height > window.innerHeight - 8) top = Math.max(8, rect.top - popRect.height - 8);
    skinPop.style.left = `${Math.round(left)}px`;
    skinPop.style.top = `${Math.round(top)}px`;
  }

  function closeSkinPopover(): void {
    if (!skinPopPart) return;
    skinPopPart = null;
    skinPop.classList.add("hidden");
    for (const el of skinPartsEl.querySelectorAll(".skin-swatch.skin-pop-open")) el.classList.remove("skin-pop-open");
  }

  function openSkinPopover(part: SkinPart): void {
    const anchor = skinSwatchOf(part);
    if (!anchor) return;
    skinPopPart = part;
    skinPop.innerHTML = "";
    skinPop.classList.remove("hidden");
    for (const color of SKIN_SWATCHES) {
      const btn = document.createElement("button");
      btn.type = "button";
      btn.className = "skin-pop-swatch";
      btn.style.background = color;
      btn.title = color;
      btn.dataset.color = color;
      btn.setAttribute("aria-label", t("skin.pickColorAria", { color }));
      btn.addEventListener("click", () => changeSkinPart(part, color));
      skinPop.appendChild(btn);
    }
    const foot = document.createElement("div");
    foot.className = "skin-pop-foot";
    const hexEl = document.createElement("span");
    hexEl.className = "skin-pop-hex mono";
    const customBtn = document.createElement("button");
    customBtn.type = "button";
    customBtn.className = "skin-pop-custom";
    customBtn.textContent = t("skin.custom");
    customBtn.addEventListener("click", () => {
      skinNative.value = settings.skinColors[part].toLowerCase();
      const rect = customBtn.getBoundingClientRect();
      skinNative.style.left = `${Math.round(rect.right + 8)}px`;
      skinNative.style.top = `${Math.round(rect.bottom - 1)}px`;
      skinNative.click();
    });
    foot.append(hexEl, customBtn);
    skinPop.appendChild(foot);
    for (const el of skinPartsEl.querySelectorAll(".skin-swatch.skin-pop-open")) el.classList.remove("skin-pop-open");
    anchor.classList.add("skin-pop-open");
    updateSkinPopSelection();
    positionSkinPop(anchor);
  }

  function changeSkinPart(part: SkinPart, raw: string): void {
    const hex = normalizeHexColor(raw);
    if (!hex) return;
    const next = { ...settings.skinColors };
    if (settings.skinGripLinked && (part === "gripL" || part === "gripR")) {
      next.gripL = hex;
      next.gripR = hex;
    } else {
      next[part] = hex;
    }
    if (!SKIN_PART_ORDER.some((key) => next[key] !== settings.skinColors[key])) return;
    updateSettings({ skinColors: next });
  }

  function applySkinPreset(id: string): void {
    const preset = SKIN_PRESETS.find((item) => item.id === id);
    if (!preset) return;
    closeSkinPopover();
    const next = { ...settings.skinColors };
    let dirty = false;
    for (const part of SKIN_PART_ORDER) {
      if (!sameHex(next[part], preset.colors[part])) {
        next[part] = preset.colors[part];
        dirty = true;
      }
    }
    if (dirty) updateSettings({ skinColors: next });
  }

  function renderSkinPresets(): void {
    skinPresetsEl.innerHTML = "";
    for (const preset of SKIN_PRESETS) {
      const btn = document.createElement("button");
      btn.type = "button";
      btn.className = "skin-preset";
      btn.dataset.preset = preset.id;
      btn.setAttribute("role", "radio");
      btn.setAttribute("aria-checked", "false");
      const name = t(`skin.preset.${preset.id}` as MessageKey);
      btn.innerHTML = `
      <span class="skin-preset-preview" style="--pg:${preset.colors.gripL};--pb:${preset.colors.body};--pring:${preset.colors.ring};--pgear:${preset.colors.gear}">
        <span class="pp-ring"></span><span class="pp-orb"></span><span class="pp-gear"></span>
      </span>
      <span class="skin-preset-name">${name}
        <svg viewBox="0 0 24 24" aria-hidden="true"><path d="M5 12.5l4.2 4.2L19 7" fill="none" stroke="currentColor" stroke-width="2.6" stroke-linecap="round" stroke-linejoin="round"/></svg>
      </span>`;
      btn.addEventListener("click", () => applySkinPreset(preset.id));
      skinPresetsEl.appendChild(btn);
    }
  }

  function renderSkinParts(): void {
    skinPartsEl.innerHTML = "";
    skinRowByPart.clear();
    for (const part of SKIN_PART_ORDER) {
      const meta = SKIN_PART_META[part];
      const name = t(meta.nameKey);
      const sub = t(meta.subKey);
      const badge = meta.badgeKey ? t(meta.badgeKey) : "";
      const resetLabel = t("skin.resetAria", { part: name });
      const row = document.createElement("div");
      row.className = "skin-part-row";
      row.dataset.part = part;
      row.innerHTML = `
      <button type="button" class="skin-swatch" aria-label="${t("skin.swatchAria", { part: name })}" aria-haspopup="dialog"></button>
      <div class="skin-part-info">
        <div class="skin-part-title">${name}${badge ? `<span class="skin-badge">${badge}</span>` : ""}</div>
        <div class="skin-part-sub">${sub}</div>
      </div>
      <span class="skin-part-val mono"></span>
      <button type="button" class="skin-part-reset" title="${resetLabel}" aria-label="${resetLabel}">
        <svg viewBox="0 0 24 24" aria-hidden="true"><path d="M4 12a8 8 0 1 0 2.3-5.6M4 4.5V9h4.5" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"/></svg>
      </button>`;
      skinPartsEl.appendChild(row);
      skinRowByPart.set(part, row);
      row.querySelector<HTMLButtonElement>(".skin-swatch")!.addEventListener("click", (event) => {
        event.stopPropagation();
        if (skinPopPart === part) closeSkinPopover();
        else openSkinPopover(part);
      });
      row.querySelector<HTMLButtonElement>(".skin-part-reset")!.addEventListener("click", () => {
        changeSkinPart(part, DEFAULT_SKIN_COLORS[part]);
      });
    }
  }

  renderSkinPresets();
  renderSkinParts();

  skinLinkInput.addEventListener("change", () => {
    closeSkinPopover();
    if (!skinLinkInput.checked) {
      updateSettings({ skinGripLinked: false });
      return;
    }
    const next = { ...settings.skinColors };
    next.gripR = next.gripL;
    updateSettings({ skinGripLinked: true, skinColors: next });
  });

  skinNative.addEventListener("input", () => {
    if (skinPopPart) changeSkinPart(skinPopPart, skinNative.value);
  });
  skinNative.addEventListener("change", () => closeSkinPopover());

  document.addEventListener("pointerdown", (event) => {
    if (!skinPopPart) return;
    const target = event.target as Element | null;
    if (!target) return;
    if (skinPop.contains(target) || target.closest(".skin-swatch")) return;
    closeSkinPopover();
  });
  window.addEventListener("keydown", (event) => {
    if (event.key === "Escape" && skinPopPart) {
      event.preventDefault();
      closeSkinPopover();
    }
  });
  setBodyEl.addEventListener("scroll", () => closeSkinPopover(), { passive: true });
  window.addEventListener("resize", () => closeSkinPopover());

  function syncSkinUI(): void {
    skinLinkInput.checked = settings.skinGripLinked;
    const active = activeSkinPreset();
    for (const btn of skinPresetsEl.querySelectorAll<HTMLButtonElement>(".skin-preset")) {
      const on = btn.dataset.preset === active;
      btn.classList.toggle("active", on);
      btn.setAttribute("aria-checked", String(on));
    }
    for (const part of SKIN_PART_ORDER) {
      const row = skinRowByPart.get(part);
      if (!row) continue;
      const color = settings.skinColors[part];
      row.querySelector<HTMLButtonElement>(".skin-swatch")!.style.setProperty("--c", color);
      row.querySelector<HTMLSpanElement>(".skin-part-val")!.textContent = color;
      row.classList.toggle("modified", !sameHex(color, DEFAULT_SKIN_COLORS[part]));
    }
    updateSkinPopSelection();
  }

  // ---------------------------------------------------------------- switches

  for (const [id, key] of SWITCHES) {
    const input = byId<HTMLInputElement>(id);
    input.addEventListener("change", () => {
      updateSettings({ [key]: input.checked } as Partial<Settings>);
    });
  }

  // ---------------------------------------------------------------- workspace sliders

  const panelWRange = byId<HTMLInputElement>("set-panel-w");
  const panelWVal = byId<HTMLSpanElement>("set-panel-w-val");
  const logHRange = byId<HTMLInputElement>("set-log-h");
  const logHVal = byId<HTMLSpanElement>("set-log-h-val");

  function syncLayoutUI(): void {
    const bounds = deps.layout.bounds();
    const current = deps.layout.get();
    panelWRange.min = String(bounds.panelMin);
    panelWRange.max = String(bounds.panelMax);
    panelWRange.value = String(Math.round(current.panelW));
    panelWVal.textContent = `${Math.round(current.panelW)} px`;
    logHRange.min = String(bounds.logMin);
    logHRange.max = String(bounds.logMax);
    logHRange.value = String(Math.round(current.logH));
    logHVal.textContent = `${Math.round(current.logH)} px`;
  }

  panelWRange.addEventListener("input", () => {
    deps.layout.setPanelW(Number(panelWRange.value));
    panelWVal.textContent = `${Math.round(deps.layout.get().panelW)} px`;
  });
  logHRange.addEventListener("input", () => {
    deps.layout.setLogH(Number(logHRange.value));
    logHVal.textContent = `${Math.round(deps.layout.get().logH)} px`;
  });
  byId<HTMLButtonElement>("set-layout-reset").addEventListener("click", () => {
    deps.layout.reset();
    syncLayoutUI();
  });

  // ---------------------------------------------------------------- log lines segment

  const logLinesSeg = byId<HTMLDivElement>("set-log-lines");
  for (const lines of LOG_LINE_CHOICES) {
    const btn = document.createElement("button");
    btn.type = "button";
    btn.textContent = String(lines);
    btn.dataset.value = String(lines);
    btn.setAttribute("role", "radio");
    btn.addEventListener("click", () => updateSettings({ logMaxLines: lines }));
    logLinesSeg.appendChild(btn);
  }

  // ---------------------------------------------------------------- connection

  const lastDeviceLabel = byId<HTMLSpanElement>("set-last-device");
  const forgetBtn = byId<HTMLButtonElement>("set-forget-device");
  forgetBtn.addEventListener("click", () => {
    deps.forgetLastDevice();
    syncSettingsUI();
  });

  const streamHzInput = byId<HTMLInputElement>("set-stream-hz");
  function commitStreamHz(): void {
    const raw = Number(streamHzInput.value);
    const stepped = Number.isFinite(raw)
      ? clamp(Math.round(raw / STREAM_HZ_STEP) * STREAM_HZ_STEP, STREAM_HZ_MIN, STREAM_HZ_MAX)
      : settings.streamHz;
    streamHzInput.value = String(stepped);
    if (stepped !== settings.streamHz) updateSettings({ streamHz: stepped });
  }
  streamHzInput.addEventListener("change", commitStreamHz);
  streamHzInput.addEventListener("blur", commitStreamHz);

  const replaySeg = byId<HTMLDivElement>("set-replay-speed");
  for (const speed of REPLAY_SPEEDS) {
    const btn = document.createElement("button");
    btn.type = "button";
    btn.textContent = `${speed}×`;
    btn.dataset.value = String(speed);
    btn.setAttribute("role", "radio");
    btn.addEventListener("click", () => updateSettings({ replaySpeed: speed }));
    replaySeg.appendChild(btn);
  }

  // ---------------------------------------------------------------- chart window & exports

  const chartWindowSeg = byId<HTMLDivElement>("set-chart-window");
  for (const seconds of CHART_WINDOW_CHOICES) {
    const btn = document.createElement("button");
    btn.type = "button";
    btn.textContent = `${seconds} s`;
    btn.dataset.value = String(seconds);
    btn.setAttribute("role", "radio");
    btn.addEventListener("click", () => updateSettings({ chartWindowSec: seconds }));
    chartWindowSeg.appendChild(btn);
  }

  function bindExport(button: HTMLButtonElement, run: () => Promise<ExportResult>): void {
    button.addEventListener("click", async () => {
      if (button.disabled) return;
      button.disabled = true;
      try {
        const result = await run();
        flashStatus(result.message, result.ok ? "ok" : "warn", 4200);
      } catch (error) {
        flashStatus(t("toast.exportFailed", { error: String(error) }), "err", 4200);
      } finally {
        button.disabled = false;
      }
    });
  }
  bindExport(byId<HTMLButtonElement>("export-log"), () => deps.exportLog());
  bindExport(byId<HTMLButtonElement>("chart-export"), () => deps.exportCurveCsv());

  const exportDirInput = byId<HTMLInputElement>("set-export-dir");
  const exportDirEcho = byId<HTMLSpanElement>("set-export-dir-echo");
  const aboutRecDir = byId<HTMLSpanElement>("about-rec-dir");

  function commitExportDir(): void {
    const value = normalizeExportDir(exportDirInput.value);
    if (!isValidExportDir(value)) {
      flashStatus(t("settings.workspace.exportDirInvalid"), "warn", 3600);
      exportDirInput.value = settings.exportDir;
      return;
    }
    exportDirInput.value = value;
    if (value === settings.exportDir) return;
    updateSettings({ exportDir: value });
    flashStatus(value ? t("settings.workspace.exportDirSet", { dir: value }) : t("settings.workspace.exportDirReset"), "ok");
  }
  exportDirInput.addEventListener("change", commitExportDir);
  exportDirInput.addEventListener("keydown", (event) => {
    if (event.key === "Enter") {
      event.preventDefault();
      commitExportDir();
      exportDirInput.blur();
    }
  });
  const exportDirPickBtn = byId<HTMLButtonElement>("set-export-dir-pick");
  exportDirPickBtn.disabled = !deps.canPickExportDir;
  exportDirPickBtn.title = t(deps.canPickExportDir ? "settings.workspace.pickDirTitleAvailable" : "settings.workspace.pickDirTitleDisabled");
  exportDirPickBtn.addEventListener("click", async () => {
    if (!deps.canPickExportDir) return;
    exportDirPickBtn.disabled = true;
    try {
      const picked = await deps.pickExportDir(settings.exportDir);
      if (picked === null) return;
      const value = normalizeExportDir(picked);
      if (!isValidExportDir(value)) {
        flashStatus(t("settings.workspace.pickInvalid"), "warn", 3600);
        return;
      }
      exportDirInput.value = value;
      if (value !== settings.exportDir) updateSettings({ exportDir: value });
      flashStatus(t("settings.workspace.exportDirSet", { dir: value }), "ok");
    } catch (error) {
      flashStatus(t("settings.workspace.pickFailed", { error: String(error) }), "err", 4200);
    } finally {
      exportDirPickBtn.disabled = !deps.canPickExportDir;
    }
  });
  byId<HTMLButtonElement>("set-export-dir-reset").addEventListener("click", () => {
    if (!settings.exportDir) return;
    updateSettings({ exportDir: "" });
    flashStatus(t("settings.workspace.exportDirReset"), "ok");
  });

  // ---------------------------------------------------------------- about

  const aboutFw = byId<HTMLDivElement>("about-fw");
  const aboutName = byId<HTMLDivElement>("about-name");
  const aboutMac = byId<HTMLDivElement>("about-mac");

  function renderAbout(): void {
    const info = deps.device.info;
    aboutFw.textContent = info?.fw || "—";
    aboutName.textContent = info?.name || "—";
    aboutMac.textContent = info?.mac || "—";
  }

  byId<HTMLButtonElement>("about-copy-dir").addEventListener("click", async () => {
    const dir = effectiveSaveDir();
    try {
      await navigator.clipboard.writeText(dir);
      deps.toast(t("toast.copiedPath"));
    } catch {
      deps.toast(t("toast.recordDir", { dir }));
    }
  });

  byId<HTMLButtonElement>("set-reset-all").addEventListener("click", () => {
    resetSettings();
    flashStatus(t("settings.about.resetDone"), "ok");
  });

  // ---------------------------------------------------------------- device page

  const devState = byId<HTMLDivElement>("dev-state");
  const devStateText = byId<HTMLSpanElement>("dev-state-text");
  const devStateAct = byId<HTMLButtonElement>("dev-state-act");
  const devGroups = byId<HTMLDivElement>("dev-groups");
  const devStatus = byId<HTMLSpanElement>("dev-status");
  const devRead = byId<HTMLButtonElement>("dev-read");
  const devReset = byId<HTMLButtonElement>("dev-reset");
  const devSave = byId<HTMLButtonElement>("dev-save");
  const devApply = byId<HTMLButtonElement>("dev-apply");

  const rowByKey = new Map<ParamKey, HTMLDivElement>();
  const inputByKey = new Map<ParamKey, HTMLInputElement>();
  const segByKey = new Map<ParamKey, HTMLDivElement>();
  const toggleByKey = new Map<ParamKey, HTMLInputElement>();
  const calReadout = document.createElement("div");
  calReadout.className = "dev-readout";

  function buildDeviceRow(spec: ParamSpec): HTMLDivElement {
    const row = document.createElement("div");
    row.className = "set-row";
    row.dataset.key = spec.key;
    const label = document.createElement("div");
    label.className = "set-label";
    const name = document.createElement("b");
    name.textContent = t(spec.labelKey);
    const desc = document.createElement("span");
    desc.textContent = t(spec.descKey);
    label.append(name, desc);
    row.append(label);

    const ctl = document.createElement("div");
    ctl.className = "set-ctl";
    row.append(ctl);
    rowByKey.set(spec.key, row);

    if (spec.kind === "number") {
      const box = document.createElement("div");
      box.className = "num-box";
      const input = document.createElement("input");
      input.type = "number";
      input.id = `dev-${spec.key}`;
      input.step = String(spec.step ?? 1);
      input.min = String(spec.min ?? 0);
      input.max = String(spec.max ?? "");
      input.inputMode = spec.digits === 0 ? "numeric" : "decimal";
      input.autocomplete = "off";
      input.setAttribute("aria-label", t(spec.labelKey));
      const stepper = document.createElement("span");
      stepper.className = "stepper";
      stepper.setAttribute("aria-hidden", "true");
      for (const dir of [1, -1] as const) {
        const btn = document.createElement("button");
        btn.type = "button";
        btn.className = "step-btn";
        btn.dataset.stepFor = input.id;
        btn.dataset.dir = String(dir);
        btn.tabIndex = -1;
        btn.title = t(dir === 1 ? "common.increase" : "common.decrease");
        btn.innerHTML = svgStepIcon(dir);
        stepper.appendChild(btn);
      }
      box.append(input, stepper);
      ctl.appendChild(box);
      if (spec.unit) {
        const unit = document.createElement("span");
        unit.className = "unit";
        unit.textContent = spec.unit;
        ctl.appendChild(unit);
      }
      if (spec.key === "node") {
        const restart = document.createElement("button");
        restart.type = "button";
        restart.className = "btn ghost small";
        restart.id = "dev-can-restart";
        restart.textContent = t("settings.device.restartCan");
        restart.addEventListener("click", () => deps.device.restartCan());
        ctl.appendChild(restart);
      }
      input.addEventListener("input", () => {
        const value = Number(input.value);
        if (input.value.trim() === "" || !Number.isFinite(value)) return;
        const { min, max } = deps.device.limitOf(spec.key);
        deps.device.setDraft(spec.key, clamp(value, min, max));
      });
      input.addEventListener("blur", () => renderDevice());
      inputByKey.set(spec.key, input);
    } else if (spec.kind === "seg") {
      const seg = document.createElement("div");
      seg.className = "seg";
      seg.dataset.segFor = spec.key;
      for (const option of spec.options ?? []) {
        const btn = document.createElement("button");
        btn.type = "button";
        btn.dataset.value = String(option);
        btn.textContent = option > 0 ? `+${option}` : `−${Math.abs(option)}`;
        btn.addEventListener("click", () => {
          const base = deps.device.baseOf(spec.key);
          if (base === null) return;
          deps.device.setDraft(spec.key, option);
        });
        seg.appendChild(btn);
      }
      ctl.appendChild(seg);
      segByKey.set(spec.key, seg);
    } else {
      const sw = document.createElement("label");
      sw.className = "switch";
      const input = document.createElement("input");
      input.type = "checkbox";
      input.id = `dev-${spec.key}`;
      input.setAttribute("aria-label", t(spec.labelKey));
      const knob = document.createElement("i");
      sw.append(input, knob);
      ctl.appendChild(sw);
      input.addEventListener("change", () => {
        deps.device.setDraft(spec.key, input.checked ? 1 : 0);
      });
      toggleByKey.set(spec.key, input);
    }
    return row;
  }

  const calName = document.createElement("b");
  const calDesc = document.createElement("span");
  const calRow = document.createElement("div");
  calRow.className = "set-row";
  calRow.id = "dev-cal-row";
  {
    const label = document.createElement("div");
    label.className = "set-label";
    label.append(calName, calDesc);
    const ctl = document.createElement("div");
    ctl.className = "set-ctl";
    ctl.appendChild(calReadout);
    calRow.append(label, ctl);
  }

  function renderDeviceRows(): void {
    devGroups.innerHTML = "";
    rowByKey.clear();
    inputByKey.clear();
    segByKey.clear();
    toggleByKey.clear();
    calName.textContent = t("settings.device.calibration");
    calDesc.textContent = t("settings.device.calibrationDesc");
    for (const group of DEVICE_GROUPS) {
      const heading = document.createElement("div");
      heading.className = "set-group-label";
      heading.textContent = t(GROUP_TITLE_KEYS[group]);
      if (group === "led") {
        const note = document.createElement("span");
        note.className = "set-group-note";
        note.textContent = t("settings.device.ledNote");
        heading.appendChild(note);
      }
      devGroups.appendChild(heading);
      for (const spec of PARAM_SPECS.filter((item) => item.group === group)) {
        if (group === "led" && spec.key === "led") {
          const calHeading = document.createElement("div");
          calHeading.className = "set-group-label";
          calHeading.textContent = t("settings.device.calibrationGroup");
          devGroups.appendChild(calHeading);
          devGroups.appendChild(calRow);
        }
        devGroups.appendChild(buildDeviceRow(spec));
      }
    }
  }
  renderDeviceRows();

  devStateAct.addEventListener("click", () => deps.focusUnlock());
  devRead.addEventListener("click", () => deps.device.read());
  devApply.addEventListener("click", () => deps.device.requestApply());
  devSave.addEventListener("click", () => deps.device.save());
  devReset.addEventListener("click", () => deps.device.requestReset());

  function renderDevice(): void {
    const store = deps.device;
    const canEdit = store.canEdit();
    const canRead = store.canRead();
    const st = store.state();
    const hasSnapshot = store.calibration !== null || store.config.force !== undefined;

    if (!st.connected) {
      devState.className = "dev-state warn";
      devStateText.textContent = t("settings.device.stateDisconnected");
      devStateAct.classList.add("hidden");
    } else if (st.replay) {
      devState.className = "dev-state info";
      devStateText.textContent = t("settings.device.stateReplay");
      devStateAct.classList.add("hidden");
    } else if (st.locked) {
      devState.className = "dev-state warn";
      devStateText.textContent = t("settings.device.stateLocked");
      devStateAct.classList.remove("hidden");
    } else if (st.moving) {
      devState.className = "dev-state info";
      devStateText.textContent = t("settings.device.stateMoving");
      devStateAct.classList.add("hidden");
    } else {
      devState.classList.add("hidden");
    }

    for (const spec of PARAM_SPECS) {
      const row = rowByKey.get(spec.key)!;
      const value = store.valueOf(spec.key);
      const base = store.baseOf(spec.key);
      const dirty = store.isDirty(spec.key);
      row.classList.toggle("dirty", dirty && spec.key !== "polar");

      if (spec.kind === "number") {
        const input = inputByKey.get(spec.key)!;
        const { min, max } = store.limitOf(spec.key);
        input.min = String(min);
        input.max = String(max);
        input.disabled = !canEdit || base === null;
        if (value === null) input.value = "";
        else if (document.activeElement !== input) input.value = formatParam(spec, value);
      } else if (spec.kind === "seg") {
        const seg = segByKey.get(spec.key)!;
        for (const btn of seg.querySelectorAll<HTMLButtonElement>("button")) {
          const active = value !== null && Math.abs(value - Number(btn.dataset.value)) < 1e-9;
          btn.classList.toggle("active", active);
          btn.setAttribute("aria-checked", String(active));
          btn.disabled = !canEdit || base === null;
        }
      } else {
        const input = toggleByKey.get(spec.key)!;
        input.checked = value !== null && value >= 0.5;
        input.disabled = !canEdit || base === null;
      }
    }

    const cal = store.calibration;
    calReadout.innerHTML = "";
    if (!cal) {
      const chip = document.createElement("span");
      chip.className = "dev-chip";
      chip.textContent = "—";
      calReadout.appendChild(chip);
    } else {
      const calibrated = cal.cal === 1;
      const chip = document.createElement("span");
      chip.className = `dev-chip ${calibrated ? "ok" : "warn"}`;
      chip.textContent = t(calibrated ? "settings.device.calOk" : "settings.device.calMissing");
      const span = document.createElement("span");
      span.className = "dev-chip";
      span.textContent = t("settings.device.calTravel", { deg: (cal.closed - cal.open).toFixed(1) });
      const ends = document.createElement("span");
      ends.className = "dev-chip";
      ends.textContent = t("settings.device.calEnds", { open: cal.open.toFixed(1), closed: cal.closed.toFixed(1) });
      calReadout.append(chip, span, ends);
    }

    const pending = store.pendingKeys().length;
    devApply.textContent = pending > 0 ? t("settings.device.applyCount", { count: pending }) : t("settings.device.apply");
    devApply.disabled = !canEdit || pending === 0;
    devSave.disabled = !canEdit || !hasSnapshot;
    devReset.disabled = !canEdit || !hasSnapshot;
    devRead.disabled = !canRead;
    const restartBtn = document.getElementById("dev-can-restart") as HTMLButtonElement | null;
    if (restartBtn) restartBtn.disabled = !canEdit;

    let statusText = store.statusText;
    let statusKind = store.statusKind;
    if (!statusText && pending > 0) {
      statusText = t("settings.device.pending", { count: pending });
      statusKind = "warn";
    }
    if (!statusText && canEdit && hasSnapshot) statusText = "";
    devStatus.textContent = statusText;
    devStatus.className = `dev-bar-status ${statusKind}`;

    renderAbout();
  }

  // ---------------------------------------------------------------- settings sync

  function syncSettingsUI(): void {
    syncThemeUI();
    syncLanguageUI();
    syncSkinUI();
    for (const [id, key] of SWITCHES) {
      const input = byId<HTMLInputElement>(id);
      const value = settings[key];
      if (typeof value === "boolean") input.checked = value;
    }
    for (const btn of logLinesSeg.querySelectorAll<HTMLButtonElement>("button")) {
      const active = Number(btn.dataset.value) === settings.logMaxLines;
      btn.classList.toggle("active", active);
      btn.setAttribute("aria-checked", String(active));
    }
    if (document.activeElement !== streamHzInput) streamHzInput.value = String(settings.streamHz);
    for (const btn of replaySeg.querySelectorAll<HTMLButtonElement>("button")) {
      const active = Number(btn.dataset.value) === settings.replaySpeed;
      btn.classList.toggle("active", active);
      btn.setAttribute("aria-checked", String(active));
    }
    for (const btn of chartWindowSeg.querySelectorAll<HTMLButtonElement>("button")) {
      const active = Number(btn.dataset.value) === settings.chartWindowSec;
      btn.classList.toggle("active", active);
      btn.setAttribute("aria-checked", String(active));
    }
    if (document.activeElement !== exportDirInput) exportDirInput.value = settings.exportDir;
    exportDirPickBtn.title = t(deps.canPickExportDir ? "settings.workspace.pickDirTitleAvailable" : "settings.workspace.pickDirTitleDisabled");
    exportDirEcho.textContent = settings.exportDir
      ? t("settings.workspace.exportDirEchoSet", { dir: settings.exportDir })
      : t("settings.workspace.exportDirEchoEmpty");
    aboutRecDir.textContent = settings.exportDir || DEFAULT_RECORDINGS_LABEL;
    const label = deps.lastDeviceLabel();
    lastDeviceLabel.textContent = label || "—";
    forgetBtn.disabled = !label;
    syncLayoutUI();
  }

  // ---------------------------------------------------------------- dialog lifecycle

  function requestClose(): void {
    const pending = deps.device.pendingKeys().length;
    if (pending > 0) {
      deps.confirm(t("settings.confirm.unsavedTitle"), t("settings.confirm.unsavedText", { count: pending }), () => dialog.close());
    } else {
      dialog.close();
    }
  }

  for (const el of dialog.querySelectorAll<HTMLElement>('[data-close="dlg-settings"]')) {
    el.addEventListener("click", (event) => {
      event.stopPropagation();
      requestClose();
    });
  }
  dialog.addEventListener("cancel", (event) => {
    event.preventDefault();
    if (skinPopPart) {
      closeSkinPopover();
      return;
    }
    requestClose();
  });
  dialog.addEventListener("click", (event) => {
    if (event.target === dialog) requestClose();
  });
  dialog.addEventListener("close", () => {
    dialog.classList.remove("preview-tab");
    deps.showTwinPreview(false);
    closeSkinPopover();
    if (statusTimer) clearTimeout(statusTimer);
    footerStatus.textContent = "";
    footerStatus.className = "set-status";
  });

  function open(tab = "appearance"): void {
    if (!dialog.open) {
      syncSettingsUI();
      renderDevice();
      dialog.showModal();
    }
    activateTab(tab);
  }

  byId<HTMLButtonElement>("btn-settings").addEventListener("click", () => open("appearance"));
  window.addEventListener("keydown", (event) => {
    const modKey = isMac ? event.metaKey : event.ctrlKey;
    if (modKey && !event.altKey && !event.shiftKey && event.key === ",") {
      event.preventDefault();
      if (dialog.open) requestClose();
      else open("appearance");
    }
  });

  onSettingsChange(() => {
    syncSettingsUI();
    if (activeTab === "device") renderDevice();
  });

  function refreshLanguage(): void {
    closeSkinPopover();
    const titleKey = TAB_TITLE_KEYS[activeTab];
    title.textContent = titleKey ? t(titleKey) : "";
    renderSkinPresets();
    renderSkinParts();
    renderDeviceRows();
    syncSettingsUI();
    renderDevice();
  }

  return {
    open,
    openSkinPart(part: SkinPart): void {
      open("appearance");
      const row = skinRowByPart.get(part);
      if (!row) return;
      row.scrollIntoView({ block: "nearest", behavior: "smooth" });
      row.classList.remove("flash");
      void row.offsetWidth;
      row.classList.add("flash");
    },
    onDeviceUpdate(): void {
      if (!dialog.open) return;
      renderDevice();
      if (activeTab === "about") renderAbout();
    },
    onLayoutChange(): void {
      syncLayoutUI();
    },
    refreshLanguage,
    syncSettingsUI,
    handleTick(): void {
      deps.device.tick();
    },
  };
}
