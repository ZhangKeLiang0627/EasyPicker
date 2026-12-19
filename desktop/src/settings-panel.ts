// Settings dialog: local preferences (theme, workspace, curves, connection) plus the
// gripper parameter page backed by DeviceStore.

import {
  CHART_WINDOW_CHOICES,
  LOG_LINE_CHOICES,
  REPLAY_SPEEDS,
  STREAM_HZ_MAX,
  STREAM_HZ_MIN,
  STREAM_HZ_STEP,
  isValidExportDir,
  normalizeExportDir,
  onSettingsChange,
  resetSettings,
  resolveTheme,
  settings,
  updateSettings,
  type Settings,
} from "./settings";
import {
  DEVICE_GROUPS,
  PARAM_SPECS,
  formatParam,
  specOf,
  type DeviceStore,
  type ParamKey,
  type ParamSpec,
} from "./device-config";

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
  toast(message: string): void;
  focusUnlock(): void;
  confirm(title: string, text: string, onOk: () => void): void;
}

const TAB_TITLES: Record<string, string> = {
  appearance: "外观",
  workspace: "工作区",
  curves: "曲线与 3D",
  connection: "连接与数据",
  device: "夹爪参数",
  about: "关于",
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
  onDeviceUpdate(): void;
  onLayoutChange(): void;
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
    title.textContent = TAB_TITLES[tab] ?? "";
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
    if (settings.theme === "system") {
      themeHint.textContent = `跟随系统 · 当前应用：${resolved === "dark" ? "黑色" : "白天"}`;
    } else {
      themeHint.textContent = `固定使用${settings.theme === "dark" ? "黑色" : "白天"}模式`;
    }
  }

  for (const card of themeCards) {
    card.addEventListener("click", () => {
      const theme = card.dataset.theme;
      if (theme === "system" || theme === "light" || theme === "dark") updateSettings({ theme });
    });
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
        flashStatus(`导出失败：${String(error)}`, "err", 4200);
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
      flashStatus("导出路径需为绝对路径，例如 D:\\EasyPicker", "warn", 3600);
      exportDirInput.value = settings.exportDir;
      return;
    }
    exportDirInput.value = value;
    if (value === settings.exportDir) return;
    updateSettings({ exportDir: value });
    flashStatus(value ? `导出路径已设为 ${value}` : "已恢复默认导出目录", "ok");
  }
  exportDirInput.addEventListener("change", commitExportDir);
  exportDirInput.addEventListener("keydown", (event) => {
    if (event.key === "Enter") {
      event.preventDefault();
      commitExportDir();
      exportDirInput.blur();
    }
  });
  byId<HTMLButtonElement>("set-export-dir-reset").addEventListener("click", () => {
    if (!settings.exportDir) return;
    updateSettings({ exportDir: "" });
    flashStatus("已恢复默认导出目录", "ok");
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
      deps.toast("已复制保存目录路径");
    } catch {
      deps.toast(`保存目录：${dir}`);
    }
  });

  byId<HTMLButtonElement>("set-reset-all").addEventListener("click", () => {
    resetSettings();
    flashStatus("已恢复本机默认设置", "ok");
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
    name.textContent = spec.label;
    const desc = document.createElement("span");
    desc.textContent = spec.desc;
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
      input.setAttribute("aria-label", spec.label);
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
        btn.title = dir === 1 ? "增大" : "减小";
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
        restart.textContent = "重启 CAN";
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
      input.setAttribute("aria-label", spec.label);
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

  const calRow = document.createElement("div");
  calRow.className = "set-row";
  calRow.id = "dev-cal-row";
  {
    const label = document.createElement("div");
    label.className = "set-label";
    const name = document.createElement("b");
    name.textContent = "行程标定";
    const desc = document.createElement("span");
    desc.textContent = "来自设备当前标定结果";
    label.append(name, desc);
    const ctl = document.createElement("div");
    ctl.className = "set-ctl";
    ctl.appendChild(calReadout);
    calRow.append(label, ctl);
  }

  for (const group of DEVICE_GROUPS) {
    const heading = document.createElement("div");
    heading.className = "set-group-label";
    heading.textContent = group;
    if (group === "灯环") {
      const note = document.createElement("span");
      note.className = "set-group-note";
      note.textContent = "修改后立即写入 NVS";
      heading.appendChild(note);
    }
    devGroups.appendChild(heading);
    for (const spec of PARAM_SPECS.filter((item) => item.group === group)) {
      if (group === "灯环" && spec.key === "led") {
        const calHeading = document.createElement("div");
        calHeading.className = "set-group-label";
        calHeading.textContent = "标定";
        devGroups.appendChild(calHeading);
        devGroups.appendChild(calRow);
      }
      devGroups.appendChild(buildDeviceRow(spec));
    }
  }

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
      devStateText.textContent = "连接设备后可读取参数";
      devStateAct.classList.add("hidden");
    } else if (st.replay) {
      devState.className = "dev-state info";
      devStateText.textContent = "回放中不可修改设备参数";
      devStateAct.classList.add("hidden");
    } else if (st.locked) {
      devState.className = "dev-state warn";
      devStateText.textContent = "通道已锁定，输入 PIN 解锁后可修改";
      devStateAct.classList.remove("hidden");
    } else if (st.moving) {
      devState.className = "dev-state info";
      devStateText.textContent = "运动中，待运动结束后可修改";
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
      chip.textContent = calibrated ? "已标定" : "未标定";
      const span = document.createElement("span");
      span.className = "dev-chip";
      span.textContent = `行程 ${(cal.closed - cal.open).toFixed(1)}°`;
      const ends = document.createElement("span");
      ends.className = "dev-chip";
      ends.textContent = `开 ${cal.open.toFixed(1)}° · 闭 ${cal.closed.toFixed(1)}°`;
      calReadout.append(chip, span, ends);
    }

    const pending = store.pendingKeys().length;
    devApply.textContent = pending > 0 ? `应用修改 (${pending})` : "应用修改";
    devApply.disabled = !canEdit || pending === 0;
    devSave.disabled = !canEdit || !hasSnapshot;
    devReset.disabled = !canEdit || !hasSnapshot;
    devRead.disabled = !canRead;
    const restartBtn = document.getElementById("dev-can-restart") as HTMLButtonElement | null;
    if (restartBtn) restartBtn.disabled = !canEdit;

    let statusText = store.statusText;
    let statusKind = store.statusKind;
    if (!statusText && pending > 0) {
      statusText = `${pending} 项待应用`;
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
    exportDirEcho.textContent = settings.exportDir
      ? `当前统一保存到：${settings.exportDir}`
      : "留空时：exports 与 recordings 各自默认目录";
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
      deps.confirm("有未应用的修改", `夹爪参数还有 ${pending} 项修改未应用到设备，关闭设置后将丢弃。确认关闭？`, () => dialog.close());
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
    requestClose();
  });
  dialog.addEventListener("click", (event) => {
    if (event.target === dialog) requestClose();
  });
  dialog.addEventListener("close", () => {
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
    if (event.ctrlKey && !event.altKey && !event.shiftKey && event.key === ",") {
      event.preventDefault();
      if (dialog.open) requestClose();
      else open("appearance");
    }
  });

  onSettingsChange(() => {
    syncSettingsUI();
    if (activeTab === "device") renderDevice();
  });

  return {
    open,
    onDeviceUpdate(): void {
      if (!dialog.open) return;
      renderDevice();
      if (activeTab === "about") renderAbout();
    },
    onLayoutChange(): void {
      syncLayoutUI();
    },
    syncSettingsUI,
    handleTick(): void {
      deps.device.tick();
    },
  };
}
