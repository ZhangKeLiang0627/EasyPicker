import "./style.css";
import { Euler, Quaternion } from "three";
import { bridge, type BleEvent, type DeviceInfo } from "./bridge";
import {
  TelemetryParser,
  STATE_NAMES,
  OBJECT_NAMES,
  BLOCK_NAMES,
  FAULT_NAMES,
  FLAG_CALIBRATED,
  FLAG_FOC_READY,
  FLAG_BLOCKED,
  FLAG_IMU_VALID,
  hexToBytes,
  type AttitudeFrame,
  type StatusFrame,
  type SyncFrame,
} from "./proto";
import { StripChart } from "./chart";
import { createTwin, type Twin, type TwinViewPreset } from "./twin";
import { REPLAY_SPEEDS, initSettings, onSettingsChange, resolveTheme, settings, updateSettings, type Settings } from "./settings";
import { applyDomI18n, onLocaleChange, resolveLocale, setLocale, t } from "./i18n";
import { shortDeviceId } from "./platform";
import { DeviceStore } from "./device-config";
import { initSettingsPanel, type ExportResult, type SettingsPanel } from "./settings-panel";
import {
  QUICK_MAX,
  addQuickCommand,
  loadCommandMemory,
  pushHistory,
  saveHistory,
  saveQuickCommands,
} from "./command-memory";

function $<T extends HTMLElement>(id: string): T {
  const node = document.getElementById(id);
  if (!node) throw new Error(`missing element #${id}`);
  return node as T;
}

const el = {
  app: document.getElementById("app") as HTMLDivElement,
  splitRight: document.getElementById("split-right") as HTMLDivElement,
  splitLog: document.getElementById("split-log") as HTMLDivElement,
  viewport: document.querySelector<HTMLElement>(".viewport")!,
  twinHost: $<HTMLDivElement>("twin"),
  twinLoading: $<HTMLDivElement>("twin-loading"),
  skinPreviewStage: $<HTMLDivElement>("skin-preview-stage"),
  skinPreviewEmpty: $<HTMLDivElement>("skin-preview-empty"),
  skinPreviewRotate: $<HTMLButtonElement>("skin-preview-rotate"),
  vpState: $<HTMLSpanElement>("vp-state"),
  vpOpen: $<HTMLSpanElement>("vp-open"),
  staleBadge: $<HTMLDivElement>("stale-badge"),
  btnRef: $<HTMLButtonElement>("btn-ref"),
  btnView: $<HTMLButtonElement>("btn-view"),
  btnConnect: $<HTMLButtonElement>("btn-connect"),
  connDot: $<HTMLSpanElement>("conn-dot"),
  connName: $<HTMLDivElement>("conn-name"),
  connSub: $<HTMLDivElement>("conn-sub"),
  btnStop: $<HTMLButtonElement>("btn-stop"),
  btnRecord: $<HTMLButtonElement>("btn-record"),
  recLabel: $<HTMLSpanElement>("rec-label"),
  btnPlay: $<HTMLButtonElement>("btn-play"),
  replayBadge: $<HTMLSpanElement>("replay-badge"),
  replaySpeed: $<HTMLElement>("replay-speed"),
  stStream: $<HTMLSpanElement>("st-stream"),
  stState: $<HTMLSpanElement>("st-state"),
  stObject: $<HTMLSpanElement>("st-object"),
  stFault: $<HTMLSpanElement>("st-fault"),
  stBlock: $<HTMLSpanElement>("st-block"),
  stOpen: $<HTMLSpanElement>("st-open"),
  stOpenBar: $<HTMLElement>("st-open-bar"),
  stForce: $<HTMLElement>("st-force"),
  stCurrent: $<HTMLElement>("st-current"),
  stBus: $<HTMLElement>("st-bus"),
  stTemp: $<HTMLElement>("st-temp"),
  attFlags: $<HTMLSpanElement>("att-flags"),
  attRoll: $<HTMLElement>("att-roll"),
  attPitch: $<HTMLElement>("att-pitch"),
  attYaw: $<HTMLElement>("att-yaw"),
  attGyro: $<HTMLDivElement>("att-gyro"),
  chart: $<HTMLCanvasElement>("chart"),
  chartRange: $<HTMLDivElement>("chart-range"),
  chartTitle: $<HTMLHeadingElement>("chart-title"),
  lgOpen: $<HTMLSpanElement>("lg-open"),
  lgForce: $<HTMLSpanElement>("lg-force"),
  lgCurr: $<HTMLSpanElement>("lg-curr"),
  btnAutoRotate: $<HTMLButtonElement>("btn-autorotate"),
  twinTip: $<HTMLDivElement>("twin-tip"),
  replayStrip: $<HTMLDivElement>("replay-strip"),
  rpToggle: $<HTMLButtonElement>("rp-toggle"),
  rpIconPause: $<HTMLElement>("rp-icon-pause"),
  rpIconPlay: $<HTMLElement>("rp-icon-play"),
  rpTime: $<HTMLSpanElement>("rp-time"),
  rpProgress: $<HTMLInputElement>("rp-progress"),
  rpTotal: $<HTMLSpanElement>("rp-total"),
  rpSpeeds: $<HTMLDivElement>("rp-speeds"),
  rpExit: $<HTMLButtonElement>("rp-exit"),
  quickRow: $<HTMLDivElement>("quick-row"),
  quickList: $<HTMLDivElement>("quick-list"),
  btnQuickAdd: $<HTMLButtonElement>("btn-quick-add"),
  replayDirHint: $<HTMLElement>("replay-dir-hint"),
  btnGrip: $<HTMLButtonElement>("btn-grip"),
  btnRelease: $<HTMLButtonElement>("btn-release"),
  btnStart: $<HTMLButtonElement>("btn-start"),
  btnFoc: $<HTMLButtonElement>("btn-foc"),
  btnCal: $<HTMLButtonElement>("btn-cal"),
  mvPos: $<HTMLInputElement>("mv-pos"),
  mvForce: $<HTMLInputElement>("mv-force"),
  mvSpeed: $<HTMLInputElement>("mv-speed"),
  btnMove: $<HTMLButtonElement>("btn-move"),
  ctrlMode: $<HTMLSpanElement>("ctrl-mode"),
  lockBadge: $<HTMLSpanElement>("lock-badge"),
  lockChip: $<HTMLSpanElement>("lock-chip"),
  pinInput: $<HTMLInputElement>("pin-input"),
  btnUnlock: $<HTMLButtonElement>("btn-unlock"),
  btnLock: $<HTMLButtonElement>("btn-lock"),
  pinHelpWrap: $<HTMLSpanElement>("pin-help-wrap"),
  btnPinHelp: $<HTMLButtonElement>("btn-pin-help"),
  pinTip: $<HTMLSpanElement>("pin-tip"),
  lockMsg: $<HTMLSpanElement>("lock-msg"),
  ctrlNote: $<HTMLDivElement>("ctrl-note"),
  log: $<HTMLDivElement>("log"),
  cmd: $<HTMLInputElement>("cmd"),
  btnSend: $<HTMLButtonElement>("btn-send"),
  dlgConnect: $<HTMLDialogElement>("dlg-connect"),
  devList: $<HTMLDivElement>("dev-list"),
  scanStatus: $<HTMLSpanElement>("scan-status"),
  btnRescan: $<HTMLButtonElement>("btn-rescan"),
  optAutoConn: $<HTMLInputElement>("opt-autoconn"),
  dlgConfirm: $<HTMLDialogElement>("dlg-confirm"),
  confirmTitle: $<HTMLHeadingElement>("confirm-title"),
  confirmText: $<HTMLParagraphElement>("confirm-text"),
  confirmOk: $<HTMLButtonElement>("confirm-ok"),
  confirmCancel: $<HTMLButtonElement>("confirm-cancel"),
  dlgReplay: $<HTMLDialogElement>("dlg-replay"),
  replayPick: $<HTMLButtonElement>("replay-pick"),
  replayFileName: $<HTMLSpanElement>("replay-file-name"),
  replaySpeedSel: $<HTMLSelectElement>("replay-speed-sel"),
  replayStart: $<HTMLButtonElement>("replay-start"),
  replayCancel: $<HTMLButtonElement>("replay-cancel"),
  fileReplay: $<HTMLInputElement>("file-replay"),
  toast: $<HTMLDivElement>("toast"),
};

const LAST_KEY = "easypicker.lastDevice";
const AUTO_KEY = "easypicker.autoReconnect";

interface RecLine {
  t: number;
  k: "telem" | "reply" | "cmd";
  d?: string;
  s?: string;
}

interface ReplayState {
  lines: RecLine[];
  idx: number;
  baseT: number;
  speed: number;
  startedAt: number;
  timer: number | null;
  name: string;
  paused: boolean;
  pausedMedia: number;
}

const link = {
  connected: false,
  connecting: false,
  address: null as string | null,
  name: "",
  rssi: null as number | null,
  autoReconnect: true,
};

// BLE channels are locked by default (docs/gripper-protocol.md §7): treat the
// channel as locked until the firmware says otherwise (#INFO lock=0 / ok unlocked).
const lock = {
  locked: true,
  lockoutUntil: 0, // ms epoch, set by `error locked out` (10 s firmware cooldown)
  message: "",
  messageKind: "", // "" | "err"
};
const LOCKOUT_MS = 10_000;

const telemetry: {
  status: StatusFrame | null;
  attitude: AttitudeFrame | null;
  sync: SyncFrame | null;
  lastStatusTs: number;
  lastSyncTs: number;
  lastAttTs: number;
} = { status: null, attitude: null, sync: null, lastStatusTs: 0, lastSyncTs: 0, lastAttTs: 0 };

const parser = new TelemetryParser();
const decoder = new TextDecoder();
let replyBuf = "";
let twin: Twin | null = null;
let chart: StripChart | null = null;
let stale = false;
let manualDisconnectFlag = false;
let reconnectTimer: number | null = null;
let reconnectAttempt = 0;
let refQuat: Quaternion | null = null;
let pendingReplay: { lines: RecLine[]; name: string } | null = null;

let recordLines: RecLine[] | null = null;
let recordStart = 0;
let recordTimer: number | null = null;
let replay: ReplayState | null = null;
let replayDragging = false;
let toastTimer: number | null = null;
let settingsPanel: SettingsPanel | null = null;

const commandMemory = loadCommandMemory();
let quickCommands: string[] = commandMemory.quick;
let cmdHistory: string[] = commandMemory.history;
let cmdHistoryIndex = -1;
let cmdHistoryDraft = "";
let autoRotateOn = false;

const device = new DeviceStore({
  send: (cmd) => void sendCmd(cmd),
  state: () => ({
    connected: link.connected,
    locked: lock.locked,
    moving: isMovingState(),
    replay: replay !== null,
  }),
  confirm: (title, text, onOk) => confirmDialog(title, text, onOk),
  emit: () => settingsPanel?.onDeviceUpdate(),
});

function isMovingState(): boolean {
  const status = telemetry.status;
  return status !== null && (status.state === 2 || status.state === 5);
}

// ---------------------------------------------------------------- utilities

function pad2(n: number): string {
  return String(n).padStart(2, "0");
}

function timeString(tsUnix: number): string {
  const d = new Date(tsUnix);
  return `${pad2(d.getHours())}:${pad2(d.getMinutes())}:${pad2(d.getSeconds())}.${String(d.getMilliseconds()).padStart(3, "0")}`;
}

function fullTime(tsUnix: number): string {
  const d = new Date(tsUnix);
  return `${d.getFullYear()}-${pad2(d.getMonth() + 1)}-${pad2(d.getDate())} ${pad2(d.getHours())}:${pad2(d.getMinutes())}:${pad2(d.getSeconds())}.${String(d.getMilliseconds()).padStart(3, "0")}`;
}

function toast(message: string): void {
  el.toast.textContent = message;
  el.toast.classList.remove("hidden");
  if (toastTimer !== null) clearTimeout(toastTimer);
  toastTimer = window.setTimeout(() => el.toast.classList.add("hidden"), 2600);
}

function logLine(kind: "tx" | "rx" | "sys" | "err", text: string, tsUnix?: number): void {
  const ts = tsUnix ?? Date.now();
  const row = document.createElement("div");
  row.className = `log-line ${kind === "err" ? "err" : kind}`;
  row.dataset.ts = String(ts);
  row.dataset.kind = kind;
  const t = document.createElement("span");
  t.className = "t";
  t.textContent = timeString(ts);
  const dir = document.createElement("span");
  dir.className = "dir";
  dir.textContent = kind === "tx" ? "→" : kind === "rx" ? "←" : kind === "err" ? "!" : "·";
  const body = document.createElement("span");
  body.className = "text";
  body.textContent = text;
  row.append(t, dir, body);
  const nearBottom = el.log.scrollHeight - el.log.scrollTop - el.log.clientHeight < 48;
  el.log.appendChild(row);
  trimLog();
  if (nearBottom && settings.logAutoScroll) el.log.scrollTop = el.log.scrollHeight;
}

function trimLog(): void {
  while (el.log.childElementCount > settings.logMaxLines) el.log.firstElementChild?.remove();
}

function applyLogSettings(): void {
  el.log.classList.toggle("no-time", !settings.logShowTime);
  trimLog();
}

function applyVisualSettings(): void {
  chart?.setVisible({ open: settings.chartOpen, force: settings.chartForce, current: settings.chartCurrent });
  twin?.setTheme(resolveTheme());
  twin?.setRenderOptions({ showGrid: settings.showGrid, showGlow: settings.showGlow });
  el.lgOpen.classList.toggle("off", !settings.chartOpen);
  el.lgForce.classList.toggle("off", !settings.chartForce);
  el.lgCurr.classList.toggle("off", !settings.chartCurrent);
}

function updateChartTitle(): void {
  el.chartTitle.textContent = t("chart.title", { sec: settings.chartWindowSec });
}

function updateReplayDirHint(): void {
  el.replayDirHint.textContent = settings.exportDir
    ? `${settings.exportDir}/*.jsonl`
    : "Documents/EasyPicker/recordings/*.jsonl";
}

// ---------------------------------------------------------------- quick commands & history

function updateQuickDisabled(): void {
  const disabled = !link.connected || replay !== null;
  for (const btn of el.quickList.querySelectorAll<HTMLButtonElement>(".quick-run")) btn.disabled = disabled;
}

function renderQuickCommands(): void {
  el.quickList.innerHTML = "";
  el.quickRow.classList.toggle("hidden", quickCommands.length === 0);
  for (const command of quickCommands) {
    const chip = document.createElement("span");
    chip.className = "quick-chip";
    const run = document.createElement("button");
    run.type = "button";
    run.className = "quick-run";
    run.textContent = command;
    run.title = t("log.quickRunTitle", { cmd: command });
    run.addEventListener("click", () => void sendCmd(command));
    const del = document.createElement("button");
    del.type = "button";
    del.className = "quick-del";
    del.textContent = "×";
    del.title = t("log.quickDelTitle", { cmd: command });
    del.setAttribute("aria-label", t("log.quickDelTitle", { cmd: command }));
    del.addEventListener("click", () => {
      quickCommands = quickCommands.filter((item) => item !== command);
      saveQuickCommands(quickCommands);
      renderQuickCommands();
      toast(t("toast.quickDeleted", { cmd: command }));
    });
    chip.append(run, del);
    el.quickList.appendChild(chip);
  }
  updateQuickDisabled();
}

function browseHistory(direction: -1 | 1): void {
  if (cmdHistory.length === 0) return;
  if (direction === -1) {
    if (cmdHistoryIndex === -1) {
      cmdHistoryDraft = el.cmd.value;
      cmdHistoryIndex = cmdHistory.length - 1;
    } else if (cmdHistoryIndex > 0) {
      cmdHistoryIndex -= 1;
    }
    el.cmd.value = cmdHistory[cmdHistoryIndex]!;
  } else {
    if (cmdHistoryIndex === -1) return;
    if (cmdHistoryIndex < cmdHistory.length - 1) {
      cmdHistoryIndex += 1;
      el.cmd.value = cmdHistory[cmdHistoryIndex]!;
    } else {
      cmdHistoryIndex = -1;
      el.cmd.value = cmdHistoryDraft;
    }
  }
  el.cmd.setSelectionRange(el.cmd.value.length, el.cmd.value.length);
}

function submitCommand(text: string): void {
  const trimmed = text.trim();
  if (!trimmed) return;
  void sendCmd(trimmed);
  cmdHistoryIndex = -1;
  cmdHistoryDraft = "";
}

// ---------------------------------------------------------------- exports

async function saveExportFile(filename: string, content: string, mime: string): Promise<string> {
  if (bridge.isTauri) return bridge.exportFile(filename, content, settings.exportDir);
  const url = URL.createObjectURL(new Blob([content], { type: mime }));
  const anchor = document.createElement("a");
  anchor.href = url;
  anchor.download = filename;
  anchor.click();
  URL.revokeObjectURL(url);
  return filename;
}

async function exportCurveCsv(): Promise<ExportResult> {
  if (!chart || chart.sampleCount() === 0) return { ok: false, message: t("toast.curveEmpty") };
  const filename = `curve-${isoStamp()}.csv`;
  const points = chart.sampleCount();
  try {
    const saved = await saveExportFile(filename, chart.exportCsv(), "text/csv;charset=utf-8");
    logLine("sys", t("log.curveExported", { points, path: saved }));
    toast(t("toast.exported", { path: saved }));
    return { ok: true, message: t("toast.exportedFile", { name: filename }) };
  } catch (error) {
    const message = t("toast.exportFailed", { error: String(error) });
    logLine("err", message);
    return { ok: false, message };
  }
}

async function exportLogFile(): Promise<ExportResult> {
  const rows = [...el.log.querySelectorAll<HTMLElement>(".log-line")];
  if (rows.length === 0) return { ok: false, message: t("toast.logEmpty") };
  const lines = rows.map((row) => {
    const ts = Number(row.dataset.ts ?? 0) || Date.now();
    const kind = row.dataset.kind ?? "sys";
    const arrow = kind === "tx" ? "→" : kind === "rx" ? "←" : kind === "err" ? "!" : "·";
    const text = row.querySelector(".text")?.textContent ?? "";
    return `${fullTime(ts)} ${arrow} ${text}`;
  });
  const header = t("export.logHeader", { time: fullTime(Date.now()), count: lines.length });
  const content = `${header}\n\n${lines.join("\n")}\n`;
  const filename = `log-${isoStamp()}.txt`;
  try {
    const saved = await saveExportFile(filename, content, "text/plain;charset=utf-8");
    logLine("sys", t("log.logExported", { count: lines.length, path: saved }));
    toast(t("toast.exported", { path: saved }));
    return { ok: true, message: t("toast.exportedFile", { name: filename }) };
  } catch (error) {
    const message = t("toast.exportFailed", { error: String(error) });
    logLine("err", message);
    return { ok: false, message };
  }
}

// ---------------------------------------------------------------- recording

function isoStamp(d = new Date()): string {
  return `${d.getFullYear()}${pad2(d.getMonth() + 1)}${pad2(d.getDate())}-${pad2(d.getHours())}${pad2(d.getMinutes())}${pad2(d.getSeconds())}`;
}

function updateRecLabel(): void {
  if (!recordLines) return;
  const sec = Math.floor((Date.now() - recordStart) / 1000);
  el.recLabel.textContent = t("topbar.recordActive", { time: `${pad2(Math.floor(sec / 60))}:${pad2(sec % 60)}` });
}

function toggleRecord(): void {
  if (replay) {
    toast(t("toast.noRecordDuringReplay"));
    return;
  }
  if (!link.connected) {
    toast(t("toast.connectFirst"));
    return;
  }
  if (!recordLines) {
    recordLines = [];
    recordStart = Date.now();
    el.btnRecord.classList.add("recording");
    el.recLabel.textContent = t("topbar.recordActive", { time: "00:00" });
    recordTimer = window.setInterval(updateRecLabel, 500);
    logLine("sys", t("log.recordStarted"));
  } else {
    void stopRecord(true);
  }
}

async function stopRecord(save: boolean): Promise<void> {
  if (!recordLines) return;
  const lines = recordLines;
  recordLines = null;
  if (recordTimer !== null) {
    clearInterval(recordTimer);
    recordTimer = null;
  }
  el.btnRecord.classList.remove("recording");
  el.recLabel.textContent = t("topbar.record");
  if (!save || lines.length === 0) {
    logLine("sys", t("log.recordCancelled"));
    return;
  }
  const content = lines.map((l) => JSON.stringify(l)).join("\n") + "\n";
  const filename = `rec-${isoStamp()}.jsonl`;
  try {
    if (bridge.isTauri) {
      const savedPath = await bridge.saveRecording(filename, content, settings.exportDir);
      logLine("sys", t("log.recordSaved", { count: lines.length, path: savedPath }));
      toast(t("toast.savedPath", { path: savedPath }));
    } else {
      const url = URL.createObjectURL(new Blob([content], { type: "application/x-ndjson" }));
      const a = document.createElement("a");
      a.href = url;
      a.download = filename;
      a.click();
      URL.revokeObjectURL(url);
      logLine("sys", t("log.recordExported", { name: filename, count: lines.length }));
    }
  } catch (e) {
    logLine("err", t("log.recordSaveFailed", { error: String(e) }));
  }
}

function pushRecord(line: RecLine): void {
  if (recordLines) recordLines.push(line);
}

// ---------------------------------------------------------------- telemetry

function resetTelemetryState(): void {
  parser.reset();
  replyBuf = "";
  device.clear();
  resetLockState();
  telemetry.status = null;
  telemetry.attitude = null;
  telemetry.sync = null;
  telemetry.lastStatusTs = 0;
  telemetry.lastSyncTs = 0;
  telemetry.lastAttTs = 0;
  refQuat = null;
  chart?.clear();
  twin?.setStatus(null);
  twin?.setLedFrame(null);
  el.stStream.textContent = "— Hz";
  el.stState.textContent = "disabled";
  el.stState.className = "state-badge";
  el.stObject.textContent = "—";
  el.stFault.classList.add("hidden");
  el.stBlock.classList.add("hidden");
  el.stOpen.textContent = "--";
  el.stOpenBar.style.width = "0%";
  el.stForce.textContent = "--";
  el.stCurrent.textContent = "--";
  el.stBus.textContent = "--";
  el.stTemp.textContent = "--";
  el.attRoll.textContent = "--";
  el.attPitch.textContent = "--";
  el.attYaw.textContent = "--";
  el.attGyro.textContent = "gyro —";
  el.attFlags.textContent = "—";
  el.vpState.textContent = "DISABLED";
  el.vpOpen.textContent = "—";
}

function stateClass(state: number): string {
  if (state === 1) return "idle";
  if (state === 3 || state === 4) return "holding";
  if (state === 2 || state === 5) return "moving";
  if (state === 6) return "fault";
  return "disabled";
}

function flagsTag(flags: number): string {
  const parts: string[] = [];
  parts.push(flags & FLAG_CALIBRATED ? "CAL" : "cal-");
  parts.push(flags & FLAG_FOC_READY ? "FOC" : "foc-");
  parts.push(flags & FLAG_BLOCKED ? "BLK" : "blk-");
  parts.push(flags & FLAG_IMU_VALID ? "IMU" : "imu-");
  return parts.join(" ");
}

function applyStatus(frame: StatusFrame): void {
  const stateName = STATE_NAMES[frame.state] ?? `state${frame.state}`;
  const objectName = OBJECT_NAMES[frame.object] ?? `object${frame.object}`;
  el.stState.textContent = stateName;
  el.stState.className = `state-badge ${stateClass(frame.state)}`;
  el.stObject.textContent = objectName;

  if (frame.fault !== 0) {
    el.stFault.textContent = `FAULT 0x${frame.fault.toString(16).padStart(2, "0").toUpperCase()} ${FAULT_NAMES[frame.fault] ?? ""}`;
    el.stFault.classList.remove("hidden");
  } else {
    el.stFault.classList.add("hidden");
  }
  if (frame.block !== 0) {
    el.stBlock.textContent = `BLOCK ${BLOCK_NAMES[frame.block] ?? frame.block}`;
    el.stBlock.classList.remove("hidden");
  } else {
    el.stBlock.classList.add("hidden");
  }

  el.stOpen.textContent = frame.opening.toFixed(1);
  el.stOpenBar.style.width = `${Math.max(0, Math.min(100, frame.opening))}%`;
  el.stForce.textContent = frame.forceN.toFixed(2);
  el.stCurrent.textContent = String(Math.round(frame.currentA * 1000));
  el.stCurrent.parentElement?.classList.toggle("over", frame.currentA >= 1.0);
  el.stBus.textContent = frame.busV.toFixed(1);
  el.stTemp.textContent = frame.tempC.toFixed(1);
  el.attFlags.textContent = flagsTag(frame.flags);
  el.vpState.textContent = stateName.toUpperCase();
  el.vpOpen.textContent = t("viewport.opening", { value: frame.opening.toFixed(1) });
}

function quatFromAttitude(frame: { roll: number; pitch: number; yaw: number }): Quaternion {
  const d2r = Math.PI / 180;
  return new Quaternion().setFromEuler(new Euler(frame.roll * d2r, frame.pitch * d2r, frame.yaw * d2r, "ZYX"));
}

function fixedWidth(value: number, digits: number, width: number): string {
  const text = value.toFixed(digits);
  const normalized = Number(text) === 0 ? (0).toFixed(digits) : text;
  return normalized.padStart(width, " ");
}

function applyAttitude(frame: AttitudeFrame): void {
  const q = quatFromAttitude(frame);
  if (!refQuat) refQuat = q.clone();
  const delta = refQuat.clone().invert().multiply(q);
  const euler = new Euler().setFromQuaternion(delta, "ZYX");
  const r2d = 180 / Math.PI;
  el.attRoll.textContent = (euler.x * r2d).toFixed(1);
  el.attPitch.textContent = (euler.y * r2d).toFixed(1);
  el.attYaw.textContent = (euler.z * r2d).toFixed(1);
  const gyroFields = frame.gyroDps.map((value) => fixedWidth(value, 1, 6));
  el.attGyro.textContent = `gyro ${gyroFields[0]} / ${gyroFields[1]} / ${gyroFields[2]} °/s · |a| ${fixedWidth(frame.accelMag, 2, 5)} m/s²`;
  twin?.setAttitude({ roll: frame.roll, pitch: frame.pitch, yaw: frame.yaw });
}

function feedTelemetryHex(hex: string, tsUnix: number, chartPerf?: number): void {
  void tsUnix;
  const frames = parser.push(hexToBytes(hex));
  const nowPerf = chartPerf ?? performance.now();
  for (const frame of frames) {
    if (frame.kind === "status") {
      telemetry.status = frame;
      telemetry.lastStatusTs = nowPerf;
      applyStatus(frame);
      twin?.setStatus(frame);
      chart?.push(nowPerf, frame.opening, frame.forceN, frame.currentA);
    } else if (frame.kind === "attitude") {
      telemetry.attitude = frame;
      telemetry.lastAttTs = nowPerf;
      applyAttitude(frame);
    } else if (frame.kind === "led") {
      twin?.setLedFrame(frame);
    } else {
      telemetry.sync = frame;
      telemetry.lastSyncTs = nowPerf;
      el.stStream.textContent = `${frame.streamHz} Hz`;
    }
  }
}

// ---------------------------------------------------------------- channel lock

function resetLockState(): void {
  lock.locked = true;
  lock.lockoutUntil = 0;
  lock.message = "";
  lock.messageKind = "";
  el.pinInput.value = "";
}

function setLocked(value: boolean): void {
  if (lock.locked === value) {
    updateLockUI();
    return;
  }
  lock.locked = value;
  if (!value) {
    lock.lockoutUntil = 0;
    lock.message = "";
    lock.messageKind = "";
    el.pinInput.value = "";
  }
  updateLockUI();
  updateControlState();
}

function lockMessage(): string {
  if (!link.connected || replay) return "";
  if (!lock.locked) return t("lock.validThisConnection");
  if (lock.lockoutUntil > Date.now()) return t("lock.retryIn", { sec: Math.ceil((lock.lockoutUntil - Date.now()) / 1000) });
  if (lock.message) return lock.message;
  return "";
}

function updateLockUI(): void {
  const connected = link.connected && !replay;
  if (lock.lockoutUntil !== 0 && lock.lockoutUntil <= Date.now()) lock.lockoutUntil = 0;
  const lockedOut = lock.locked && lock.lockoutUntil > Date.now();
  el.lockBadge.textContent = t(lock.locked ? "lock.locked" : "lock.unlocked");
  el.lockBadge.className = `lock-badge ${lock.locked ? "locked" : "open"}`;
  el.lockChip.textContent = t(lock.locked ? "lock.locked" : "lock.unlocked");
  el.lockChip.className = `lock-chip ${lock.locked ? "locked" : "open"}${connected ? "" : " offline"}${replay ? " hidden" : ""}`;
  el.pinInput.classList.toggle("hidden", !lock.locked);
  el.btnUnlock.classList.toggle("hidden", !lock.locked);
  el.btnLock.classList.toggle("hidden", lock.locked);
  el.pinHelpWrap.classList.toggle("hidden", !lock.locked);
  el.pinInput.disabled = !connected;
  el.btnUnlock.disabled = !connected || lockedOut;
  el.btnLock.disabled = !connected;
  el.lockMsg.textContent = lockMessage();
  const kind = !lock.locked ? "dim" : lockedOut ? "warn" : lock.message ? lock.messageKind || "err" : "dim";
  el.lockMsg.className = `lock-msg ${kind}`;
}

function handleReplyLine(line: string): void {
  device.handleReply(line);
  if (line === "ok unlocked") {
    setLocked(false);
    logLine("sys", t("log.unlocked"));
    if (settings.autoStream && (telemetry.sync?.streamHz ?? -1) !== settings.streamHz) {
      void sendCmd(`#STREAM ${settings.streamHz}`, false);
    }
  } else if (line === "ok locked") {
    setLocked(true);
    logLine("sys", t("log.locked"));
  } else if (line === "error bad pin") {
    lock.message = t("lock.badPin");
    lock.messageKind = "err";
    updateLockUI();
    updateControlState();
  } else if (line === "error locked out") {
    lock.lockoutUntil = Date.now() + LOCKOUT_MS;
    updateLockUI();
    updateControlState();
  } else if (line === "error locked") {
    if (!lock.locked) setLocked(true);
    lock.message = t("lock.commandRejected");
    lock.messageKind = "err";
    updateLockUI();
    updateControlState();
  } else if (line.startsWith("ok proto=")) {
    // #INFO lock=0|1; firmware without the lock field predates the lock model.
    const m = /(?:^|\s)lock=([01])(?:\s|$)/.exec(line);
    setLocked(m ? m[1] === "1" : false);
  }
}

function submitUnlock(): void {
  if (!link.connected || replay) return;
  if (lock.lockoutUntil > Date.now()) return;
  const pin = el.pinInput.value.trim();
  if (!/^\d{6}$/.test(pin)) {
    lock.message = t("lock.enterPin");
    lock.messageKind = "err";
    updateLockUI();
    updateControlState();
    el.pinInput.focus();
    return;
  }
  lock.message = "";
  lock.messageKind = "";
  el.pinInput.value = "";
  void sendCmd(`!UNLOCK ${pin}`);
}

function handleReplyChunk(hex: string, tsUnix: number): void {
  pushRecord({ t: tsUnix, k: "reply", d: hex });
  const text = decoder.decode(hexToBytes(hex));
  replyBuf += text;
  let index: number;
  while ((index = replyBuf.indexOf("\n")) >= 0) {
    const line = replyBuf.slice(0, index).replace(/\r$/, "");
    replyBuf = replyBuf.slice(index + 1);
    if (!line.trim()) continue;
    logLine(line.startsWith("error") ? "err" : "rx", line, tsUnix);
    if (!replay) handleReplyLine(line);
  }
}

function handleTelemetryChunk(hex: string, tsUnix: number): void {
  pushRecord({ t: tsUnix, k: "telem", d: hex });
  feedTelemetryHex(hex, tsUnix);
}

function handleBleEvent(event: BleEvent): void {
  if (replay) return;
  if (event.kind === "reply" && event.data) {
    handleReplyChunk(event.data, event.ts);
  } else if (event.kind === "telemetry" && event.data) {
    handleTelemetryChunk(event.data, event.ts);
  } else if (event.kind === "disconnected") {
    const wasActive = markDisconnected();
    if (manualDisconnectFlag) {
      manualDisconnectFlag = false;
      if (wasActive) logLine("sys", t("log.disconnected"));
      return;
    }
    if (wasActive) {
      logLine("err", event.message ? t("log.connectionLostWith", { detail: event.message }) : t("log.connectionLost"));
      scheduleReconnect();
    }
  } else if (event.kind === "error") {
    logLine("err", t("log.bleError", { message: event.message ?? t("common.unknown") }));
  }
}

// ---------------------------------------------------------------- connection

function markDisconnected(): boolean {
  const wasActive = link.connected || link.connecting;
  link.connected = false;
  link.connecting = false;
  resetLockState();
  updateLockUI();
  if (recordLines) void stopRecord(true);
  return wasActive;
}

function cancelReconnect(): void {
  if (reconnectTimer !== null) {
    clearTimeout(reconnectTimer);
    reconnectTimer = null;
  }
}

function scheduleReconnect(): void {
  if (!link.address || !link.autoReconnect) return;
  cancelReconnect();
  reconnectAttempt += 1;
  if (reconnectAttempt > 10) {
    logLine("err", t("log.reconnectGaveUp"));
    reconnectAttempt = 0;
    return;
  }
  logLine("sys", t("log.reconnecting", { address: shortDeviceId(link.address ?? ""), attempt: reconnectAttempt }));
  reconnectTimer = window.setTimeout(() => {
    reconnectTimer = null;
    if (link.address) void connectTo(link.address, link.name, reconnectAttempt > 0);
  }, 1600);
}

async function connectTo(address: string, name: string | undefined, isRetry: boolean): Promise<void> {
  if (link.connecting) return;
  cancelReconnect();
  manualDisconnectFlag = false;
  link.connecting = true;
  updateConnUI();
  logLine("sys", t("log.connecting", { target: name || shortDeviceId(address) }));
  try {
    const info = await bridge.connect(address);
    resetTelemetryState();
    link.connected = true;
    link.connecting = false;
    link.address = address;
    const infoName = /name=([^\s]+)/.exec(info)?.[1];
    link.name = name || infoName || shortDeviceId(address);
    reconnectAttempt = 0;
    try {
      localStorage.setItem(LAST_KEY, JSON.stringify({ address, name: link.name, rssi: link.rssi }));
      localStorage.setItem(AUTO_KEY, link.autoReconnect ? "1" : "0");
    } catch {
      /* ignore */
    }
    logLine("sys", `${t("log.connected", { name: link.name, address: shortDeviceId(address) })}${info ? ` · ${info}` : ""}`);
    updateConnUI();
    // Handshake: identify, status, config snapshot.
    void sendCmd("#INFO", false);
    void sendCmd("#STATUS", false);
    void sendCmd("#CONFIG", false);
    void sendCmd("#LED", false);
    void sendCmd("#STREAM", false);
    window.setTimeout(() => {
      if (!link.connected || replay) return;
      if (telemetry.lastSyncTs === 0) {
        if (lock.locked) {
          logLine("sys", t("log.noTelemetryLocked", { hz: settings.streamHz }));
          return;
        }
        if (!settings.autoStream) return;
        logLine("sys", t("log.noTelemetryRequest", { hz: settings.streamHz }));
        void sendCmd(`#STREAM ${settings.streamHz}`, false);
      }
    }, 1600);
  } catch (e) {
    link.connected = false;
    link.connecting = false;
    const message = typeof e === "string" ? e : String(e);
    logLine("err", t("log.connectFailed", { message }));
    if (!isRetry) toast(t("log.connectFailed", { message }));
    updateConnUI();
    if (isRetry) scheduleReconnect();
  }
}

async function manualDisconnect(): Promise<void> {
  cancelReconnect();
  reconnectAttempt = 0;
  manualDisconnectFlag = true;
  try {
    await bridge.disconnect();
  } catch (e) {
    logLine("err", t("log.disconnectFailed", { error: String(e) }));
  }
  const was = markDisconnected();
  if (was && manualDisconnectFlag) {
    manualDisconnectFlag = false;
    logLine("sys", t("log.disconnected"));
  }
  updateConnUI();
}

async function sendCmd(raw: string, recordHistory = true): Promise<void> {
  const text = raw.trim();
  if (!text) return;
  if (replay) {
    toast(t("toast.noSendDuringReplay"));
    return;
  }
  if (!link.connected) {
    toast(t("toast.notConnected"));
    return;
  }
  // Never echo the PIN into the visible log or the JSONL recording.
  const masked = text.replace(/^!UNLOCK\s+\S+/i, "!UNLOCK ••••••");
  if (recordHistory) {
    cmdHistory = pushHistory(cmdHistory, text);
    saveHistory(cmdHistory);
  }
  logLine("tx", masked);
  pushRecord({ t: Date.now(), k: "cmd", s: masked });
  try {
    await bridge.write(text);
  } catch (e) {
    logLine("err", t("log.sendFailed", { error: String(e) }));
  }
}

function confirmDialog(title: string, text: string, onOk: () => void): void {
  el.confirmTitle.textContent = title;
  el.confirmText.textContent = text;
  const handler = (): void => {
    el.confirmOk.removeEventListener("click", handler);
    el.dlgConfirm.close();
    onOk();
  };
  const closeHandler = (): void => {
    el.confirmOk.removeEventListener("click", handler);
  };
  el.dlgConfirm.addEventListener("close", closeHandler, { once: true });
  el.confirmOk.addEventListener("click", handler);
  el.dlgConfirm.showModal();
}

// ---------------------------------------------------------------- UI updates

function updateConnUI(): void {
  el.connDot.className = "dot";
  if (link.connected) el.connDot.classList.add("on");
  else if (link.connecting) el.connDot.classList.add("busy");

  if (link.connected) {
    el.connName.textContent = link.name || link.address || t("topbar.connected");
    el.connSub.textContent = `${shortDeviceId(link.address ?? "")}${link.rssi !== null ? ` · RSSI ${link.rssi} dBm` : ""}`;
    el.btnConnect.textContent = t("topbar.disconnect");
  } else if (link.connecting) {
    el.connName.textContent = t("topbar.connecting");
    el.connSub.textContent = link.address ? shortDeviceId(link.address) : "—";
    el.btnConnect.textContent = t("topbar.connecting");
  } else {
    el.connName.textContent = t("topbar.disconnected");
    el.connSub.textContent = t(bridge.isTauri ? "topbar.connHintTauri" : "topbar.connHintBrowser");
    el.btnConnect.textContent = t("topbar.connect");
  }
  el.btnConnect.disabled = link.connecting;
  updateLockUI();
}

function syncPlayButton(): void {
  el.btnPlay.textContent = t(replay ? "topbar.stopReplay" : "topbar.replay");
}

function refreshDynamicText(): void {
  updateChartTitle();
  updateReplayDirHint();
  renderQuickCommands();
  updateConnUI();
  updateLockUI();
  updateControlState();
  updateReplayToggle();
  syncPlayButton();
  if (recordLines) updateRecLabel();
  el.chartRange.textContent = "";
}

function updateControlState(): void {
  const live = link.connected && !replay;
  const status = telemetry.status;
  const moving = status !== null && (status.state === 2 || status.state === 5);
  const faulted = status !== null && (status.state === 6 || status.fault !== 0);
  const busLow = status !== null && status.busV < 10.0;
  const block = status?.block ?? 0;
  const calibrated = status !== null ? (status.flags & FLAG_CALIBRATED) !== 0 && (status.flags & FLAG_FOC_READY) !== 0 : false;
  const bridgeOff = status !== null && status.state === 0;
  const locked = lock.locked;

  el.btnGrip.disabled = !live || locked || moving || bridgeOff;
  el.btnRelease.disabled = !live || locked || moving || bridgeOff;
  el.btnMove.disabled = !live || locked || moving || bridgeOff;
  el.btnStart.disabled = !live || locked || moving;
  el.btnFoc.disabled = !live || locked || moving || busLow;
  el.btnCal.disabled = !live || locked || moving || busLow;
  el.btnStop.disabled = !live;
  el.cmd.disabled = !link.connected || !!replay;
  el.btnSend.disabled = !link.connected || !!replay;
  updateQuickDisabled();
  el.ctrlMode.textContent = t(replay ? "control.modeReplay" : "control.modeLive");

  let note = "";
  let cls = "";
  if (replay) {
    note = t("control.note.replay");
  } else if (!link.connected) {
    note = t("control.note.disconnected");
  } else if (locked) {
    const outMs = lock.lockoutUntil - Date.now();
    note = outMs > 0 ? t("control.note.lockedOut", { sec: Math.ceil(outMs / 1000) }) : t("control.note.locked");
    cls = "warn";
  } else if (!status) {
    note = t("control.note.waiting");
    cls = "warn";
  } else if (faulted) {
    note = t("control.note.fault", { name: FAULT_NAMES[status.fault] ?? "0x" + status.fault.toString(16) });
    cls = "err";
  } else if (moving) {
    note = t("control.note.moving");
    cls = "warn";
  } else if (block !== 0) {
    const blockName = BLOCK_NAMES[block] ?? String(block);
    note = block === 5 ? t("control.note.blockedNotCal", { name: blockName }) : t("control.note.blocked", { name: blockName });
    cls = "warn";
  } else if (busLow) {
    note = t("control.note.busLow");
    cls = "warn";
  } else if (!calibrated) {
    note = t("control.note.notCalibrated");
    cls = "warn";
  } else if (bridgeOff) {
    note = t("control.note.bridgeOff");
    cls = "warn";
  } else {
    note = t("control.note.ready", { hz: telemetry.sync?.streamHz ?? "—", bus: status.busV.toFixed(1) });
  }
  el.ctrlNote.textContent = note;
  el.ctrlNote.className = `ctrl-note ${cls}`;
}

function tick(): void {
  const now = performance.now();
  let staleNow = false;
  let badge = "";
  if (replay) {
    staleNow = false;
  } else if (link.connected) {
    const statusStale = telemetry.lastStatusTs === 0 || now - telemetry.lastStatusTs > 300;
    const syncStale = telemetry.lastSyncTs !== 0 && now - telemetry.lastSyncTs > 2000;
    staleNow = statusStale || syncStale;
    if (staleNow) badge = t(telemetry.lastStatusTs === 0 ? "stale.waiting" : "stale.frozen");
  } else {
    staleNow = true;
  }
  stale = staleNow;
  el.viewport.classList.toggle("stale", link.connected && staleNow && !replay);
  el.viewport.classList.toggle("disconnected", !link.connected && !replay);
  if (badge) {
    el.staleBadge.textContent = badge;
    el.staleBadge.classList.remove("hidden");
    el.staleBadge.classList.toggle("warn", telemetry.lastStatusTs === 0);
  } else {
    el.staleBadge.classList.add("hidden");
  }
  const ranges = chart?.ranges();
  if (ranges) {
    const parts: string[] = [t("chart.range.full")];
    if (ranges.open) parts.push(t("chart.range.open"));
    if (ranges.force) parts.push(t("chart.range.force", { max: ranges.forceN }));
    if (ranges.current) parts.push(t("chart.range.current", { max: ranges.currentMa }));
    const text = parts.join(" · ");
    if (el.chartRange.textContent !== text) el.chartRange.textContent = text;
  }
  updateLockUI();
  updateControlState();
  if (replay) updateReplayStrip();
  settingsPanel?.handleTick();
}

// ---------------------------------------------------------------- playback

function parseRecFile(text: string): RecLine[] {
  const lines: RecLine[] = [];
  for (const raw of text.split(/\r?\n/)) {
    const trimmed = raw.trim();
    if (!trimmed) continue;
    try {
      const obj = JSON.parse(trimmed) as Partial<RecLine>;
      if (typeof obj.t !== "number" || typeof obj.k !== "string") continue;
      if (obj.k === "telem" || obj.k === "reply") {
        if (typeof obj.d === "string") lines.push({ t: obj.t, k: obj.k, d: obj.d });
      } else if (obj.k === "cmd") {
        if (typeof obj.s === "string") lines.push({ t: obj.t, k: "cmd", s: obj.s });
      }
    } catch {
      /* skip malformed line */
    }
  }
  lines.sort((a, b) => a.t - b.t);
  return lines;
}

function applyReplayLine(line: RecLine): void {
  if (line.k === "telem" && line.d) {
    feedTelemetryHex(line.d, line.t);
  } else if (line.k === "reply" && line.d) {
    handleReplyChunk(line.d, line.t);
  } else if (line.k === "cmd" && line.s) {
    logLine("tx", line.s, line.t);
  }
}

function replayTotalMs(): number {
  const r = replay;
  if (!r || r.lines.length === 0) return 0;
  return Math.max(0, r.lines[r.lines.length - 1]!.t - r.baseT);
}

function replayMediaMs(): number {
  const r = replay;
  if (!r) return 0;
  if (r.paused) return r.pausedMedia;
  return clamp((performance.now() - r.startedAt) * r.speed, 0, replayTotalMs());
}

function clockText(ms: number): string {
  const total = Math.max(0, Math.floor(ms / 1000));
  return `${pad2(Math.floor(total / 60))}:${pad2(total % 60)}`;
}

function syncReplaySpeedUI(): void {
  for (const btn of el.rpSpeeds.querySelectorAll<HTMLButtonElement>("button")) {
    const active = replay !== null && Math.abs(Number(btn.dataset.value) - replay.speed) < 1e-9;
    btn.classList.toggle("active", active);
    btn.setAttribute("aria-checked", String(active));
  }
}

function updateReplayToggle(): void {
  const paused = replay?.paused ?? false;
  el.rpIconPause.classList.toggle("hidden", paused);
  el.rpIconPlay.classList.toggle("hidden", !paused);
  const toggleLabel = t(paused ? "replay.resume" : "replay.pause");
  el.rpToggle.setAttribute("aria-label", toggleLabel);
  el.rpToggle.title = toggleLabel;
}

function updateReplayStrip(force = false): void {
  const r = replay;
  if (!r) return;
  const totalMs = replayTotalMs();
  const media = replayMediaMs();
  if (force || !replayDragging) {
    el.rpProgress.value = totalMs > 0 ? String(Math.round((media / totalMs) * 1000)) : "0";
    el.rpTime.textContent = clockText(media);
  }
  el.rpTotal.textContent = clockText(totalMs);
}

function scheduleNextReplay(): void {
  if (!replay || replay.paused) return;
  const r = replay;
  if (r.idx >= r.lines.length) {
    finishReplay();
    return;
  }
  const line = r.lines[r.idx]!;
  const due = r.startedAt + (line.t - r.baseT) / r.speed;
  const delay = Math.max(0, due - performance.now());
  r.timer = window.setTimeout(() => {
    if (!replay || replay !== r) return;
    r.timer = null;
    r.idx += 1;
    applyReplayLine(line);
    if (r.idx >= r.lines.length) finishReplay();
    else scheduleNextReplay();
  }, delay);
}

function startReplay(lines: RecLine[], name: string, speed: number): void {
  if (link.connected) {
    toast(t("toast.disconnectBeforeReplay"));
    return;
  }
  stopReplay(false);
  if (lines.length === 0) {
    toast(t("toast.replayEmpty"));
    return;
  }
  resetTelemetryState();
  replay = {
    lines,
    idx: 0,
    baseT: lines[0]!.t,
    speed,
    startedAt: performance.now(),
    timer: null,
    name,
    paused: false,
    pausedMedia: 0,
  };
  el.replayBadge.classList.remove("hidden");
  el.replaySpeed.textContent = `${speed}×`;
  el.btnPlay.textContent = t("topbar.stopReplay");
  el.btnRecord.disabled = true;
  el.replayStrip.classList.remove("hidden");
  updateReplayToggle();
  syncReplaySpeedUI();
  updateReplayStrip(true);
  logLine("sys", t("log.replayStarted", { name, count: lines.length, speed }));
  scheduleNextReplay();
}

function finishReplay(): void {
  if (!replay) return;
  logLine("sys", t("log.replayFinished"));
  stopReplay(false);
}

function stopReplay(showLog: boolean): void {
  if (!replay) return;
  if (replay.timer !== null) clearTimeout(replay.timer);
  replay = null;
  replayDragging = false;
  el.replayBadge.classList.add("hidden");
  el.replayStrip.classList.add("hidden");
  el.btnPlay.textContent = t("topbar.replay");
  el.btnRecord.disabled = false;
  if (showLog) {
    logLine("sys", t("log.replayStopped"));
    resetTelemetryState();
  }
  updateConnUI();
  updateControlState();
}

function changeReplaySpeed(speed: number): void {
  const r = replay;
  if (!r) return;
  const media = replayMediaMs();
  r.speed = speed;
  r.pausedMedia = media;
  if (!r.paused) {
    r.startedAt = performance.now() - media / speed;
    if (r.timer !== null) clearTimeout(r.timer);
    r.timer = null;
    scheduleNextReplay();
  }
  el.replaySpeed.textContent = `${speed}×`;
  el.replaySpeedSel.value = String(speed);
  syncReplaySpeedUI();
  updateReplayStrip(true);
}

function toggleReplayPause(): void {
  const r = replay;
  if (!r) return;
  if (!r.paused) {
    r.pausedMedia = replayMediaMs();
    r.paused = true;
    if (r.timer !== null) {
      clearTimeout(r.timer);
      r.timer = null;
    }
    logLine("sys", t("log.replayPaused"));
  } else {
    r.paused = false;
    r.startedAt = performance.now() - r.pausedMedia / r.speed;
    logLine("sys", t("log.replayResumed"));
    scheduleNextReplay();
  }
  updateReplayToggle();
  updateReplayStrip(true);
}

// Rebuild the offline state as of media time targetT: clear everything, replay
// commands/replies and only the telemetry inside the chart window, mapped onto
// a synthetic "now" timeline so the curve fills the chart immediately.
function rebuildReplayTo(targetT: number): void {
  const r = replay;
  if (!r) return;
  resetTelemetryState();
  el.log.innerHTML = "";
  const nowPerf = performance.now();
  const windowMs = settings.chartWindowSec * 1000;
  const cutoff = targetT - windowMs - 1000;
  chart?.beginBatch();
  for (const line of r.lines) {
    if (line.t > targetT) break;
    if (line.k === "cmd") {
      if (line.s) logLine("tx", line.s, line.t);
    } else if (line.k === "reply") {
      if (line.d) handleReplyChunk(line.d, line.t);
    } else if (line.k === "telem" && line.d && line.t >= cutoff) {
      feedTelemetryHex(line.d, line.t, nowPerf - (targetT - line.t));
    }
  }
  chart?.endBatch();
}

function seekReplayMedia(mediaMs: number): void {
  const r = replay;
  if (!r) return;
  const target = clamp(mediaMs, 0, replayTotalMs());
  if (r.timer !== null) {
    clearTimeout(r.timer);
    r.timer = null;
  }
  const targetT = r.baseT + target;
  rebuildReplayTo(targetT);
  let nextIdx = r.lines.length;
  for (let i = 0; i < r.lines.length; i++) {
    if (r.lines[i]!.t > targetT) {
      nextIdx = i;
      break;
    }
  }
  r.idx = nextIdx;
  r.pausedMedia = target;
  r.startedAt = performance.now() - (r.paused ? 0 : target / r.speed);
  logLine("sys", t("log.replaySeeked", { time: clockText(target) }));
  updateReplayStrip(true);
  if (!r.paused) scheduleNextReplay();
}

// ---------------------------------------------------------------- dialogs

function emptyDevNode(text: string): HTMLDivElement {
  const node = document.createElement("div");
  node.className = "dev-empty";
  node.textContent = text;
  return node;
}

async function runScan(): Promise<void> {
  el.devList.innerHTML = "";
  el.scanStatus.textContent = t("dialog.connect.scanningNow");
  el.btnRescan.disabled = true;
  try {
    const devices = await bridge.scan();
    renderDevices(devices);
  } catch (e) {
    el.scanStatus.textContent = t("dialog.connect.scanFailed", { error: String(e) });
    logLine("err", t("dialog.connect.scanFailed", { error: String(e) }));
    el.devList.innerHTML = "";
    el.devList.appendChild(emptyDevNode(t("dialog.connect.btOff")));
  } finally {
    el.btnRescan.disabled = false;
  }
}

function renderDevices(devices: DeviceInfo[]): void {
  el.devList.innerHTML = "";
  const sorted = [...devices].sort((a, b) => (b.rssi ?? -127) - (a.rssi ?? -127));
  if (sorted.length === 0) {
    el.scanStatus.textContent = t("dialog.connect.noneFound");
    el.devList.appendChild(emptyDevNode(t("dialog.connect.empty")));
    return;
  }
  el.scanStatus.textContent = t("dialog.connect.found", { count: sorted.length });
  for (const device of sorted) {
    const item = document.createElement("div");
    item.className = "dev-item";
    const left = document.createElement("div");
    const n = document.createElement("div");
    n.className = "n";
    n.textContent = device.name;
    const a = document.createElement("div");
    a.className = "a";
    a.textContent = shortDeviceId(device.address);
    left.append(n, a);
    const r = document.createElement("div");
    r.className = "r";
    r.textContent = device.rssi !== null ? `${device.rssi} dBm` : "—";
    item.append(left, r);
    item.addEventListener("click", () => {
      el.dlgConnect.close();
      link.rssi = device.rssi;
      void connectTo(device.address, device.name, false);
    });
    el.devList.appendChild(item);
  }
}

// ---------------------------------------------------------------- layout splitters

const LAYOUT = {
  split: 7,
  topbar: 56,
  logMin: 132,
  logMaxCap: 440,
  logMaxFrac: 0.46,
  logDefault: 186,
  panelMin: 320,
  panelMaxCap: 560,
  panelMaxFrac: 0.42,
  panelDefault: 400,
};
const LAYOUT_KEY = "easypicker.ui.layout";

const layout = { panelW: LAYOUT.panelDefault, logH: LAYOUT.logDefault };

function clamp(value: number, lo: number, hi: number): number {
  return Math.min(hi, Math.max(lo, value));
}

// The log may take at most ~46 % of the workspace so the 3D viewport keeps the
// majority of the page; bounds shrink gracefully on small windows.
function logBounds(): [number, number] {
  const appH = el.app.clientHeight || window.innerHeight;
  const avail = Math.max(0, appH - LAYOUT.topbar - LAYOUT.split);
  const min = Math.min(LAYOUT.logMin, Math.max(60, Math.floor(avail * 0.3)));
  const max = Math.max(min, Math.min(LAYOUT.logMaxCap, Math.floor(avail * LAYOUT.logMaxFrac)));
  return [min, max];
}

// Sidebar range: 320–560 px, capped at 42 % of the width so the 3D viewport
// always stays wider than the panel.
function panelBounds(): [number, number] {
  const appW = el.app.clientWidth || window.innerWidth;
  const avail = Math.max(0, appW - LAYOUT.split);
  const min = Math.min(LAYOUT.panelMin, Math.max(260, Math.floor(avail * 0.36)));
  const max = Math.max(min, Math.min(LAYOUT.panelMaxCap, Math.floor(avail * LAYOUT.panelMaxFrac)));
  return [min, max];
}

function applyLayout(): void {
  const [pMin, pMax] = panelBounds();
  const [lMin, lMax] = logBounds();
  layout.panelW = Math.round(clamp(layout.panelW, pMin, pMax));
  layout.logH = Math.round(clamp(layout.logH, lMin, lMax));
  el.app.style.setProperty("--panel-w", `${layout.panelW}px`);
  el.app.style.setProperty("--log-h", `${layout.logH}px`);
  el.splitRight.setAttribute("aria-valuemin", String(pMin));
  el.splitRight.setAttribute("aria-valuemax", String(pMax));
  el.splitRight.setAttribute("aria-valuenow", String(layout.panelW));
  el.splitLog.setAttribute("aria-valuemin", String(lMin));
  el.splitLog.setAttribute("aria-valuemax", String(lMax));
  el.splitLog.setAttribute("aria-valuenow", String(layout.logH));
  settingsPanel?.onLayoutChange();
}

function saveLayout(): void {
  try {
    localStorage.setItem(LAYOUT_KEY, JSON.stringify(layout));
  } catch {
    /* ignore quota / privacy mode */
  }
}

function loadLayout(): void {
  try {
    const raw = localStorage.getItem(LAYOUT_KEY);
    if (!raw) return;
    const saved = JSON.parse(raw) as Partial<typeof layout>;
    if (typeof saved.panelW === "number" && Number.isFinite(saved.panelW)) layout.panelW = saved.panelW;
    if (typeof saved.logH === "number" && Number.isFinite(saved.logH)) layout.logH = saved.logH;
  } catch {
    /* ignore corrupt preferences */
  }
}

function bindSplitter(
  handle: HTMLElement,
  axis: "col" | "row",
  read: () => number,
  write: (value: number) => void,
  bounds: () => [number, number],
  reset: () => void,
): void {
  const posOf = (e: PointerEvent | MouseEvent): number => (axis === "col" ? e.clientX : e.clientY);
  const cls = axis === "col" ? "resizing-col" : "resizing-row";
  let drag: { start: number; base: number } | null = null;

  const finish = (): void => {
    if (!drag) return;
    drag = null;
    handle.classList.remove("dragging");
    document.body.classList.remove(cls);
    saveLayout();
  };

  handle.addEventListener("pointerdown", (e) => {
    if (e.button !== 0) return;
    e.preventDefault();
    const [lo, hi] = bounds();
    drag = { start: posOf(e), base: clamp(read(), lo, hi) };
    try {
      handle.setPointerCapture(e.pointerId);
    } catch {
      /* capture unsupported */
    }
    handle.classList.add("dragging");
    document.body.classList.add(cls);
    // No .focus() here: pointer-driven focus would leave :focus-visible lit up
    // after the drag. Keyboard users reach the handle with Tab.
  });
  handle.addEventListener("pointermove", (e) => {
    if (!drag) return;
    const [lo, hi] = bounds();
    // Dragging left/up grows the panel/log, dragging right/down shrinks it.
    const delta = drag.start - posOf(e);
    write(clamp(drag.base + delta, lo, hi));
  });
  handle.addEventListener("pointerup", finish);
  handle.addEventListener("pointercancel", finish);
  handle.addEventListener("lostpointercapture", finish);

  handle.addEventListener("keydown", (e) => {
    const [lo, hi] = bounds();
    const cur = clamp(read(), lo, hi);
    const stepPx = e.shiftKey ? 48 : 16;
    let next: number | null = null;
    if (axis === "col") {
      if (e.key === "ArrowLeft") next = cur + stepPx;
      else if (e.key === "ArrowRight") next = cur - stepPx;
    } else {
      if (e.key === "ArrowUp") next = cur + stepPx;
      else if (e.key === "ArrowDown") next = cur - stepPx;
    }
    if (e.key === "Home") next = lo;
    else if (e.key === "End") next = hi;
    if (next === null) return;
    e.preventDefault();
    write(clamp(next, lo, hi));
    saveLayout();
  });

  handle.addEventListener("dblclick", () => {
    reset();
    saveLayout();
  });
}

function initLayout(): void {
  loadLayout();
  applyLayout();
  bindSplitter(
    el.splitRight,
    "col",
    () => layout.panelW,
    (v) => {
      layout.panelW = v;
      applyLayout();
    },
    panelBounds,
    () => {
      layout.panelW = LAYOUT.panelDefault;
      applyLayout();
    },
  );
  bindSplitter(
    el.splitLog,
    "row",
    () => layout.logH,
    (v) => {
      layout.logH = v;
      applyLayout();
    },
    logBounds,
    () => {
      layout.logH = LAYOUT.logDefault;
      applyLayout();
    },
  );
  window.addEventListener("resize", () => applyLayout());
}

// ---------------------------------------------------------------- steppers

function stepNumberInput(input: HTMLInputElement, dir: number): void {
  if (input.disabled) return;
  const min = input.min !== "" ? Number(input.min) : -Infinity;
  const max = input.max !== "" ? Number(input.max) : Infinity;
  const stepAttr = input.step && input.step !== "any" ? input.step : "1";
  const step = Number(stepAttr) || 1;
  const decimals = (stepAttr.split(".")[1] ?? "").length;
  const current = input.value.trim() === "" ? NaN : Number(input.value);
  let next: number;
  if (!Number.isFinite(current)) {
    next = Number.isFinite(min) ? min : 0;
  } else {
    next = current + dir * step;
  }
  next = clamp(next, min, max);
  next = Number(next.toFixed(decimals));
  input.value = String(next);
  input.dispatchEvent(new Event("input", { bubbles: true }));
  input.dispatchEvent(new Event("change", { bubbles: true }));
}

function bindStepper(btn: HTMLButtonElement): void {
  const input = document.getElementById(btn.dataset.stepFor ?? "") as HTMLInputElement | null;
  if (!input) return;
  const dir = Number(btn.dataset.dir) || 1;
  let delayTimer = 0;
  let repeatTimer = 0;
  const stop = (): void => {
    if (delayTimer) clearTimeout(delayTimer);
    if (repeatTimer) clearInterval(repeatTimer);
    delayTimer = 0;
    repeatTimer = 0;
  };
  btn.addEventListener("pointerdown", (e) => {
    if (e.button !== 0) return;
    e.preventDefault();
    stop();
    stepNumberInput(input, dir);
    delayTimer = window.setTimeout(() => {
      repeatTimer = window.setInterval(() => stepNumberInput(input, dir), 70);
    }, 380);
  });
  btn.addEventListener("pointerup", stop);
  btn.addEventListener("pointerleave", stop);
  btn.addEventListener("pointercancel", stop);
  btn.addEventListener("blur", stop);
  // Keyboard activation (Enter / Space) fires click with detail === 0.
  btn.addEventListener("click", (e) => {
    if (e.detail === 0) stepNumberInput(input, dir);
  });
}

// ---------------------------------------------------------------- 3D view presets

const viewButtons = [...document.querySelectorAll<HTMLButtonElement>(".vp-view")];

function clearViewPreset(): void {
  for (const btn of viewButtons) {
    btn.classList.remove("active");
    btn.setAttribute("aria-checked", "false");
  }
}

function selectViewPreset(preset: TwinViewPreset): void {
  for (const btn of viewButtons) {
    const on = btn.dataset.view === preset;
    btn.classList.toggle("active", on);
    btn.setAttribute("aria-checked", String(on));
  }
  twin?.setViewPreset(preset);
}

function setTwinPreview(active: boolean): void {
  if (active) {
    if (el.twinHost.parentElement !== el.skinPreviewStage) el.skinPreviewStage.appendChild(el.twinHost);
  } else if (el.twinHost.parentElement !== el.viewport) {
    el.viewport.prepend(el.twinHost);
  }
  el.skinPreviewEmpty.classList.toggle("hidden", twin !== null);
}

// ---------------------------------------------------------------- wires

function dismissBootScreen(): void {
  const boot = document.getElementById("boot-screen");
  if (!boot) return;
  boot.classList.add("done");
  window.setTimeout(() => boot.remove(), 380);
}

async function boot(): Promise<void> {
  setLocale(resolveLocale(settings.language));
  applyDomI18n(document);
  initSettings();
  void bridge.setWindowTheme(resolveTheme()).catch(() => undefined);
  onSettingsChange((changed, themeChanged) => {
    if (changed.includes("language")) setLocale(resolveLocale(settings.language));
    if (themeChanged) {
      const resolved = resolveTheme();
      chart?.refreshTheme();
      twin?.setTheme(resolved);
      void bridge.setWindowTheme(resolved).catch(() => undefined);
    }
    if (changed.includes("logMaxLines") || changed.includes("logShowTime")) applyLogSettings();
    if (changed.includes("chartWindowSec")) {
      chart?.setWindow(settings.chartWindowSec);
      updateChartTitle();
    }
    const visualKeys: (keyof Settings)[] = ["chartOpen", "chartForce", "chartCurrent", "showGrid", "showGlow"];
    if (changed.some((key) => visualKeys.includes(key))) applyVisualSettings();
    if (changed.includes("autoReconnect")) {
      link.autoReconnect = settings.autoReconnect;
      el.optAutoConn.checked = settings.autoReconnect;
      if (!settings.autoReconnect) cancelReconnect();
    }
    if (changed.includes("exportDir")) updateReplayDirHint();
    if (changed.includes("skinColors")) twin?.setSkin(settings.skinColors);
    if (changed.includes("streamHz") && settings.autoStream && link.connected && !lock.locked && !replay) {
      void sendCmd(`#STREAM ${settings.streamHz}`, false);
    }
  });
  try {
    chart = new StripChart(el.chart);
    chart.setWindow(settings.chartWindowSec);
    updateChartTitle();
  } catch (e) {
    logLine("err", t("log.chartInitFailed", { error: String(e) }));
  }
  try {
    twin = await createTwin(el.twinHost, {
      onHoverPart: (label, clientX, clientY) => {
        if (!label || el.twinHost.parentElement !== el.viewport) {
          el.twinTip.classList.add("hidden");
          return;
        }
        const rect = el.viewport.getBoundingClientRect();
        el.twinTip.textContent = label;
        el.twinTip.style.left = `${Math.round(clientX - rect.left)}px`;
        el.twinTip.style.top = `${Math.round(clientY - rect.top)}px`;
        el.twinTip.classList.remove("hidden");
      },
      onOrbitStart: () => clearViewPreset(),
      onSelectPart: (part) => settingsPanel?.openSkinPart(part),
    });
    twin.setSkin(settings.skinColors);
    el.twinLoading.classList.add("hidden");
  } catch (e) {
    el.twinLoading.textContent = t("viewport.modelLoadFailed", { error: String(e) });
    el.twinLoading.classList.add("error");
    logLine("err", t("viewport.modelLoadFailed", { error: String(e) }));
  }
  resetTelemetryState();
  updateConnUI();
  updateControlState();
  updateReplayDirHint();
  initLayout();
  settingsPanel = initSettingsPanel({
    layout: {
      get: () => ({ panelW: layout.panelW, logH: layout.logH }),
      bounds: () => {
        const [panelMin, panelMax] = panelBounds();
        const [logMin, logMax] = logBounds();
        return { panelMin, panelMax, logMin, logMax };
      },
      setPanelW: (value) => {
        layout.panelW = value;
        applyLayout();
        saveLayout();
      },
      setLogH: (value) => {
        layout.logH = value;
        applyLayout();
        saveLayout();
      },
      reset: () => {
        layout.panelW = LAYOUT.panelDefault;
        layout.logH = LAYOUT.logDefault;
        applyLayout();
        saveLayout();
      },
    },
    device,
    lastDeviceLabel: () => {
      try {
        const raw = localStorage.getItem(LAST_KEY);
        if (!raw) return "";
        const saved = JSON.parse(raw) as { address?: string; name?: string };
        if (!saved.address) return "";
        return saved.name ? `${saved.name} · ${shortDeviceId(saved.address)}` : shortDeviceId(saved.address);
      } catch {
        return "";
      }
    },
    forgetLastDevice: () => {
      try {
        localStorage.removeItem(LAST_KEY);
      } catch {
        /* ignore */
      }
      toast(t("toast.forgotDevice"));
      settingsPanel?.syncSettingsUI();
    },
    exportLog: () => exportLogFile(),
    exportCurveCsv: () => exportCurveCsv(),
    canPickExportDir: bridge.isTauri,
    pickExportDir: (current) => bridge.pickDirectory(t("dialog.pickExportDir"), current),
    showTwinPreview: (active) => setTwinPreview(active),
    toast,
    confirm: (title, text, onOk) => confirmDialog(title, text, onOk),
    focusUnlock: () => {
      const dlg = document.getElementById("dlg-settings") as HTMLDialogElement | null;
      if (dlg?.open) dlg.close();
      const panelEl = document.querySelector<HTMLElement>(".panel");
      panelEl?.scrollTo({ top: panelEl.scrollHeight, behavior: "smooth" });
      if (link.connected && !replay && lock.locked) el.pinInput.focus();
    },
  });
  for (const stepBtn of document.querySelectorAll<HTMLButtonElement>(".step-btn")) {
    bindStepper(stepBtn);
  }
  renderQuickCommands();
  applyLogSettings();
  applyVisualSettings();
  onLocaleChange(() => {
    applyDomI18n(document);
    refreshDynamicText();
    settingsPanel?.refreshLanguage();
  });
  window.addEventListener("languagechange", () => {
    if (settings.language === "system") setLocale(resolveLocale("system"));
  });
  (window as unknown as Record<string, unknown>).__appDebug = {
    get chart() {
      return chart;
    },
    get replay() {
      return replay;
    },
    link,
  };
  tick();
  setInterval(tick, 100);
  dismissBootScreen();

  logLine("sys", t("log.ready"));
  if (!bridge.isTauri) {
    logLine("sys", t("log.browserPreview"));
  }

  await bridge.onEvent(handleBleEvent);

  // UI events ------------------------------------------------------------
  el.btnConnect.addEventListener("click", () => {
    if (link.connected || link.connecting) {
      if (replay) stopReplay(true);
      void manualDisconnect();
      return;
    }
    el.optAutoConn.checked = link.autoReconnect;
    el.dlgConnect.showModal();
    void runScan();
  });
  el.btnRescan.addEventListener("click", () => void runScan());
  el.optAutoConn.addEventListener("change", () => {
    if (el.optAutoConn.checked !== settings.autoReconnect) updateSettings({ autoReconnect: el.optAutoConn.checked });
  });

  for (const closeBtn of document.querySelectorAll<HTMLButtonElement>('[data-close]:not([data-close="dlg-settings"])')) {
    closeBtn.addEventListener("click", () => {
      const target = closeBtn.dataset.close;
      if (target) (document.getElementById(target) as HTMLDialogElement | null)?.close();
    });
  }

  el.btnStop.addEventListener("click", () => void sendCmd("!STOP"));
  el.cmd.addEventListener("keydown", (event) => {
    if (event.key === "Enter") {
      event.preventDefault();
      submitCommand(el.cmd.value);
      el.cmd.value = "";
      return;
    }
    if (event.key === "ArrowUp") {
      event.preventDefault();
      browseHistory(-1);
      return;
    }
    if (event.key === "ArrowDown") {
      event.preventDefault();
      browseHistory(1);
      return;
    }
    if (event.key === "Escape" && cmdHistoryIndex !== -1) {
      event.preventDefault();
      cmdHistoryIndex = -1;
      el.cmd.value = cmdHistoryDraft;
    }
  });
  el.cmd.addEventListener("input", () => {
    cmdHistoryIndex = -1;
    cmdHistoryDraft = el.cmd.value;
  });
  el.btnSend.addEventListener("click", () => {
    submitCommand(el.cmd.value);
    el.cmd.value = "";
  });
  el.btnQuickAdd.addEventListener("click", () => {
    const result = addQuickCommand(quickCommands, el.cmd.value);
    if (!result.added) {
      if (result.reason === "empty") toast(t("toast.quickEmpty"));
      else if (result.reason === "duplicate") toast(t("toast.quickDuplicate"));
      else if (result.reason === "full") toast(t("toast.quickFull", { max: QUICK_MAX }));
      return;
    }
    quickCommands = result.list;
    saveQuickCommands(quickCommands);
    renderQuickCommands();
    toast(t("toast.favorited", { cmd: el.cmd.value.trim() }));
  });

  el.pinInput.addEventListener("input", () => {
    el.pinInput.value = el.pinInput.value.replace(/\D/g, "").slice(0, 6);
    if (lock.message) {
      lock.message = "";
      lock.messageKind = "";
      updateLockUI();
      updateControlState();
    }
  });
  el.pinInput.addEventListener("keydown", (event) => {
    if (event.key === "Enter") {
      event.preventDefault();
      submitUnlock();
    }
  });
  el.btnUnlock.addEventListener("click", () => submitUnlock());
  el.btnLock.addEventListener("click", () => void sendCmd("!LOCK"));

  const placePinTip = (): void => {
    const panel = el.pinHelpWrap.closest<HTMLElement>(".panel");
    if (!panel) return;
    const panelRect = panel.getBoundingClientRect();
    const btnRect = el.btnPinHelp.getBoundingClientRect();
    const need = el.pinTip.offsetHeight + 14;
    const fitsBelow = panelRect.bottom - btnRect.bottom >= need;
    const fitsAbove = btnRect.top - panelRect.top >= need;
    el.pinHelpWrap.classList.toggle("flip-up", !fitsBelow && fitsAbove);
  };
  el.pinHelpWrap.addEventListener("mouseenter", placePinTip);
  el.btnPinHelp.addEventListener("focus", placePinTip);
  el.lockChip.addEventListener("click", () => {
    const panel = document.querySelector<HTMLElement>(".panel");
    panel?.scrollTo({ top: panel.scrollHeight, behavior: "smooth" });
    if (link.connected && !replay && lock.locked) el.pinInput.focus();
  });

  el.btnGrip.addEventListener("click", () => {
    void sendCmd("#GRIP");
  });
  el.btnRelease.addEventListener("click", () => void sendCmd("#RELEASE"));
  el.btnStart.addEventListener("click", () => void sendCmd("!START"));
  el.btnMove.addEventListener("click", () => {
    const pos = Number(el.mvPos.value);
    if (!Number.isFinite(pos)) {
      toast(t("toast.needTarget"));
      return;
    }
    const parts: string[] = [String(Math.max(0, Math.min(100, pos)))];
    const forceText = el.mvForce.value.trim();
    const speedText = el.mvSpeed.value.trim();
    if (forceText !== "" && Number.isFinite(Number(forceText))) parts.push(forceText);
    else if (speedText !== "" && Number.isFinite(Number(speedText))) parts.push("");
    if (speedText !== "" && Number.isFinite(Number(speedText))) parts.push(speedText);
    void sendCmd(`>${parts.join(",")}`);
  });
  el.btnFoc.addEventListener("click", () => {
    confirmDialog(t("dialog.foc.title"), t("dialog.foc.text"), () => void sendCmd("!FOC"));
  });
  el.btnCal.addEventListener("click", () => {
    confirmDialog(t("dialog.cal.title"), t("dialog.cal.text"), () => void sendCmd("!CAL"));
  });

  el.btnRef.addEventListener("click", () => {
    refQuat = null;
    twin?.setReference();
    logLine("sys", t("log.refUpdated"));
  });
  for (const btn of viewButtons) {
    btn.addEventListener("click", () => {
      const preset = btn.dataset.view as TwinViewPreset | undefined;
      if (preset) selectViewPreset(preset);
    });
  }
  function setAutoRotate(on: boolean): void {
    autoRotateOn = on;
    twin?.setAutoRotate(on);
    for (const btn of [el.btnAutoRotate, el.skinPreviewRotate]) {
      btn.classList.toggle("active", on);
      btn.setAttribute("aria-pressed", String(on));
    }
  }
  el.btnAutoRotate.addEventListener("click", () => setAutoRotate(!autoRotateOn));
  el.skinPreviewRotate.addEventListener("click", () => setAutoRotate(!autoRotateOn));
  el.skinPreviewStage.addEventListener("dblclick", () => selectViewPreset("iso"));

  for (const speed of REPLAY_SPEEDS) {
    const btn = document.createElement("button");
    btn.type = "button";
    btn.textContent = `${speed}×`;
    btn.dataset.value = String(speed);
    btn.setAttribute("role", "radio");
    btn.setAttribute("aria-checked", "false");
    btn.addEventListener("click", () => {
      if (replay) changeReplaySpeed(speed);
    });
    el.rpSpeeds.appendChild(btn);
  }
  function commitReplaySeek(): void {
    if (!replay || !replayDragging) return;
    replayDragging = false;
    seekReplayMedia((Number(el.rpProgress.value) / 1000) * replayTotalMs());
  }
  el.rpToggle.addEventListener("click", () => toggleReplayPause());
  el.rpExit.addEventListener("click", () => stopReplay(true));
  el.rpProgress.addEventListener("pointerdown", () => {
    if (replay) replayDragging = true;
  });
  el.rpProgress.addEventListener("input", () => {
    if (!replay) return;
    replayDragging = true;
    el.rpTime.textContent = clockText((Number(el.rpProgress.value) / 1000) * replayTotalMs());
  });
  el.rpProgress.addEventListener("change", commitReplaySeek);
  window.addEventListener("pointerup", commitReplaySeek);

  el.btnRecord.addEventListener("click", () => toggleRecord());
  el.btnPlay.addEventListener("click", () => {
    if (replay) {
      stopReplay(true);
      return;
    }
    pendingReplay = null;
    el.replayFileName.textContent = t("dialog.replay.noFile");
    el.replaySpeedSel.value = String(settings.replaySpeed);
    el.replayStart.disabled = true;
    el.dlgReplay.showModal();
  });
  el.replayPick.addEventListener("click", () => el.fileReplay.click());
  el.fileReplay.addEventListener("change", async () => {
    const file = el.fileReplay.files?.[0];
    if (!file) return;
    try {
      const text = await file.text();
      const lines = parseRecFile(text);
      pendingReplay = { lines, name: file.name };
      el.replayFileName.textContent = t("dialog.replay.fileInfo", { name: file.name, count: lines.length });
      el.replayStart.disabled = lines.length === 0;
    } catch (e) {
      el.replayFileName.textContent = t("dialog.replay.readFailed", { error: String(e) });
      el.replayStart.disabled = true;
    }
    el.fileReplay.value = "";
  });
  el.replayStart.addEventListener("click", () => {
    if (!pendingReplay) return;
    const speed = Number(el.replaySpeedSel.value) || 1;
    const pending = pendingReplay;
    el.dlgReplay.close();
    startReplay(pending.lines, pending.name, speed);
  });
  el.replayCancel.addEventListener("click", () => el.dlgReplay.close());
  el.replaySpeedSel.addEventListener("change", () => {});
  el.replayBadge.addEventListener("click", () => {
    if (!replay) return;
    const order = REPLAY_SPEEDS;
    const next = order[(order.indexOf(replay.speed) + 1) % order.length]!;
    changeReplaySpeed(next);
  });

  el.confirmCancel.addEventListener("click", () => el.dlgConfirm.close());
  el.viewport.addEventListener("dblclick", () => selectViewPreset("iso"));

  // Attempt to reconnect to the remembered device.
  try {
    const savedRaw = localStorage.getItem(LAST_KEY);
    link.autoReconnect = settings.autoReconnect;
    el.optAutoConn.checked = settings.autoReconnect;
    if (bridge.isTauri && savedRaw && settings.autoReconnect) {
      const saved = JSON.parse(savedRaw) as { address?: string; name?: string; rssi?: number | null };
      if (saved.address) {
        link.rssi = saved.rssi ?? null;
        logLine("sys", t("log.autoConnectLast", { device: saved.name ?? shortDeviceId(saved.address ?? "") }));
        void connectTo(saved.address, saved.name, false);
      }
    }
  } catch {
    /* ignore corrupt preferences */
  }
}

void boot();
