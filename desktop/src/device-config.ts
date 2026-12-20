// Device-side gripper parameters: #CONFIG snapshot, #PARAM drafts, #SAVE / #RESET,
// immediate LED parameters and #STREAM frequency.

import { t, type MessageKey } from "./i18n";

export type ParamKey =
  | "force"
  | "speed"
  | "maxcur"
  | "stall"
  | "hold"
  | "kt"
  | "radius"
  | "backlash"
  | "polar"
  | "led"
  | "ledma"
  | "ledoff"
  | "ledrev"
  | "stream"
  | "node";

export type DeviceGroup = "motion" | "torque" | "led" | "comm";

export interface ParamSpec {
  key: ParamKey;
  group: DeviceGroup;
  labelKey: MessageKey;
  descKey: MessageKey;
  unit: string;
  digits: number;
  kind: "number" | "seg" | "toggle";
  min?: number;
  max?: number;
  maxKey?: ParamKey;
  step?: number;
  options?: number[];
  immediate?: boolean;
}

export const DEVICE_GROUPS: DeviceGroup[] = ["motion", "torque", "led", "comm"];

export const PARAM_SPECS: ParamSpec[] = [
  { key: "force", group: "motion", labelKey: "device.param.force.label", descKey: "device.param.force.desc", unit: "A", digits: 2, kind: "number", min: 0.05, maxKey: "maxcur", step: 0.05 },
  { key: "speed", group: "motion", labelKey: "device.param.speed.label", descKey: "device.param.speed.desc", unit: "%", digits: 0, kind: "number", min: 5, max: 100, step: 5 },
  { key: "maxcur", group: "motion", labelKey: "device.param.maxcur.label", descKey: "device.param.maxcur.desc", unit: "A", digits: 2, kind: "number", min: 0.05, max: 1, step: 0.05 },
  { key: "stall", group: "motion", labelKey: "device.param.stall.label", descKey: "device.param.stall.desc", unit: "A", digits: 2, kind: "number", min: 0.02, maxKey: "maxcur", step: 0.02 },
  { key: "hold", group: "motion", labelKey: "device.param.hold.label", descKey: "device.param.hold.desc", unit: "×", digits: 2, kind: "number", min: 0.2, max: 1, step: 0.05 },
  { key: "kt", group: "torque", labelKey: "device.param.kt.label", descKey: "device.param.kt.desc", unit: "N·m/A", digits: 3, kind: "number", min: 0.001, max: 1, step: 0.001 },
  { key: "radius", group: "torque", labelKey: "device.param.radius.label", descKey: "device.param.radius.desc", unit: "mm", digits: 1, kind: "number", min: 0.5, max: 50, step: 0.5 },
  { key: "backlash", group: "torque", labelKey: "device.param.backlash.label", descKey: "device.param.backlash.desc", unit: "°", digits: 1, kind: "number", min: 0, max: 20, step: 0.5 },
  { key: "polar", group: "torque", labelKey: "device.param.polar.label", descKey: "device.param.polar.desc", unit: "", digits: 0, kind: "seg", options: [-1, 1] },
  { key: "led", group: "led", labelKey: "device.param.led.label", descKey: "device.param.led.desc", unit: "", digits: 0, kind: "number", min: 0, max: 255, step: 5, immediate: true },
  { key: "ledma", group: "led", labelKey: "device.param.ledma.label", descKey: "device.param.ledma.desc", unit: "mA", digits: 0, kind: "number", min: 0, max: 5000, step: 100, immediate: true },
  { key: "ledoff", group: "led", labelKey: "device.param.ledoff.label", descKey: "device.param.ledoff.desc", unit: "", digits: 0, kind: "number", min: 0, max: 23, step: 1, immediate: true },
  { key: "ledrev", group: "led", labelKey: "device.param.ledrev.label", descKey: "device.param.ledrev.desc", unit: "", digits: 0, kind: "toggle", immediate: true },
  { key: "stream", group: "comm", labelKey: "device.param.stream.label", descKey: "device.param.stream.desc", unit: "Hz", digits: 0, kind: "number", min: 0, max: 50, step: 5 },
  { key: "node", group: "comm", labelKey: "device.param.node.label", descKey: "device.param.node.desc", unit: "", digits: 0, kind: "number", min: 1, max: 15, step: 1 },
];

const SPEC_BY_KEY = new Map<ParamKey, ParamSpec>(PARAM_SPECS.map((spec) => [spec.key, spec]));

export function specOf(key: ParamKey): ParamSpec {
  return SPEC_BY_KEY.get(key)!;
}

export function formatParam(spec: ParamSpec, value: number): string {
  return value.toFixed(spec.digits);
}

function commandValue(spec: ParamSpec, value: number): string {
  return spec.digits === 0 ? String(Math.round(value)) : String(Number(value.toFixed(Math.max(spec.digits, 3))));
}

export interface CalibrationInfo {
  cal: number;
  open: number;
  closed: number;
}

export interface LedState {
  peak: number;
  ma: number;
  off: number;
  rev: number;
}

export interface DeviceInfo {
  proto: string;
  fw: string;
  name: string;
  mac: string;
  imu: boolean;
  stream: number;
  lock: boolean;
}

export interface DevicePermissions {
  connected: boolean;
  locked: boolean;
  moving: boolean;
  replay: boolean;
}

export interface DeviceDeps {
  send(cmd: string): void;
  state(): DevicePermissions;
  confirm(title: string, text: string, onOk: () => void): void;
  emit(): void;
}

const CONFIG_KEYS: ParamKey[] = ["force", "maxcur", "stall", "speed", "hold", "polar", "backlash", "kt", "radius", "node"];
const IMMEDIATE_KEYS = new Set<ParamKey>(["led", "ledma", "ledoff", "ledrev"]);
const APPLY_ORDER: ParamKey[] = ["maxcur", "force", "stall", "speed", "hold", "kt", "radius", "backlash", "polar", "led", "ledma", "ledoff", "ledrev", "stream", "node"];
const WAIT_TIMEOUT_MS = 2800;

function parseKv(text: string): Record<string, string> {
  const out: Record<string, string> = {};
  for (const token of text.split(/\s+/)) {
    const eq = token.indexOf("=");
    if (eq <= 0) continue;
    out[token.slice(0, eq)] = token.slice(eq + 1);
  }
  return out;
}

export class DeviceStore {
  config: Partial<Record<ParamKey, number>> = {};
  calibration: CalibrationInfo | null = null;
  led: LedState | null = null;
  info: DeviceInfo | null = null;
  draft = new Map<ParamKey, number>();
  private waiting = new Map<ParamKey, { value: number; at: number }>();
  private pendingTimer = new Map<ParamKey, number>();
  statusText = "";
  statusKind: "" | "ok" | "warn" | "err" = "";
  private lastSignature = "";
  private deps: DeviceDeps;

  constructor(deps: DeviceDeps) {
    this.deps = deps;
  }

  state(): DevicePermissions {
    return this.deps.state();
  }

  canEdit(): boolean {
    const st = this.deps.state();
    return st.connected && !st.locked && !st.moving && !st.replay;
  }

  canRead(): boolean {
    const st = this.deps.state();
    return st.connected && !st.replay;
  }

  baseOf(key: ParamKey): number | null {
    if (key === "led") return this.led ? this.led.peak : null;
    if (key === "ledma") return this.led ? this.led.ma : null;
    if (key === "ledoff") return this.led ? this.led.off : null;
    if (key === "ledrev") return this.led ? this.led.rev : null;
    if (key === "stream") return this.info ? this.info.stream : null;
    const value = this.config[key];
    return typeof value === "number" ? value : null;
  }

  valueOf(key: ParamKey): number | null {
    const draft = this.draft.get(key);
    if (draft !== undefined) return draft;
    return this.baseOf(key);
  }

  isDirty(key: ParamKey): boolean {
    return this.draft.has(key);
  }

  isWaiting(key: ParamKey): boolean {
    return this.waiting.has(key);
  }

  limitOf(key: ParamKey): { min: number; max: number } {
    const spec = specOf(key);
    const min = spec.min ?? 0;
    let max = spec.max ?? 0;
    if (spec.maxKey) {
      const live = this.draft.get(spec.maxKey) ?? this.baseOf(spec.maxKey);
      max = live !== null && live !== undefined ? live : 1;
    }
    return { min, max: Math.max(min, max) };
  }

  pendingKeys(): ParamKey[] {
    const keys = [...this.draft.keys()].filter((key) => !IMMEDIATE_KEYS.has(key));
    keys.sort((a, b) => APPLY_ORDER.indexOf(a) - APPLY_ORDER.indexOf(b));
    return keys;
  }

  setStatus(text: string, kind: "" | "ok" | "warn" | "err"): void {
    this.statusText = text;
    this.statusKind = kind;
  }

  clear(): void {
    for (const timer of this.pendingTimer.values()) clearTimeout(timer);
    this.pendingTimer.clear();
    this.waiting.clear();
    this.config = {};
    this.calibration = null;
    this.led = null;
    this.info = null;
    this.draft.clear();
    this.statusText = "";
    this.statusKind = "";
    this.lastSignature = "";
    this.deps.emit();
  }

  read(): void {
    if (!this.canRead()) return;
    this.setStatus(t("device.status.reading"), "");
    this.deps.send("#CONFIG");
    this.deps.send("#LED");
    this.deps.send("#INFO");
    this.deps.send("#STREAM");
    this.deps.emit();
  }

  refreshAfterReset(): void {
    this.config = {};
    this.calibration = null;
    this.draft.clear();
    this.waiting.clear();
    this.read();
  }

  setDraft(key: ParamKey, value: number): void {
    if (!this.canEdit()) return;
    const spec = specOf(key);
    const base = this.baseOf(key);
    if (base === null) return;
    if (Math.abs(value - base) < 1e-9) this.draft.delete(key);
    else this.draft.set(key, value);
    if (spec.immediate) this.queueImmediate(key);
    this.emit();
  }

  private queueImmediate(key: ParamKey): void {
    const previous = this.pendingTimer.get(key);
    if (previous !== undefined) clearTimeout(previous);
    const timer = window.setTimeout(() => {
      this.pendingTimer.delete(key);
      const value = this.draft.get(key);
      if (value === undefined) return;
      const spec = specOf(key);
      this.waiting.set(key, { value, at: performance.now() });
      this.deps.send(`#PARAM ${key} ${commandValue(spec, value)}`);
    }, 160);
    this.pendingTimer.set(key, timer);
  }

  apply(): void {
    if (!this.canEdit()) return;
    const keys = this.pendingKeys();
    if (keys.length === 0) return;
    for (const key of keys) {
      const value = this.draft.get(key)!;
      const spec = specOf(key);
      this.waiting.set(key, { value, at: performance.now() });
      if (key === "stream") this.deps.send(`#STREAM ${commandValue(spec, value)}`);
      else this.deps.send(`#PARAM ${key} ${commandValue(spec, value)}`);
    }
    this.setStatus(t("device.status.applying", { count: keys.length }), "");
    this.emit();
  }

  requestApply(): void {
    if (!this.canEdit()) return;
    const polar = this.draft.get("polar");
    const basePolar = this.baseOf("polar");
    if (polar !== undefined && basePolar !== null && polar !== basePolar) {
      this.deps.confirm(t("device.confirm.polarTitle"), t("device.confirm.polarText"), () => this.apply());
      return;
    }
    this.apply();
  }

  save(): void {
    if (!this.canEdit()) return;
    this.setStatus(t("device.status.saving"), "");
    this.deps.send("#SAVE");
    this.emit();
  }

  requestReset(): void {
    if (!this.canEdit()) return;
    this.deps.confirm(t("device.confirm.resetTitle"), t("device.confirm.resetText"), () => {
      this.setStatus(t("device.status.resetting"), "");
      this.deps.send("#RESET");
      this.emit();
    });
  }

  restartCan(): void {
    if (!this.canEdit()) return;
    const node = this.baseOf("node");
    if (node === null || node < 1 || node > 15) {
      this.setStatus(t("device.err.nodeRange"), "err");
      this.emit();
      return;
    }
    this.deps.confirm(t("device.confirm.canTitle"), t("device.confirm.canText", { node }), () => {
      this.deps.send(`#CAN ${node}`);
    });
  }

  handleReply(line: string): void {
    if (line.startsWith("ok cal=")) {
      const kv = parseKv(line.slice(3));
      const next: Partial<Record<ParamKey, number>> = {};
      for (const key of CONFIG_KEYS) {
        if (kv[key] !== undefined && Number.isFinite(Number(kv[key]))) next[key] = Number(kv[key]);
      }
      this.config = next;
      if (kv.cal !== undefined) {
        this.calibration = { cal: Number(kv.cal) || 0, open: Number(kv.open) || 0, closed: Number(kv.closed) || 0 };
      }
      this.draft.clear();
      this.waiting.clear();
      this.setStatus(t("device.status.read"), "ok");
      this.emit();
      return;
    }

    if (line.startsWith("ok leds=")) {
      const kv = parseKv(line.slice(3));
      this.led = {
        peak: Number(kv.peak ?? 0),
        ma: Number(kv.ma ?? 0),
        off: Number(kv.off ?? 0),
        rev: Number(kv.rev ?? 0),
      };
      this.emit();
      return;
    }

    if (line.startsWith("ok proto=")) {
      const kv = parseKv(line.slice(3));
      this.info = {
        proto: kv.proto ?? "1",
        fw: kv.fw ?? "",
        name: kv.name ?? "",
        mac: kv.mac ?? "",
        imu: kv.imu === "1",
        stream: Number(kv.stream ?? 0),
        lock: kv.lock === "1",
      };
      this.emit();
      return;
    }

    const applied = /^ok ([a-z]+)=(-?[\d.]+)$/.exec(line);
    if (applied) {
      const key = applied[1] as ParamKey;
      const spec = SPEC_BY_KEY.get(key);
      if (!spec) return;
      const value = Number(applied[2]);
      if (!Number.isFinite(value)) return;
      this.applyBase(key, value);
      const wait = this.waiting.get(key);
      this.waiting.delete(key);
      const draft = this.draft.get(key);
      if (draft !== undefined && (wait === undefined || Math.abs(draft - wait.value) < 1e-9)) {
        this.draft.delete(key);
      }
      if (wait !== undefined) {
        const shown = formatParam(spec, value);
        const unit = spec.unit && spec.unit !== "×" ? ` ${spec.unit}` : "";
        this.setStatus(t("device.status.applied", { name: t(spec.labelKey), value: shown, unit }), "ok");
      }
      this.emit();
      return;
    }

    if (line === "Saved ok") {
      this.setStatus(t("device.status.saved"), "ok");
      this.emit();
      return;
    }

    if (line === "Reset ok") {
      this.refreshAfterReset();
      this.setStatus(t("device.status.reset"), "ok");
      this.emit();
      return;
    }

    if (line === "ok can restarted") {
      this.setStatus(t("device.status.canRestarted"), "ok");
      this.emit();
      return;
    }

    if (line.startsWith("ok led ")) {
      return;
    }

    if (line.startsWith("error ")) {
      this.waiting.clear();
      if (line === "error unknown param") this.setStatus(t("device.err.unknownParam"), "err");
      else if (line === "error param needs value") this.setStatus(t("device.err.needsValue"), "err");
      else if (line === "error save failed") this.setStatus(t("device.err.saveFailed"), "err");
      else if (line === "error stream range") this.setStatus(t("device.err.streamRange"), "err");
      else if (line === "error node out of range") this.setStatus(t("device.err.nodeRange"), "err");
      else if (line === "error locked") this.setStatus(t("device.err.locked"), "warn");
      else if (line === "error locked out") this.setStatus(t("device.err.lockedOut"), "warn");
      else if (line === "error busy rate limit") this.setStatus(t("device.err.rateLimit"), "warn");
      else this.setStatus(line, "err");
      this.emit();
    }
  }

  private applyBase(key: ParamKey, value: number): void {
    if (key === "led" && this.led) this.led.peak = value;
    else if (key === "ledma" && this.led) this.led.ma = value;
    else if (key === "ledoff" && this.led) this.led.off = value;
    else if (key === "ledrev" && this.led) this.led.rev = value;
    else if (key === "stream" && this.info) this.info.stream = value;
    else if (key !== "stream") this.config[key] = value;
  }

  tick(): void {
    const now = performance.now();
    let changed = false;
    for (const [key, entry] of this.waiting) {
      if (now - entry.at > WAIT_TIMEOUT_MS) {
        this.waiting.delete(key);
        this.setStatus(t("device.err.timeout", { name: t(specOf(key).labelKey) }), "err");
        changed = true;
      }
    }
    const st = this.deps.state();
    const signature = `${st.connected}|${st.locked}|${st.moving}|${st.replay}`;
    if (signature !== this.lastSignature) {
      this.lastSignature = signature;
      changed = true;
    }
    if (changed) this.deps.emit();
  }

  private emit(): void {
    this.deps.emit();
  }
}
