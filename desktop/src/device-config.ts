// Device-side gripper parameters: #CONFIG snapshot, #PARAM drafts, #SAVE / #RESET,
// immediate LED parameters and #STREAM frequency.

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

export interface ParamSpec {
  key: ParamKey;
  group: string;
  label: string;
  desc: string;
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

export const DEVICE_GROUPS = ["运动与夹持", "力矩与机械", "灯环", "通信"] as const;

export const PARAM_SPECS: ParamSpec[] = [
  { key: "force", group: "运动与夹持", label: "默认力度", desc: "无参运动与 #GRIP 的力度", unit: "A", digits: 2, kind: "number", min: 0.05, maxKey: "maxcur", step: 0.05 },
  { key: "speed", group: "运动与夹持", label: "默认速度", desc: "最大角速度的百分比", unit: "%", digits: 0, kind: "number", min: 5, max: 100, step: 5 },
  { key: "maxcur", group: "运动与夹持", label: "电流上限", desc: "驱动限流上限", unit: "A", digits: 2, kind: "number", min: 0.05, max: 1, step: 0.05 },
  { key: "stall", group: "运动与夹持", label: "力度下限", desc: "低于此值自动抬升", unit: "A", digits: 2, kind: "number", min: 0.02, maxKey: "maxcur", step: 0.02 },
  { key: "hold", group: "运动与夹持", label: "保持力度比例", desc: "保持期占夹持力度的比例", unit: "×", digits: 2, kind: "number", min: 0.2, max: 1, step: 0.05 },
  { key: "kt", group: "力矩与机械", label: "力矩常数", desc: "电机力矩常数 kt", unit: "N·m/A", digits: 3, kind: "number", min: 0.001, max: 1, step: 0.001 },
  { key: "radius", group: "力矩与机械", label: "节圆半径", desc: "齿轮节圆半径，力换算用", unit: "mm", digits: 1, kind: "number", min: 0.5, max: 50, step: 0.5 },
  { key: "backlash", group: "力矩与机械", label: "背隙补偿", desc: "换向背隙补偿角", unit: "°", digits: 1, kind: "number", min: 0, max: 20, step: 0.5 },
  { key: "polar", group: "力矩与机械", label: "张开端极性", desc: "修改会使标定失效，需重跑 !CAL", unit: "", digits: 0, kind: "seg", options: [-1, 1] },
  { key: "led", group: "灯环", label: "峰值亮度", desc: "自动动效的亮度上限", unit: "", digits: 0, kind: "number", min: 0, max: 255, step: 5, immediate: true },
  { key: "ledma", group: "灯环", label: "电流预算", desc: "0 表示不限制", unit: "mA", digits: 0, kind: "number", min: 0, max: 5000, step: 100, immediate: true },
  { key: "ledoff", group: "灯环", label: "零点偏移", desc: "环形灯序号偏移，模 24", unit: "", digits: 0, kind: "number", min: 0, max: 23, step: 1, immediate: true },
  { key: "ledrev", group: "灯环", label: "方向反转", desc: "反转灯带序号方向", unit: "", digits: 0, kind: "toggle", immediate: true },
  { key: "stream", group: "通信", label: "遥测频率", desc: "0 停发，5–50 Hz", unit: "Hz", digits: 0, kind: "number", min: 0, max: 50, step: 5 },
  { key: "node", group: "通信", label: "CAN 节点号", desc: "仅改配置字段，不重启 CAN", unit: "", digits: 0, kind: "number", min: 1, max: 15, step: 1 },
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
    this.setStatus("读取中…", "");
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
    this.setStatus(`已发送 ${keys.length} 项修改…`, "");
    this.emit();
  }

  requestApply(): void {
    if (!this.canEdit()) return;
    const polar = this.draft.get("polar");
    const basePolar = this.baseOf("polar");
    if (polar !== undefined && basePolar !== null && polar !== basePolar) {
      this.deps.confirm(
        "修改张开端极性",
        "修改 polar 会立即使当前行程标定失效，随后需要重新执行 !CAL 才能运动。确认应用？",
        () => this.apply(),
      );
      return;
    }
    this.apply();
  }

  save(): void {
    if (!this.canEdit()) return;
    this.setStatus("正在保存…", "");
    this.deps.send("#SAVE");
    this.emit();
  }

  requestReset(): void {
    if (!this.canEdit()) return;
    this.deps.confirm(
      "恢复设备默认参数",
      "将恢复夹爪参数的出厂默认值，并清除行程标定（回到未标定阻塞态）。仅修改 RAM，不自动保存；需要重跑 !FOC / !CAL。确认执行？",
      () => {
        this.setStatus("正在恢复默认…", "");
        this.deps.send("#RESET");
        this.emit();
      },
    );
  }

  restartCan(): void {
    if (!this.canEdit()) return;
    const node = this.baseOf("node");
    if (node === null || node < 1 || node > 15) {
      this.setStatus("节点号需在 1–15", "err");
      this.emit();
      return;
    }
    this.deps.confirm(
      "重启 CAN",
      `将把 TWAI 节点号切换为 ${node} 并立即重启 CAN。确认执行？`,
      () => {
        this.deps.send(`#CAN ${node}`);
      },
    );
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
      this.setStatus("已读取设备参数", "ok");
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
        this.setStatus(`已应用 ${spec.label} = ${shown}${spec.unit && spec.unit !== "×" ? ` ${spec.unit}` : ""}`, "ok");
      }
      this.emit();
      return;
    }

    if (line === "Saved ok") {
      this.setStatus("已保存到设备（NVS）", "ok");
      this.emit();
      return;
    }

    if (line === "Reset ok") {
      this.refreshAfterReset();
      this.setStatus("已恢复设备默认参数", "ok");
      this.emit();
      return;
    }

    if (line === "ok can restarted") {
      this.setStatus("CAN 已按新节点号重启", "ok");
      this.emit();
      return;
    }

    if (line.startsWith("ok led ")) {
      return;
    }

    if (line.startsWith("error ")) {
      this.waiting.clear();
      if (line === "error unknown param") this.setStatus("设备不接受该参数或数值", "err");
      else if (line === "error param needs value") this.setStatus("参数缺少数值", "err");
      else if (line === "error save failed") this.setStatus("保存失败", "err");
      else if (line === "error stream range") this.setStatus("频率需为 0，或 5–50 Hz", "err");
      else if (line === "error node out of range") this.setStatus("节点号需在 1–15", "err");
      else if (line === "error locked") this.setStatus("通道已锁定，解锁后才能修改", "warn");
      else if (line === "error locked out") this.setStatus("PIN 连续错误，稍后重试", "warn");
      else if (line === "error busy rate limit") this.setStatus("操作过快，稍后再试", "warn");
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
        this.setStatus(`未收到 ${specOf(key).label} 的回复`, "err");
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
