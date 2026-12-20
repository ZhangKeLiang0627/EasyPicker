import { t } from "./i18n";

// Rolling strip chart: opening %, force N, current mA. The visible time span
// is configurable (default 60 s); every series is normalised to its own
// full-scale so a lift stays legible:
//   opening  0 .. 100 %          (fixed)
//   force    0 .. niceCeil(max)  (floor 2 N)
//   current  -R .. +R mA         (signed torque current, zero = centre line; floor 400 mA)
// The right gutter prints the live value of every visible series (anti-collision),
// ranges() reports the active full-scales for the footer, hovering the plot shows a
// crosshair with the nearest sample's values, and exportCsv() dumps the buffer.

interface Sample {
  t: number;
  wall: number;
  opening: number;
  force: number;
  currentMa: number;
}

export interface ChartRanges {
  open: boolean;
  force: boolean;
  current: boolean;
  forceN: number;
  currentMa: number;
}

export interface ChartVisible {
  open: boolean;
  force: boolean;
  current: boolean;
}

const OPEN_MAX = 100;
const FORCE_FLOOR_N = 2;
const CURRENT_FLOOR_MA = 400;
const NICE_STEPS = [1, 1.5, 2, 2.5, 3, 4, 5, 6, 8, 10];
const TIME_STEPS_SEC = [1, 2, 5, 10, 15, 20, 30, 60];

/** Smallest "nice" number >= value (1 / 1.5 / 2 / 2.5 / 3 / 4 / 5 / 6 / 8 / 10 x 10^k). */
function niceCeil(value: number): number {
  if (!(value > 0) || !Number.isFinite(value)) return 1;
  const exp = Math.floor(Math.log10(value));
  const base = Math.pow(10, exp);
  const frac = value / base;
  for (const step of NICE_STEPS) {
    if (frac <= step + 1e-9) return step * base;
  }
  return 10 * base;
}

function signedInt(value: number): string {
  const rounded = Math.round(value);
  return rounded > 0 ? `+${rounded}` : String(rounded);
}

function pad2(value: number): string {
  return String(value).padStart(2, "0");
}

function wallStamp(ms: number): string {
  const d = new Date(ms);
  return `${d.getFullYear()}-${pad2(d.getMonth() + 1)}-${pad2(d.getDate())} ${pad2(d.getHours())}:${pad2(d.getMinutes())}:${pad2(d.getSeconds())}.${String(d.getMilliseconds()).padStart(3, "0")}`;
}

function roundRectPath(ctx: CanvasRenderingContext2D, x: number, y: number, w: number, h: number, r: number): void {
  const radius = Math.min(r, w / 2, h / 2);
  ctx.beginPath();
  ctx.moveTo(x + radius, y);
  ctx.arcTo(x + w, y, x + w, y + h, radius);
  ctx.arcTo(x + w, y + h, x, y + h, radius);
  ctx.arcTo(x, y + h, x, y, radius);
  ctx.arcTo(x, y, x + w, y, radius);
  ctx.closePath();
}

interface Palette {
  open: string;
  force: string;
  current: string;
  grid: string;
  label: string;
  zero: string;
  cursor: string;
  tipBg: string;
  tipBorder: string;
  tipInk: string;
}

function cssVar(name: string, fallback: string): string {
  const value = getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  return value || fallback;
}

function readPalette(): Palette {
  return {
    open: cssVar("--chart-open", "#ff8c3a"),
    force: cssVar("--chart-force", "#37d3c4"),
    current: cssVar("--chart-current", "#9d8cff"),
    grid: cssVar("--chart-grid", "rgba(255,255,255,0.06)"),
    label: cssVar("--chart-label", "#5d6a7c"),
    zero: cssVar("--chart-zero", "rgba(157,140,255,0.3)"),
    cursor: cssVar("--chart-cursor", "rgba(255,255,255,0.35)"),
    tipBg: cssVar("--chart-tip-bg", "rgba(14,20,29,0.94)"),
    tipBorder: cssVar("--chart-tip-border", "rgba(255,255,255,0.16)"),
    tipInk: cssVar("--chart-tip-ink", "#e7eef7"),
  };
}

function withAlpha(color: string, alpha: number): string {
  const hex = color.trim();
  const match = /^#([0-9a-f]{3}|[0-9a-f]{6})$/i.exec(hex);
  if (!match) return color;
  let body = match[1]!;
  if (body.length === 3) body = body.split("").map((c) => c + c).join("");
  const r = parseInt(body.slice(0, 2), 16);
  const g = parseInt(body.slice(2, 4), 16);
  const b = parseInt(body.slice(4, 6), 16);
  return `rgba(${r},${g},${b},${alpha})`;
}

export class StripChart {
  private ctx: CanvasRenderingContext2D;
  private samples: Sample[] = [];
  private forceRange = FORCE_FLOOR_N;
  private currentRange = CURRENT_FLOOR_MA;
  private windowMs = 60_000;
  private dpr = 1;
  private cssW = 0;
  private cssH = 0;
  private resizeObserver: ResizeObserver;
  private visible: ChartVisible = { open: true, force: true, current: true };
  private palette: Palette = readPalette();
  private hoverX: number | null = null;
  private batching = false;

  constructor(private canvas: HTMLCanvasElement) {
    const ctx = canvas.getContext("2d");
    if (!ctx) throw new Error("2d canvas unavailable");
    this.ctx = ctx;
    this.resizeObserver = new ResizeObserver(() => this.resize());
    this.resizeObserver.observe(canvas.parentElement ?? canvas);
    canvas.addEventListener("pointermove", (event) => {
      const rect = canvas.getBoundingClientRect();
      if (rect.width <= 0) return;
      this.hoverX = ((event.clientX - rect.left) / rect.width) * this.cssW;
      this.draw();
    });
    canvas.addEventListener("pointerleave", () => {
      if (this.hoverX === null) return;
      this.hoverX = null;
      this.draw();
    });
    this.resize();
  }

  private resize(): void {
    const parent = this.canvas.parentElement;
    const w = parent ? parent.clientWidth : this.canvas.clientWidth;
    const h = parent ? parent.clientHeight : this.canvas.clientHeight;
    if (w <= 0 || h <= 0) return;
    this.dpr = window.devicePixelRatio || 1;
    this.cssW = w;
    this.cssH = h;
    this.canvas.width = Math.round(w * this.dpr);
    this.canvas.height = Math.round(h * this.dpr);
    this.draw();
  }

  clear(): void {
    this.samples = [];
    this.forceRange = FORCE_FLOOR_N;
    this.currentRange = CURRENT_FLOOR_MA;
    this.draw();
  }

  setVisible(visible: Partial<ChartVisible>): void {
    this.visible = { ...this.visible, ...visible };
    this.draw();
  }

  setWindow(seconds: number): void {
    if (!(seconds > 0) || !Number.isFinite(seconds)) return;
    this.windowMs = seconds * 1000;
    this.trim(performance.now());
    this.draw();
  }

  refreshTheme(): void {
    this.palette = readPalette();
    this.draw();
  }

  beginBatch(): void {
    this.batching = true;
  }

  endBatch(): void {
    this.batching = false;
    this.draw();
  }

  sampleCount(): number {
    return this.samples.length;
  }

  exportCsv(): string {
    const rows = [t("export.csvHeader")];
    const last = this.samples[this.samples.length - 1];
    if (!last) return "\uFEFF" + rows.join("\r\n") + "\r\n";
    for (const s of this.samples) {
      rows.push(
        `${wallStamp(s.wall)},${((s.t - last.t) / 1000).toFixed(3)},${s.opening.toFixed(2)},${s.force.toFixed(3)},${s.currentMa.toFixed(1)}`,
      );
    }
    return "\uFEFF" + rows.join("\r\n") + "\r\n";
  }

  /** Active full-scales (force N, current mA) and which series are shown. */
  ranges(): ChartRanges {
    return {
      open: this.visible.open,
      force: this.visible.force,
      current: this.visible.current,
      forceN: this.forceRange,
      currentMa: this.currentRange,
    };
  }

  push(t: number, opening: number, force: number, currentA: number): void {
    this.samples.push({ t, wall: Date.now(), opening, force, currentMa: currentA * 1000 });
    this.trim(t);
    if (!this.batching) this.draw();
  }

  private trim(now: number): void {
    const cutoff = now - this.windowMs;
    while (this.samples.length > 0 && this.samples[0]!.t < cutoff) {
      this.samples.shift();
    }
  }

  private updateRanges(): void {
    let forceMax = 0;
    let currentMax = 0;
    for (const s of this.samples) {
      if (s.force > forceMax) forceMax = s.force;
      const abs = Math.abs(s.currentMa);
      if (abs > currentMax) currentMax = abs;
    }
    this.forceRange = niceCeil(Math.max(FORCE_FLOOR_N, forceMax));
    this.currentRange = niceCeil(Math.max(CURRENT_FLOOR_MA, currentMax));
  }

  private draw(): void {
    const ctx = this.ctx;
    const colors = this.palette;
    const w = this.cssW;
    const h = this.cssH;
    if (w <= 0 || h <= 0) return;
    ctx.save();
    ctx.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);

    this.updateRanges();
    const windowMs = this.windowMs;
    const padL = 4;
    const padR = 66;
    const padT = 8;
    const padB = 16;
    const plotW = w - padL - padR;
    const plotH = h - padT - padB;
    if (plotW <= 10 || plotH <= 10) {
      ctx.restore();
      return;
    }
    const now = performance.now();
    const xOf = (t: number) => padL + plotW * Math.max(0, Math.min(1, 1 - (now - t) / windowMs));
    // Normalised 0..1 -> plot y (0 bottom, 1 top).
    const yUp = (v: number) => padT + plotH * (1 - Math.max(0, Math.min(1, v)));
    const yOpen = (v: number) => yUp(v / OPEN_MAX);
    const yForce = (v: number) => yUp(v / this.forceRange);
    const yCurr = (v: number) => padT + plotH * (0.5 - 0.5 * Math.max(-1, Math.min(1, v / this.currentRange)));

    // Horizontal grid, 4 rows; the centre row doubles as the current zero line.
    ctx.lineWidth = 1;
    for (let i = 0; i <= 4; i++) {
      const y = Math.round(padT + (plotH * i) / 4) + 0.5;
      ctx.strokeStyle = i === 2 && this.visible.current ? colors.zero : colors.grid;
      ctx.beginPath();
      ctx.moveTo(padL, y);
      ctx.lineTo(padL + plotW, y);
      ctx.stroke();
    }

    // Vertical time grid: major step <= window / 3, plus minor lines when the
    // step is even.
    const windowSec = Math.round(windowMs / 1000);
    let major = TIME_STEPS_SEC[0]!;
    for (const step of TIME_STEPS_SEC) {
      if (step <= windowSec / 3) major = step;
    }
    const minor = major % 2 === 0 ? major / 2 : major;
    ctx.font = "9px Consolas, monospace";
    ctx.fillStyle = colors.label;
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    ctx.strokeStyle = colors.grid;
    ctx.beginPath();
    for (let s = 0; s <= windowSec; s += minor) {
      const x = padL + plotW * (1 - s / windowSec);
      const xr = Math.round(x) + 0.5;
      if (s > 0 && s < windowSec) {
        ctx.moveTo(xr, padT);
        ctx.lineTo(xr, padT + plotH);
      }
      if (s % major === 0) ctx.fillText(s === 0 ? "now" : `-${s}s`, x, padT + plotH + 3);
    }
    ctx.stroke();

    const samples = this.samples;
    if (samples.length === 0) {
      ctx.restore();
      return;
    }
    const last = samples[samples.length - 1]!;
    const fresh = now - last.t < 300;
    const trace = (yOf: (sample: Sample) => number): void => {
      ctx.beginPath();
      for (let i = 0; i < samples.length; i++) {
        const sample = samples[i]!;
        const x = xOf(sample.t);
        const y = yOf(sample);
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      }
      // Extend the last value to "now" so gaps are visible as flat segments.
      if (fresh) ctx.lineTo(xOf(now), yOf(last));
    };

    ctx.lineJoin = "round";
    ctx.lineCap = "round";

    // Force: filled area (gradient) + line.
    if (this.visible.force) {
      trace((sample) => yForce(sample.force));
      ctx.lineTo(xOf(fresh ? now : last.t), padT + plotH);
      ctx.lineTo(xOf(samples[0]!.t), padT + plotH);
      ctx.closePath();
      const fill = ctx.createLinearGradient(0, padT, 0, padT + plotH);
      fill.addColorStop(0, withAlpha(colors.force, 0.26));
      fill.addColorStop(1, withAlpha(colors.force, 0.02));
      ctx.fillStyle = fill;
      ctx.fill();

      ctx.strokeStyle = colors.force;
      ctx.lineWidth = 1.6;
      trace((sample) => yForce(sample.force));
      ctx.stroke();
    }

    // Opening: line over the full 0..100 % range.
    if (this.visible.open) {
      ctx.strokeStyle = colors.open;
      ctx.lineWidth = 1.7;
      trace((sample) => yOpen(sample.opening));
      ctx.stroke();
    }

    // Current (mA, signed around the centre line): on top of the force area.
    if (this.visible.current) {
      ctx.strokeStyle = colors.current;
      ctx.lineWidth = 1.6;
      trace((sample) => yCurr(sample.currentMa));
      ctx.stroke();
    }

    // Right gutter: endpoint dots + live value labels, pushed apart vertically.
    const dotX = padL + plotW + 6;
    const textX = padL + plotW + 12;
    const items: { color: string; y: number; text: string }[] = [];
    if (this.visible.open) items.push({ color: colors.open, y: yOpen(last.opening), text: `${last.opening.toFixed(1)}%` });
    if (this.visible.force) items.push({ color: colors.force, y: yForce(last.force), text: `${last.force.toFixed(2)} N` });
    if (this.visible.current) items.push({ color: colors.current, y: yCurr(last.currentMa), text: `${signedInt(last.currentMa)} mA` });
    for (const item of items) {
      ctx.fillStyle = item.color;
      ctx.beginPath();
      ctx.arc(dotX, item.y, 2.4, 0, Math.PI * 2);
      ctx.fill();
    }
    const sorted = [...items].sort((a, b) => a.y - b.y);
    const gap = 12;
    for (let pass = 0; pass < 2; pass++) {
      for (let i = 1; i < sorted.length; i++) {
        const prev = sorted[i - 1]!;
        const cur = sorted[i]!;
        if (cur.y - prev.y < gap) cur.y = prev.y + gap;
      }
      for (let i = sorted.length - 2; i >= 0; i--) {
        const next = sorted[i + 1]!;
        const cur = sorted[i]!;
        if (next.y - cur.y < gap) cur.y = next.y - gap;
      }
    }
    const minY = padT + 5;
    const maxY = padT + plotH + 4;
    if (sorted.length > 0 && sorted[0]!.y < minY) {
      const shift = minY - sorted[0]!.y;
      for (const item of sorted) item.y += shift;
    }
    if (sorted.length > 0 && sorted[sorted.length - 1]!.y > maxY) {
      const shift = sorted[sorted.length - 1]!.y - maxY;
      for (const item of sorted) item.y -= shift;
    }
    ctx.font = "600 9.5px Consolas, monospace";
    ctx.textAlign = "left";
    ctx.textBaseline = "middle";
    for (const item of sorted) {
      ctx.fillStyle = item.color;
      ctx.fillText(item.text, textX, item.y);
    }

    // Hover crosshair + readout for the nearest buffered sample.
    if (this.hoverX !== null && this.hoverX >= padL && this.hoverX <= padL + plotW) {
      const hoverT = now - (1 - (this.hoverX - padL) / plotW) * windowMs;
      let nearest = samples[0]!;
      let bestDiff = Math.abs(nearest.t - hoverT);
      for (let i = 1; i < samples.length; i++) {
        const diff = Math.abs(samples[i]!.t - hoverT);
        if (diff < bestDiff) {
          bestDiff = diff;
          nearest = samples[i]!;
        }
      }
      const sx = xOf(nearest.t);
      ctx.save();
      ctx.setLineDash([3, 3]);
      ctx.strokeStyle = colors.cursor;
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(Math.round(sx) + 0.5, padT);
      ctx.lineTo(Math.round(sx) + 0.5, padT + plotH);
      ctx.stroke();
      ctx.restore();

      const points: { color: string; y: number }[] = [];
      if (this.visible.open) points.push({ color: colors.open, y: yOpen(nearest.opening) });
      if (this.visible.force) points.push({ color: colors.force, y: yForce(nearest.force) });
      if (this.visible.current) points.push({ color: colors.current, y: yCurr(nearest.currentMa) });
      for (const point of points) {
        ctx.fillStyle = colors.tipBg;
        ctx.beginPath();
        ctx.arc(sx, point.y, 4, 0, Math.PI * 2);
        ctx.fill();
        ctx.fillStyle = point.color;
        ctx.beginPath();
        ctx.arc(sx, point.y, 2.6, 0, Math.PI * 2);
        ctx.fill();
      }

      const offsetSec = (nearest.t - last.t) / 1000;
      const header = offsetSec === 0 ? "now" : `${offsetSec.toFixed(1)} s`;
      const lines: { color: string; text: string }[] = [];
      if (this.visible.open) lines.push({ color: colors.open, text: t("chart.tip.open", { value: nearest.opening.toFixed(1) }) });
      if (this.visible.force) lines.push({ color: colors.force, text: t("chart.tip.force", { value: nearest.force.toFixed(2) }) });
      if (this.visible.current) lines.push({ color: colors.current, text: t("chart.tip.current", { value: signedInt(nearest.currentMa) }) });

      ctx.font = "600 10px Consolas, monospace";
      let boxW = ctx.measureText(header).width;
      for (const line of lines) boxW = Math.max(boxW, 11 + ctx.measureText(line.text).width);
      const lineH = 13;
      const boxH = 12 + lineH * (lines.length + 1);
      boxW += 16;
      let boxX = sx + 10;
      if (boxX + boxW > w - 4) boxX = sx - boxW - 10;
      boxX = Math.max(4, Math.min(boxX, w - boxW - 4));
      const boxY = padT + 2;
      roundRectPath(ctx, boxX, boxY, boxW, boxH, 5);
      ctx.fillStyle = colors.tipBg;
      ctx.fill();
      ctx.strokeStyle = colors.tipBorder;
      ctx.lineWidth = 1;
      ctx.stroke();

      ctx.textAlign = "left";
      ctx.textBaseline = "middle";
      ctx.fillStyle = colors.tipInk;
      ctx.fillText(header, boxX + 8, boxY + 6 + lineH / 2);
      for (let i = 0; i < lines.length; i++) {
        const lineY = boxY + 6 + lineH * (i + 1) + lineH / 2;
        ctx.fillStyle = lines[i]!.color;
        ctx.beginPath();
        ctx.arc(boxX + 9, lineY, 2.4, 0, Math.PI * 2);
        ctx.fill();
        ctx.fillText(lines[i]!.text, boxX + 15, lineY);
      }
    }
    ctx.restore();
  }
}
