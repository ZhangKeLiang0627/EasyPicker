// 60-second rolling strip chart: opening %, force N, current A.

interface Sample {
  t: number;
  opening: number;
  force: number;
  current: number;
}

const WINDOW_MS = 60_000;
const OPEN_MAX = 100;
const FORCE_MAX = 12;
const CURRENT_MAX = 1.2;

const COLORS = {
  open: "#ff8c3a",
  force: "#37d3c4",
  current: "#9d8cff",
  grid: "rgba(255,255,255,0.06)",
  axis: "rgba(255,255,255,0.16)",
  label: "#5d6a7c",
};

export class StripChart {
  private ctx: CanvasRenderingContext2D;
  private samples: Sample[] = [];
  private lastValue: { opening: number; force: number; current: number } | null = null;
  private dpr = 1;
  private cssW = 0;
  private cssH = 0;
  private resizeObserver: ResizeObserver;

  constructor(private canvas: HTMLCanvasElement) {
    const ctx = canvas.getContext("2d");
    if (!ctx) throw new Error("2d canvas unavailable");
    this.ctx = ctx;
    this.resizeObserver = new ResizeObserver(() => this.resize());
    this.resizeObserver.observe(canvas.parentElement ?? canvas);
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
    this.lastValue = null;
    this.draw();
  }

  push(t: number, opening: number, force: number, current: number): void {
    this.lastValue = { opening, force, current };
    this.samples.push({ t, opening, force, current });
    const cutoff = t - WINDOW_MS;
    while (this.samples.length > 0 && this.samples[0]!.t < cutoff) {
      this.samples.shift();
    }
    this.draw();
  }

  private draw(): void {
    const ctx = this.ctx;
    const w = this.cssW;
    const h = this.cssH;
    if (w <= 0 || h <= 0) return;
    ctx.save();
    ctx.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);

    const padL = 4;
    const padR = 30;
    const padT = 4;
    const padB = 16;
    const plotW = w - padL - padR;
    const plotH = h - padT - padB;
    if (plotW <= 10 || plotH <= 10) {
      ctx.restore();
      return;
    }
    const xOf = (t: number, now: number) => padL + plotW * Math.max(0, Math.min(1, 1 - (now - t) / WINDOW_MS));
    const yOf = (v: number) => padT + plotH * (1 - Math.max(0, Math.min(1, v)));

    // Horizontal grid.
    ctx.lineWidth = 1;
    ctx.strokeStyle = COLORS.grid;
    ctx.beginPath();
    for (let i = 0; i <= 3; i++) {
      const y = Math.round(padT + (plotH * i) / 3) + 0.5;
      ctx.moveTo(padL, y);
      ctx.lineTo(padL + plotW, y);
    }
    ctx.stroke();

    // Vertical time grid (every 10 s).
    const now = performance.now();
    ctx.font = "9px Consolas, monospace";
    ctx.fillStyle = COLORS.label;
    ctx.textAlign = "center";
    ctx.textBaseline = "top";
    ctx.beginPath();
    for (let s = 0; s <= 60; s += 10) {
      const x = padL + plotW * (1 - s / 60);
      const xr = Math.round(x) + 0.5;
      if (s > 0 && s < 60) {
        ctx.moveTo(xr, padT);
        ctx.lineTo(xr, padT + plotH);
      }
      if (s % 20 === 0) {
        ctx.fillText(s === 0 ? "now" : `-${s}s`, x, padT + plotH + 3);
      }
    }
    ctx.strokeStyle = COLORS.grid;
    ctx.stroke();

    // Series.
    const series: Array<{ key: "opening" | "force" | "current"; color: string; max: number; width: number }> = [
      { key: "opening", color: COLORS.open, max: OPEN_MAX, width: 1.6 },
      { key: "force", color: COLORS.force, max: FORCE_MAX, width: 1.4 },
      { key: "current", color: COLORS.current, max: CURRENT_MAX, width: 1.3 },
    ];
    for (const s of series) {
      if (this.samples.length === 0) break;
      ctx.strokeStyle = s.color;
      ctx.lineWidth = s.width;
      ctx.lineJoin = "round";
      ctx.lineCap = "round";
      ctx.beginPath();
      for (let i = 0; i < this.samples.length; i++) {
        const sample = this.samples[i]!;
        const x = xOf(sample.t, now);
        const y = yOf(sample[s.key] / s.max);
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      }
      // Extend the last value to "now" so gaps are visible as flat/absent segments.
      const last = this.samples[this.samples.length - 1]!;
      if (now - last.t < 300) {
        ctx.lineTo(xOf(now, now), yOf(last[s.key] / s.max));
      }
      ctx.stroke();

      // Right-side current-value tick markers.
      const latest = this.lastValue;
      if (latest) {
        const v = latest[s.key] / s.max;
        const y = yOf(v);
        ctx.fillStyle = s.color;
        ctx.beginPath();
        ctx.arc(padL + plotW + 8, y, 2.5, 0, Math.PI * 2);
        ctx.fill();
      }
    }
    ctx.restore();
  }
}
