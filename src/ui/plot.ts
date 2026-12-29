/** Real-time scrolling plot: tilt vs. tolerance band (top), carriage position vs. ideal (bottom). */
const DEG = 180 / Math.PI;

interface Sample { t: number; th: number; u: number; ui: number; ur: number }
interface Marker { t: number; label: string }

export class Plot {
  private ctx: CanvasRenderingContext2D;
  private buf: Sample[] = [];
  private markers: Marker[] = [];
  private W = 0;
  private H = 0;
  private dpr = 1;
  window = 30;
  /** 'auto' scales to the data, 'tol' zooms to ±2° around the tolerance band */
  zoom: 'auto' | 'tol' = 'auto';

  constructor(private canvas: HTMLCanvasElement, private tolDeg: number, private stroke: number) {
    const ctx = canvas.getContext('2d');
    if (!ctx) throw new Error('2D canvas not supported');
    this.ctx = ctx;
    new ResizeObserver(() => this.resize()).observe(canvas);
    this.resize();
  }

  private resize() {
    const r = this.canvas.getBoundingClientRect();
    this.dpr = Math.min(window.devicePixelRatio || 1, 2);
    this.W = r.width;
    this.H = r.height;
    this.canvas.width = Math.round(r.width * this.dpr);
    this.canvas.height = Math.round(r.height * this.dpr);
  }

  reset() {
    this.buf = [];
    this.markers = [];
  }

  push(s: Sample) {
    this.buf.push(s);
    const cut = s.t - this.window - 1;
    while (this.buf.length && this.buf[0].t < cut) this.buf.shift();
    while (this.markers.length && this.markers[0].t < cut) this.markers.shift();
  }

  mark(t: number, label: string) {
    this.markers.push({ t, label });
  }

  draw() {
    const { ctx, W, H, dpr } = this;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, W, H);
    if (!this.buf.length) return;
    const tNow = this.buf[this.buf.length - 1].t;
    const t0 = tNow - this.window;
    const padL = 52;
    const padR = 12;
    const gap = 26;
    const top = 8;
    const bottom = 22;
    const h1 = (H - top - bottom - gap) * 0.58;
    const h2 = H - top - bottom - gap - h1;
    const pw = W - padL - padR;
    const X = (t: number) => padL + ((t - t0) / this.window) * pw;
    ctx.font = "11px ui-monospace, 'SF Mono', Menlo, monospace";

    // ---------- tilt pane ----------
    let thMax = 0;
    for (const s of this.buf) if (s.t >= t0) thMax = Math.max(thMax, Math.abs(s.th * DEG));
    const yr = this.zoom === 'tol' ? 2 : niceRange(Math.max(2, thMax * 1.12));
    const y1 = top;
    const Y1 = (v: number) => y1 + h1 / 2 - (v / yr) * (h1 / 2);
    this.frame(padL, y1, pw, h1);
    // tolerance band
    ctx.fillStyle = 'rgba(52,211,153,0.16)';
    ctx.fillRect(padL, Y1(this.tolDeg), pw, Y1(-this.tolDeg) - Y1(this.tolDeg));
    ctx.strokeStyle = 'rgba(52,211,153,0.55)';
    ctx.setLineDash([4, 3]);
    for (const v of [this.tolDeg, -this.tolDeg]) this.hline(padL, pw, Y1(v));
    ctx.setLineDash([]);
    this.yTicks(padL, yr, Y1, '°');
    // out-of-tolerance shading + line
    ctx.lineWidth = 2;
    ctx.lineJoin = 'round';
    ctx.save();
    ctx.beginPath();
    ctx.rect(padL, y1, pw, h1);
    ctx.clip();
    this.series(X, Y1, (s) => s.th * DEG, t0, (v) => (Math.abs(v) <= this.tolDeg ? '#34d399' : '#f2b705'));
    ctx.restore();
    this.paneLabel(padL, y1, 'tilt θ [°]');

    // ---------- carriage pane ----------
    const y2 = top + h1 + gap;
    const Y2 = (v: number) => y2 + h2 / 2 - (v / 1.0) * (h2 / 2);
    this.frame(padL, y2, pw, h2);
    ctx.strokeStyle = 'rgba(248,113,113,0.5)';
    ctx.setLineDash([3, 3]);
    for (const v of [this.stroke, -this.stroke]) this.hline(padL, pw, Y2(v));
    ctx.setLineDash([]);
    this.yTicks(padL, 1, Y2, ' m', [-1, -0.5, 0, 0.5, 1]);
    ctx.lineWidth = 1;
    this.series(X, Y2, (s) => s.ur, t0, () => 'rgba(154,164,178,0.8)');
    ctx.setLineDash([5, 4]);
    ctx.lineWidth = 1.5;
    this.series(X, Y2, (s) => s.ui, t0, () => '#a78bfa');
    ctx.setLineDash([]);
    ctx.lineWidth = 2;
    this.series(X, Y2, (s) => s.u, t0, () => '#60a5fa');
    this.paneLabel(padL, y2, 'carriage u [m]');

    // markers
    for (const m of this.markers) {
      if (m.t < t0) continue;
      const x = X(m.t);
      ctx.strokeStyle = 'rgba(231,234,240,0.25)';
      ctx.setLineDash([2, 3]);
      ctx.beginPath();
      ctx.moveTo(x, top);
      ctx.lineTo(x, y2 + h2);
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.fillStyle = 'rgba(231,234,240,0.7)';
      ctx.textAlign = 'left';
      ctx.textBaseline = 'top';
      ctx.fillText(m.label, x + 4, top + 16);
    }

    // time axis
    ctx.fillStyle = '#8a94a6';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'top';
    for (let s = 0; s <= this.window; s += 5) {
      const x = padL + (s / this.window) * pw;
      ctx.fillText(s === this.window ? 'now' : `−${this.window - s}s`, x, y2 + h2 + 6);
    }
  }

  private frame(x: number, y: number, w: number, h: number) {
    const { ctx } = this;
    ctx.fillStyle = '#0f141b';
    ctx.fillRect(x, y, w, h);
    ctx.strokeStyle = '#212836';
    ctx.lineWidth = 1;
    ctx.strokeRect(x + 0.5, y + 0.5, w - 1, h - 1);
  }

  private hline(x: number, w: number, y: number) {
    const { ctx } = this;
    ctx.beginPath();
    ctx.moveTo(x, y);
    ctx.lineTo(x + w, y);
    ctx.stroke();
  }

  private paneLabel(x: number, y: number, t: string) {
    const { ctx } = this;
    ctx.fillStyle = '#8a94a6';
    ctx.textAlign = 'left';
    ctx.textBaseline = 'top';
    ctx.fillText(t, x + 6, y + 4);
  }

  private yTicks(padL: number, range: number, Y: (v: number) => number, unit: string, fixed?: number[]) {
    const { ctx } = this;
    const ticks = fixed ?? [-range, -range / 2, 0, range / 2, range];
    ctx.fillStyle = '#8a94a6';
    ctx.textAlign = 'right';
    ctx.textBaseline = 'middle';
    for (const v of ticks) {
      const y = Y(v);
      ctx.fillText(`${fmt(v)}${unit}`, padL - 6, y);
      ctx.strokeStyle = 'rgba(255,255,255,0.05)';
      this.hline(padL, this.W - padL - 12, y);
    }
  }

  private series(X: (t: number) => number, Y: (v: number) => number, f: (s: Sample) => number, t0: number, color: (v: number) => string) {
    const { ctx } = this;
    let prev: Sample | null = null;
    let col = '';
    for (const s of this.buf) {
      if (s.t < t0) {
        prev = s;
        continue;
      }
      const v = f(s);
      const c = color(v);
      if (!prev) {
        prev = s;
        continue;
      }
      if (c !== col) {
        if (col) ctx.stroke();
        ctx.strokeStyle = c;
        col = c;
        ctx.beginPath();
        ctx.moveTo(X(Math.max(prev.t, t0)), Y(f(prev)));
      }
      ctx.lineTo(X(s.t), Y(v));
      prev = s;
    }
    if (col) ctx.stroke();
  }
}

function niceRange(v: number): number {
  const steps = [2, 3, 5, 8, 10, 15, 20, 25, 30];
  for (const s of steps) if (v <= s) return s;
  return Math.ceil(v / 10) * 10;
}

function fmt(v: number): string {
  if (v === 0) return '0';
  const a = Math.abs(v);
  const s = a >= 10 ? a.toFixed(0) : a >= 1 ? a.toFixed(a % 1 ? 1 : 0) : a.toFixed(2);
  return (v < 0 ? '−' : '+') + s;
}
