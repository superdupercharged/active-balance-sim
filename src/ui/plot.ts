/** Real-time scrolling plot: bundle tilt vs. tolerance band, carriage position vs. ideal, drive power. */
const DEG = 180 / Math.PI;

export interface Sample { t: number; th: number; u: number; ui: number; P: number }
interface Marker { t: number; label: string }

export class Plot {
  private ctx: CanvasRenderingContext2D;
  private buf: Sample[] = [];
  private markers: Marker[] = [];
  private W = 0;
  private H = 0;
  private dpr = 1;
  window = 90;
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
    const padL = 56;
    const padR = 12;
    const gap = 18;
    const top = 6;
    const bottom = 22;
    const avail = H - top - bottom - 2 * gap;
    const hs = [avail * 0.44, avail * 0.3, avail * 0.26];
    const ys = [top, top + hs[0] + gap, top + hs[0] + hs[1] + 2 * gap];
    const pw = W - padL - padR;
    const X = (t: number) => padL + ((t - t0) / this.window) * pw;
    ctx.font = "11px ui-monospace, 'SF Mono', Menlo, monospace";
    const vis = this.buf.filter((s) => s.t >= t0);

    // tilt
    let thMax = 0;
    for (const s of vis) thMax = Math.max(thMax, Math.abs(s.th * DEG));
    const yr = this.zoom === 'tol' ? 2 : niceRange(Math.max(2, thMax * 1.12));
    const Y1 = (v: number) => ys[0] + hs[0] / 2 - (v / yr) * (hs[0] / 2);
    this.frame(padL, ys[0], pw, hs[0]);
    ctx.fillStyle = 'rgba(52,211,153,0.16)';
    ctx.fillRect(padL, Y1(this.tolDeg), pw, Y1(-this.tolDeg) - Y1(this.tolDeg));
    ctx.strokeStyle = 'rgba(52,211,153,0.55)';
    ctx.setLineDash([4, 3]);
    for (const v of [this.tolDeg, -this.tolDeg]) this.hline(padL, pw, Y1(v));
    ctx.setLineDash([]);
    this.yTicks(padL, [-yr, -yr / 2, 0, yr / 2, yr], Y1, '°');
    ctx.lineWidth = 2;
    ctx.lineJoin = 'round';
    this.clip(padL, ys[0], pw, hs[0], () =>
      this.series(X, Y1, (s) => s.th * DEG, t0, (v) => (Math.abs(v) <= this.tolDeg ? '#34d399' : '#f2b705')),
    );
    this.paneLabel(padL, ys[0], 'bundle tilt θ [°]');

    // carriage
    const Y2 = (v: number) => ys[1] + hs[1] / 2 - v * (hs[1] / 2);
    this.frame(padL, ys[1], pw, hs[1]);
    ctx.strokeStyle = 'rgba(248,113,113,0.5)';
    ctx.setLineDash([3, 3]);
    for (const v of [this.stroke, -this.stroke]) this.hline(padL, pw, Y2(v));
    ctx.setLineDash([5, 4]);
    ctx.lineWidth = 1.5;
    this.series(X, Y2, (s) => s.ui, t0, () => '#a78bfa');
    ctx.setLineDash([]);
    ctx.lineWidth = 2;
    this.series(X, Y2, (s) => s.u, t0, () => '#60a5fa');
    this.yTicks(padL, [-1, 0, 1], Y2, ' m');
    this.paneLabel(padL, ys[1], 'carriage u [m]');

    // power
    let pMax = 0;
    for (const s of vis) pMax = Math.max(pMax, Math.abs(s.P));
    const pr = nicePower(Math.max(50, pMax * 1.15));
    const Y3 = (v: number) => ys[2] + hs[2] - (Math.max(0, v) / pr) * hs[2];
    this.frame(padL, ys[2], pw, hs[2]);
    ctx.lineWidth = 1.5;
    this.series(X, Y3, (s) => s.P, t0, () => '#fb923c');
    this.yTicks(padL, [0, pr / 2, pr], Y3, ' W', true);
    this.paneLabel(padL, ys[2], 'drive power (electrical) [W]');

    // markers
    let lastX = -1e9;
    let lane = 0;
    for (const m of this.markers) {
      if (m.t < t0) continue;
      const x = X(m.t);
      ctx.strokeStyle = 'rgba(231,234,240,0.25)';
      ctx.setLineDash([2, 3]);
      ctx.beginPath();
      ctx.moveTo(x, top);
      ctx.lineTo(x, ys[2] + hs[2]);
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.fillStyle = 'rgba(231,234,240,0.75)';
      ctx.textAlign = 'left';
      ctx.textBaseline = 'top';
      lane = x - lastX < 90 ? (lane + 1) % 3 : 0;
      lastX = x;
      ctx.fillText(m.label, x + 4, top + 18 + lane * 13);
    }
    ctx.fillStyle = '#8a94a6';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'top';
    for (let s = 0; s <= this.window; s += 15) {
      const x = padL + (s / this.window) * pw;
      ctx.fillText(s === this.window ? 'now' : `−${this.window - s}s`, x, ys[2] + hs[2] + 6);
    }
  }

  private clip(x: number, y: number, w: number, h: number, f: () => void) {
    const { ctx } = this;
    ctx.save();
    ctx.beginPath();
    ctx.rect(x, y, w, h);
    ctx.clip();
    f();
    ctx.restore();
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

  private yTicks(padL: number, ticks: number[], Y: (v: number) => number, unit: string, plain = false) {
    const { ctx } = this;
    ctx.fillStyle = '#8a94a6';
    ctx.textAlign = 'right';
    ctx.textBaseline = 'middle';
    for (const v of ticks) {
      const y = Y(v);
      ctx.fillText(`${plain ? v.toFixed(0) : fmt(v)}${unit}`, padL - 6, y);
      ctx.strokeStyle = 'rgba(255,255,255,0.05)';
      this.hline(padL, this.W - padL - 12, y);
    }
  }

  private series(X: (t: number) => number, Y: (v: number) => number, f: (s: Sample) => number, t0: number, color: (v: number) => string) {
    const { ctx } = this;
    let prev: Sample | null = null;
    let col = '';
    for (const s of this.buf) {
      if (s.t < t0 || !prev) {
        prev = s;
        continue;
      }
      const v = f(s);
      const c = color(v);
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
  for (const s of [2, 3, 5, 8, 10, 15, 20, 25, 30]) if (v <= s) return s;
  return Math.ceil(v / 10) * 10;
}

function nicePower(v: number): number {
  for (const s of [50, 100, 200, 300, 500, 800, 1000, 1500, 2000]) if (v <= s) return s;
  return Math.ceil(v / 1000) * 1000;
}

function fmt(v: number): string {
  if (v === 0) return '0';
  const a = Math.abs(v);
  const s = a >= 10 ? a.toFixed(0) : a >= 1 ? a.toFixed(a % 1 ? 1 : 0) : a.toFixed(2);
  return (v < 0 ? '−' : '+') + s;
}
