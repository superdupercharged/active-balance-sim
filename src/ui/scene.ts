/** Canvas renderer for the side view: hall, crane + hoist, hook, spreader beam + carriage, slings, bundle, floor. */
import type { SimParams } from '../sim/params';
import { usableStroke } from '../sim/params';
import { derive, type Derived, geometry, type Geometry, type State, type Vec } from '../sim/model';
import type { Telemetry } from '../sim/simulation';
import { staticTilt } from '../sim/sizing';

const DEG = 180 / Math.PI;
/** world window in metres; floor at y = 0 */
const VIEW = { x0: -3.15, x1: 3.15, y0: -0.35, y1: 6.0 };
const TROLLEY_Y = 5.55;

export class Scene {
  private ctx: CanvasRenderingContext2D;
  private W = 0;
  private H = 0;
  private dpr = 1;
  private s = 100;
  private cx = 0;
  private cy = 0;
  private k: Derived;

  constructor(private canvas: HTMLCanvasElement, private p: SimParams) {
    const ctx = canvas.getContext('2d');
    if (!ctx) throw new Error('2D canvas not supported');
    this.ctx = ctx;
    this.k = derive(p.plant);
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
    const vw = VIEW.x1 - VIEW.x0;
    const vh = VIEW.y1 - VIEW.y0;
    this.s = Math.min(this.W / vw, this.H / vh);
    this.cx = this.W / 2;
    this.cy = this.H + VIEW.y0 * this.s; // floor region at the canvas bottom
  }

  private px(v: Vec): Vec {
    return [this.cx + v[0] * this.s, this.cy - v[1] * this.s];
  }

  private world() {
    const { ctx, dpr, s } = this;
    ctx.setTransform(s * dpr, 0, 0, -s * dpr, this.cx * dpr, this.cy * dpr);
  }

  private screen() {
    this.ctx.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);
  }

  private text(t: string, at: Vec, opts: { color?: string; size?: number; align?: CanvasTextAlign; weight?: string; bg?: boolean; dy?: number } = {}) {
    const { ctx } = this;
    this.screen();
    const [x, y] = this.px(at);
    const size = opts.size ?? Math.max(10, Math.min(13, this.s * 0.12));
    ctx.font = `${opts.weight ?? '500'} ${size}px ui-monospace, 'SF Mono', Menlo, monospace`;
    ctx.textAlign = opts.align ?? 'center';
    ctx.textBaseline = 'middle';
    const yy = y + (opts.dy ?? 0);
    if (opts.bg) {
      const w = ctx.measureText(t).width + 10;
      const xx = opts.align === 'left' ? x - 5 : opts.align === 'right' ? x - w + 5 : x - w / 2;
      ctx.fillStyle = 'rgba(11,14,19,0.78)';
      roundRect(ctx, xx, yy - size * 0.8, w, size * 1.6, 5);
      ctx.fill();
    }
    ctx.fillStyle = opts.color ?? '#cfd5df';
    ctx.fillText(t, x, yy);
    this.world();
  }

  draw(tm: Telemetry, s: State) {
    const { ctx, p } = this;
    const pp = p.plant;
    const geo = geometry(pp, this.k, s, tm.yH, tm.e);
    this.screen();
    ctx.clearRect(0, 0, this.W, this.H);
    this.background();
    this.world();
    this.crane(tm.yH);

    // ghost: how the bundle would hang without the balancer
    if (tm.mode === 'active' && tm.phase === 'hanging') {
      const thG = staticTilt(pp, tm.e, 0) - s.ps;
      ctx.save();
      ctx.translate(...geo.bundleCG);
      ctx.rotate(thG);
      ctx.translate(-geo.bundleCG[0], -geo.bundleCG[1]);
      ctx.setLineDash([0.06, 0.05]);
      ctx.lineWidth = 0.015;
      ctx.strokeStyle = 'rgba(154,164,178,0.45)';
      ctx.beginPath();
      geo.corners.forEach((c, i) => (i ? ctx.lineTo(...c) : ctx.moveTo(...c)));
      ctx.closePath();
      ctx.stroke();
      ctx.restore();
    }

    // plumb line through the hook pin
    ctx.save();
    ctx.setLineDash([0.05, 0.06]);
    ctx.lineWidth = 0.012;
    ctx.strokeStyle = 'rgba(242,183,5,0.35)';
    ctx.beginPath();
    ctx.moveTo(0, tm.yH);
    ctx.lineTo(0, 0);
    ctx.stroke();
    ctx.restore();

    this.slings(geo, tm);
    this.beam(s, tm);
    this.bundle(geo, tm);

    this.cgMark(geo.bundleCG, '#ffffff');
    this.cgMark(systemCG(p, geo), '#f2b705');
    this.angle(geo, tm);
    this.clearance(geo, tm);
    this.labels(geo, tm);
    this.screen();
  }

  private background() {
    const { ctx, W, H } = this;
    const g = ctx.createLinearGradient(0, 0, 0, H);
    g.addColorStop(0, '#121823');
    g.addColorStop(1, '#0c1016');
    ctx.fillStyle = g;
    ctx.fillRect(0, 0, W, H);
    this.world();
    ctx.strokeStyle = 'rgba(255,255,255,0.035)';
    ctx.lineWidth = 0.02;
    for (let x = -6; x <= 6; x += 1.5) {
      ctx.beginPath();
      ctx.moveTo(x, 0);
      ctx.lineTo(x, 12);
      ctx.stroke();
    }
    for (let y = 1; y <= 8; y += 1) {
      ctx.beginPath();
      ctx.moveTo(-8, y);
      ctx.lineTo(8, y);
      ctx.stroke();
    }
    // floor slab + edge stripe
    ctx.fillStyle = '#0a0d12';
    ctx.fillRect(-8, -3, 16, 3);
    ctx.fillStyle = '#20262f';
    ctx.fillRect(-8, -0.03, 16, 0.03);
    ctx.save();
    ctx.beginPath();
    ctx.rect(-8, -0.11, 16, 0.08);
    ctx.clip();
    ctx.fillStyle = '#f2b705';
    ctx.fillRect(-8, -0.11, 16, 0.08);
    ctx.fillStyle = '#111';
    for (let x = -8; x < 8; x += 0.3) {
      ctx.beginPath();
      ctx.moveTo(x, -0.11);
      ctx.lineTo(x + 0.15, -0.03);
      ctx.lineTo(x + 0.3, -0.03);
      ctx.lineTo(x + 0.15, -0.11);
      ctx.fill();
    }
    ctx.restore();
  }

  private crane(yH: number) {
    const { ctx } = this;
    const gy0 = TROLLEY_Y + 0.5;
    const gy1 = gy0 + 0.48;
    ctx.fillStyle = '#0d1118';
    ctx.fillRect(-8, gy1, 16, 20);
    ctx.fillStyle = '#2a3340';
    ctx.fillRect(-8, gy0, 16, gy1 - gy0);
    ctx.strokeStyle = '#3a4656';
    ctx.lineWidth = 0.025;
    for (let x = -8; x < 8; x += 0.5) {
      ctx.beginPath();
      ctx.moveTo(x, gy0 + 0.04);
      ctx.lineTo(x + 0.25, gy1 - 0.04);
      ctx.lineTo(x + 0.5, gy0 + 0.04);
      ctx.stroke();
    }
    ctx.fillStyle = '#1d242e';
    ctx.fillRect(-8, gy0, 16, 0.05);
    // trolley with hoist drum
    const ty = TROLLEY_Y;
    ctx.fillStyle = '#d9a404';
    roundRect(ctx, -0.55, ty - 0.02, 1.1, 0.45, 0.06);
    ctx.fill();
    ctx.fillStyle = '#b48700';
    ctx.fillRect(-0.55, ty - 0.02, 1.1, 0.06);
    ctx.fillStyle = '#1b1f26';
    for (const x of [-0.38, 0.38]) {
      ctx.beginPath();
      ctx.arc(x, ty + 0.47, 0.06, 0, Math.PI * 2);
      ctx.fill();
    }
    ctx.fillStyle = '#7a6420';
    ctx.beginPath();
    ctx.arc(0, ty + 0.2, 0.14, 0, Math.PI * 2);
    ctx.fill();
    // ropes down to the hook block
    const blockTop = yH + 0.58;
    ctx.strokeStyle = '#aeb6c2';
    ctx.lineWidth = 0.022;
    for (const x of [-0.11, 0.11]) {
      ctx.beginPath();
      ctx.moveTo(x, ty - 0.02);
      ctx.lineTo(x, blockTop);
      ctx.stroke();
    }
    // hook block
    ctx.fillStyle = '#f2b705';
    roundRect(ctx, -0.18, yH + 0.2, 0.36, 0.38, 0.06);
    ctx.fill();
    ctx.fillStyle = '#1b1f26';
    ctx.beginPath();
    ctx.arc(0, yH + 0.46, 0.07, 0, Math.PI * 2);
    ctx.fill();
    ctx.fillStyle = '#111';
    for (let i = 0; i < 3; i++) ctx.fillRect(-0.18, yH + 0.24 + i * 0.05, 0.36, 0.018);
    // hook
    ctx.strokeStyle = '#c9ced6';
    ctx.lineWidth = 0.05;
    ctx.lineCap = 'round';
    ctx.beginPath();
    ctx.moveTo(-0.1, yH + 0.2);
    ctx.lineTo(-0.1, yH);
    ctx.arc(0, yH, 0.1, Math.PI, 2 * Math.PI + 0.55, false);
    ctx.stroke();
  }

  private slings(geo: Geometry, tm: Telemetry) {
    const { ctx, p } = this;
    const pp = p.plant;
    const wll = pp.slingWLL * pp.g;
    for (let i = 0; i < 2; i++) {
      const A = geo.beamEnds[i];
      const B = geo.belts[i];
      const d = Math.hypot(A[0] - B[0], A[1] - B[1]);
      ctx.strokeStyle = tm.tension[i] > 1 ? slingColor(tm.tension[i] / wll) : '#9aa4b2';
      ctx.lineWidth = 0.075;
      ctx.lineCap = 'butt';
      ctx.beginPath();
      ctx.moveTo(...A);
      if (d < pp.L - 1e-3) {
        // slack belt: sagging curve of the same length (approximation)
        const sag = Math.sqrt(Math.max(0, pp.L * pp.L - d * d)) * 0.55;
        const mid: Vec = [(A[0] + B[0]) / 2 + (i === 0 ? -sag : sag), (A[1] + B[1]) / 2];
        ctx.quadraticCurveTo(mid[0], mid[1], B[0], B[1]);
      } else {
        ctx.lineTo(...B);
      }
      ctx.stroke();
    }
  }

  private beam(s: State, tm: Telemetry) {
    const { ctx, p } = this;
    const pp = p.plant;
    const half = pp.beamLength / 2;
    ctx.save();
    ctx.translate(0, tm.yH);
    ctx.rotate(s.th);
    ctx.translate(0, -pp.h);
    // lug plate
    ctx.fillStyle = '#5d6b7d';
    ctx.beginPath();
    ctx.moveTo(-0.16, 0.13);
    ctx.lineTo(0.16, 0.13);
    ctx.lineTo(0.08, pp.h);
    ctx.arc(0, pp.h, 0.08, 0, Math.PI, false);
    ctx.closePath();
    ctx.fill();
    ctx.fillStyle = '#0c1016';
    ctx.beginPath();
    ctx.arc(0, pp.h, 0.035, 0, Math.PI * 2);
    ctx.fill();
    // beam
    const g = ctx.createLinearGradient(0, 0.13, 0, -0.13);
    g.addColorStop(0, '#6b7a8d');
    g.addColorStop(1, '#3f4a59');
    ctx.fillStyle = g;
    ctx.fillRect(-half, -0.13, 2 * half, 0.26);
    ctx.fillStyle = '#2b333f';
    ctx.fillRect(-half, 0.1, 2 * half, 0.03);
    ctx.fillRect(-half, -0.13, 2 * half, 0.03);
    ctx.strokeStyle = 'rgba(0,0,0,0.25)';
    ctx.lineWidth = 0.012;
    for (let x = -half + 0.25; x < half; x += 0.25) {
      ctx.beginPath();
      ctx.moveTo(x, -0.1);
      ctx.lineTo(x, 0.1);
      ctx.stroke();
    }
    // rail + ticks
    ctx.fillStyle = '#9aa6b5';
    ctx.fillRect(-half, 0.13, 2 * half, 0.025);
    ctx.fillStyle = '#c9ced6';
    for (let x = -1; x <= 1.0001; x += 0.25) ctx.fillRect(x - 0.004, 0.155, 0.008, Math.abs(x) < 1e-6 ? 0.06 : 0.03);
    const lim = usableStroke(pp);
    ctx.fillStyle = 'rgba(248,113,113,0.8)';
    for (const sg of [-1, 1]) {
      ctx.fillRect(sg * (lim + pp.carriageLength / 2) - (sg > 0 ? 0 : 0.05), 0.13, 0.05, 0.07);
      ctx.fillRect(sg * half - (sg > 0 ? 0.035 : 0), -0.16, 0.035, 0.38);
    }
    ctx.fillStyle = '#5d6b7d';
    for (const sg of [-1, 1]) {
      ctx.beginPath();
      ctx.arc(sg * half, 0, 0.05, 0, Math.PI * 2);
      ctx.fill();
    }
    // ideal position marker
    const ui = Math.max(-lim, Math.min(lim, tm.uIdeal));
    ctx.fillStyle = 'rgba(167,139,250,0.9)';
    ctx.beginPath();
    ctx.moveTo(ui, 0.42);
    ctx.lineTo(ui - 0.04, 0.5);
    ctx.lineTo(ui + 0.04, 0.5);
    ctx.fill();
    // carriage (U-saddle, front cheek)
    const u = s.u;
    const cw = pp.carriageLength;
    ctx.save();
    ctx.shadowColor = 'rgba(242,183,5,0.35)';
    ctx.shadowBlur = 12 * this.dpr;
    ctx.fillStyle = '#e0a800';
    roundRect(ctx, u - cw / 2, -0.35, cw, 0.7, 0.025);
    ctx.fill();
    ctx.restore();
    ctx.save();
    roundRect(ctx, u - cw / 2, -0.35, cw, 0.7, 0.025);
    ctx.clip();
    ctx.fillStyle = 'rgba(20,20,20,0.85)';
    for (let y = -0.5; y < 0.5; y += 0.12) {
      ctx.beginPath();
      ctx.moveTo(u - cw / 2, y);
      ctx.lineTo(u + cw / 2, y + 0.12);
      ctx.lineTo(u + cw / 2, y + 0.18);
      ctx.lineTo(u - cw / 2, y + 0.06);
      ctx.fill();
    }
    ctx.fillStyle = '#e0a800';
    ctx.fillRect(u - cw / 2 + 0.02, -0.08, cw - 0.04, 0.16);
    ctx.restore();
    ctx.strokeStyle = '#7a5c00';
    ctx.lineWidth = 0.012;
    roundRect(ctx, u - cw / 2, -0.35, cw, 0.7, 0.025);
    ctx.stroke();
    ctx.fillStyle = '#1b1f26';
    for (const dx of [-0.06, 0.06]) {
      ctx.beginPath();
      ctx.arc(u + dx, 0.18, 0.03, 0, Math.PI * 2);
      ctx.fill();
    }
    if (Math.abs(tm.du) > 0.002) {
      const len = Math.sign(tm.du) * (0.12 + Math.abs(tm.du) * 6);
      ctx.strokeStyle = '#f2b705';
      ctx.fillStyle = '#f2b705';
      ctx.lineWidth = 0.025;
      ctx.beginPath();
      ctx.moveTo(u, -0.46);
      ctx.lineTo(u + len, -0.46);
      ctx.stroke();
      const sg = Math.sign(len);
      ctx.beginPath();
      ctx.moveTo(u + len + sg * 0.06, -0.46);
      ctx.lineTo(u + len, -0.43);
      ctx.lineTo(u + len, -0.49);
      ctx.fill();
    }
    ctx.restore();
  }

  private bundle(geo: Geometry, tm: Telemetry) {
    const { ctx, p } = this;
    const pp = p.plant;
    const H = pp.bundleHeight;
    const top: Vec = [(geo.corners[0][0] + geo.corners[1][0]) / 2, (geo.corners[0][1] + geo.corners[1][1]) / 2];
    ctx.save();
    ctx.translate(...top);
    ctx.rotate(Math.atan2(geo.b1[1], geo.b1[0]));
    const half = pp.bundleLength / 2;
    ctx.save();
    ctx.shadowColor = 'rgba(199,122,69,0.25)';
    ctx.shadowBlur = 18 * this.dpr;
    ctx.fillStyle = '#9b5a31';
    ctx.fillRect(-half, -H, 2 * half, H);
    ctx.restore();
    const g = ctx.createLinearGradient(0, 0, 0, -H);
    g.addColorStop(0, '#f0b080');
    g.addColorStop(0.25, '#d48752');
    g.addColorStop(0.7, '#a9603a');
    g.addColorStop(1, '#6e3a20');
    ctx.fillStyle = g;
    ctx.fillRect(-half, -H, 2 * half, H);
    const rows = 7;
    for (let r = 1; r < rows; r++) {
      const y = -(r / rows) * H;
      ctx.strokeStyle = 'rgba(70,30,10,0.45)';
      ctx.lineWidth = 0.008;
      ctx.beginPath();
      ctx.moveTo(-half, y);
      ctx.lineTo(half, y);
      ctx.stroke();
    }
    for (const sg of [-1, 1]) {
      ctx.fillStyle = '#5a2f18';
      ctx.fillRect(sg > 0 ? half - 0.04 : -half, -H, 0.04, H);
      for (let r = 0; r < rows; r++) {
        ctx.fillStyle = '#e8a676';
        ctx.beginPath();
        ctx.arc(sg * (half - 0.02), -((r + 0.5) / rows) * H, 0.022, 0, Math.PI * 2);
        ctx.fill();
        ctx.fillStyle = '#2a160b';
        ctx.beginPath();
        ctx.arc(sg * (half - 0.02), -((r + 0.5) / rows) * H, 0.012, 0, Math.PI * 2);
        ctx.fill();
      }
    }
    // ideal belt marks + belts
    ctx.fillStyle = 'rgba(255,255,255,0.25)';
    for (const x of [-1, 1]) ctx.fillRect(x - 0.005, 0, 0.01, 0.08);
    const wll = pp.slingWLL * pp.g;
    for (let i = 0; i < 2; i++) {
      const x = (i === 0 ? -1 : 1) + tm.e;
      ctx.fillStyle = tm.tension[i] > 1 ? slingColor(tm.tension[i] / wll) : '#9aa4b2';
      ctx.fillRect(x - 0.05, -H - 0.015, 0.1, H + 0.03);
      ctx.fillStyle = 'rgba(0,0,0,0.25)';
      ctx.fillRect(x - 0.05, -H - 0.015, 0.012, H + 0.03);
    }
    ctx.restore();
  }

  private cgMark(at: Vec, color: string) {
    const { ctx } = this;
    const r = 0.075;
    ctx.save();
    ctx.translate(at[0], at[1]);
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.arc(0, 0, r, 0, Math.PI * 2);
    ctx.fill();
    ctx.fillStyle = '#0c1016';
    for (const a0 of [0, Math.PI]) {
      ctx.beginPath();
      ctx.moveTo(0, 0);
      ctx.arc(0, 0, r, a0, a0 + Math.PI / 2);
      ctx.closePath();
      ctx.fill();
    }
    ctx.strokeStyle = '#0c1016';
    ctx.lineWidth = 0.012;
    ctx.beginPath();
    ctx.arc(0, 0, r, 0, Math.PI * 2);
    ctx.stroke();
    ctx.restore();
  }

  private angle(geo: Geometry, tm: Telemetry) {
    const { ctx, p } = this;
    const tol = p.ctrl.tolerance;
    const th = tm.ps;
    if (tm.phase === 'slack') return;
    const col = Math.abs(th) <= tol ? '#34d399' : Math.abs(th) <= 4 * tol ? '#fbbf24' : '#f87171';
    const left = th >= 0;
    const o = left ? geo.corners[3] : geo.corners[2];
    const a0 = left ? 0 : Math.PI;
    const a1 = left ? th : Math.PI + th;
    const R = 1.5;
    const dir = left ? 1 : -1;
    ctx.save();
    ctx.setLineDash([0.06, 0.05]);
    ctx.strokeStyle = 'rgba(231,234,240,0.4)';
    ctx.lineWidth = 0.012;
    ctx.beginPath();
    ctx.moveTo(o[0] - dir * 0.2, o[1]);
    ctx.lineTo(o[0] + dir * (R + 0.3), o[1]);
    ctx.stroke();
    ctx.restore();
    ctx.strokeStyle = col;
    ctx.lineWidth = 0.025;
    ctx.beginPath();
    ctx.arc(o[0], o[1], R, Math.min(a0, a1), Math.max(a0, a1));
    ctx.stroke();
    const lp: Vec = [o[0] + dir * (R + 0.05), o[1] < 0.3 ? o[1] + 0.8 : o[1] - 0.18];
    const d = th * DEG;
    this.text(`θ ${d >= 0 ? '+' : '−'}${Math.abs(d).toFixed(2)}°`, lp, { color: col, bg: true, weight: '700', align: left ? 'left' : 'right' });
  }

  private clearance(geo: Geometry, tm: Telemetry) {
    if (tm.clearance < 0.02) return;
    const { ctx } = this;
    const low = geo.corners[2][1] < geo.corners[3][1] ? geo.corners[2] : geo.corners[3];
    const x = low[0] + (low === geo.corners[2] ? 0.25 : -0.25);
    ctx.strokeStyle = 'rgba(96,165,250,0.8)';
    ctx.fillStyle = 'rgba(96,165,250,0.8)';
    ctx.lineWidth = 0.012;
    ctx.beginPath();
    ctx.moveTo(x, 0);
    ctx.lineTo(x, low[1]);
    ctx.stroke();
    for (const [y, d] of [[0, 1], [low[1], -1]] as const) {
      ctx.beginPath();
      ctx.moveTo(x, y);
      ctx.lineTo(x - 0.04, y + d * 0.07);
      ctx.lineTo(x + 0.04, y + d * 0.07);
      ctx.fill();
    }
    this.text(`${(tm.clearance * 100).toFixed(0)} cm`, [x, low[1] / 2], { color: '#93c5fd', bg: true, size: 11, align: low === geo.corners[2] ? 'left' : 'right', dy: 0 });
  }

  private labels(geo: Geometry, tm: Telemetry) {
    const pp = this.p.plant;
    const wll = pp.slingWLL * pp.g;
    for (let i = 0; i < 2; i++) {
      const A = geo.beamEnds[i];
      const B = geo.belts[i];
      const mid: Vec = [(A[0] + B[0]) / 2 + (i === 0 ? -0.16 : 0.16), (A[1] + B[1]) / 2];
      const t = tm.tension[i];
      const al = i === 0 ? 'right' : 'left';
      this.text(t > 1 ? `${(t / 1000).toFixed(1)} kN` : 'slack', mid, { align: al, color: t > 1 ? slingColor(t / wll) : '#8a94a6', bg: true });
      if (t > 1) this.text(`${(t / pp.g / 1000).toFixed(2)} t`, mid, { align: al, color: '#8a94a6', size: 10, dy: 16 });
    }
    // belt positions on the bundle, below the bundle
    const beltPos = [1 + tm.e, 3 + tm.e];
    for (let i = 0; i < 2; i++) {
      const b = geo.belts[i];
      const below: Vec = [b[0] - (pp.bundleHeight + 0.2) * geo.bn[0], b[1] - (pp.bundleHeight + 0.2) * geo.bn[1]];
      if (below[1] > 0.12) this.text(`${beltPos[i].toFixed(2)} m`, below, { color: '#e7eaf0', bg: true, size: 11 });
    }
    const cLbl: Vec = [geo.carriage[0] - 0.62 * geo.n[0], geo.carriage[1] - 0.62 * geo.n[1]];
    const u = Math.abs(tm.u) < 0.0005 ? 0 : tm.u;
    this.text(`${(pp.mc / 1000).toFixed(1)} t · u ${u >= 0 ? '+' : '−'}${Math.abs(u).toFixed(3)} m`, cLbl, { color: '#f2b705', bg: true, weight: '700' });
  }
}

function systemCG(p: SimParams, geo: Geometry): Vec {
  const pp = p.plant;
  const m = [pp.beamMass, pp.mc, pp.M];
  const pts = [geo.beamCenter, geo.carriage, geo.bundleCG];
  const mt = m[0] + m[1] + m[2];
  return [
    (m[0] * pts[0][0] + m[1] * pts[1][0] + m[2] * pts[2][0]) / mt,
    (m[0] * pts[0][1] + m[1] * pts[1][1] + m[2] * pts[2][1]) / mt,
  ];
}

/** Sling colour by utilisation of its WLL: grey → amber → red. */
export function slingColor(util: number): string {
  const u = Math.max(0, Math.min(1.2, util));
  if (u < 0.6) return '#d7dce4';
  if (u < 0.9) return '#fbbf24';
  return '#f87171';
}

function roundRect(ctx: CanvasRenderingContext2D, x: number, y: number, w: number, h: number, r: number) {
  ctx.beginPath();
  ctx.moveTo(x + r, y);
  ctx.arcTo(x + w, y, x + w, y + h, r);
  ctx.arcTo(x + w, y + h, x, y + h, r);
  ctx.arcTo(x, y + h, x, y, r);
  ctx.arcTo(x, y, x + w, y, r);
  ctx.closePath();
}
