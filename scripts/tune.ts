/**
 * Controller gain search on the full nonlinear model (drive limits, noise, lag included).
 *   npm run tune
 * Scenarios:
 *   A  worst case: hanging at δ = +0.5 m (20.8° tilt), balancer switched on
 *   B  levelled at δ = 0, slider to +0.5 m, later to −0.3 m (slider rate-limited like in the UI)
 *   C  levelled at δ = +0.2 m, a worker pushes the bundle end down with 1.5 kN for 1 s
 * Cost = time outside ±0.5° after each event + weighted ITAE + residual oscillation + stroke hits.
 */
import { defaultParams, type SimParams } from '../src/sim/params';
import { Simulation } from '../src/sim/simulation';

const DEG = Math.PI / 180;

interface Gains { Kp: number; Ki: number; Kd: number; kPos: number }

function withGains(g: Gains): SimParams {
  const p = defaultParams();
  p.ctrl.Kp = g.Kp; p.ctrl.Ki = g.Ki; p.ctrl.Kd = g.Kd; p.drive.kPos = g.kPos;
  return p;
}

interface Metrics { settle: number[]; peakAfter: number; rmsTail: number; strokeHits: number; cost: number }

function run(g: Gains): Metrics {
  const settle: number[] = [];
  let itae = 0, rmsTail = 0, strokeHits = 0, peakAfter = 0;
  const tol = 0.5 * DEG;

  const watch = (sim: Simulation, dur: number, t0: number, tailFrom: number) => {
    let lastOut = 0;
    const n = Math.round(dur / sim.p.dt);
    let tail = 0, tailN = 0;
    for (let i = 0; i < n; i++) {
      sim.step();
      const tt = sim.t - t0;
      const th = Math.abs(sim.s.th);
      if (th > tol) lastOut = tt;
      itae += tt * th * sim.p.dt;
      if (tt > tailFrom) { tail += th * th; tailN++; peakAfter = Math.max(peakAfter, th); }
      if (Math.abs(sim.s.u) > 0.85) strokeHits += sim.p.dt;
    }
    rmsTail += Math.sqrt(tail / Math.max(1, tailN));
    settle.push(lastOut);
  };

  // A
  { const s = new Simulation(withGains(g)); s.settleStatic(0.5); s.setBalancer(true); watch(s, 40, s.t, 25); }
  // B
  {
    const s = new Simulation(withGains(g)); s.settleStatic(0, 0); s.setBalancer(true); s.advance(2);
    s.setMisalignment(0.5); watch(s, 30, s.t, 20);
    s.setMisalignment(-0.3); watch(s, 30, s.t, 20);
  }
  // C
  {
    const s = new Simulation(withGains(g)); s.settleStatic(0.2, 0.32); s.setBalancer(true); s.advance(5);
    s.push(1.0, 1500); watch(s, 25, s.t, 15);
  }
  const cost =
    settle.reduce((a, b) => a + b, 0) + 0.2 * itae / DEG + 200 * rmsTail / DEG + 50 * strokeHits;
  return { settle, peakAfter, rmsTail, strokeHits, cost };
}

const bounds: Record<keyof Gains, [number, number]> = { Kp: [0, 6], Ki: [0, 3], Kd: [0, 4], kPos: [0.5, 10] };
const keys = Object.keys(bounds) as (keyof Gains)[];
const clamp = (g: Gains): Gains => {
  const o = { ...g };
  for (const k of keys) o[k] = Math.max(bounds[k][0], Math.min(bounds[k][1], o[k]));
  return o;
};

let seed = 7;
const rnd = () => ((seed = (seed * 16807) % 2147483647) / 2147483647);

let best: Gains = { Kp: 2, Ki: 0.6, Kd: 0.6, kPos: 3 };
let bestM = run(best);
console.log('start', best, bestM.cost.toFixed(2), bestM.settle.map((x) => x.toFixed(1)));

// global random search
for (let i = 0; i < 160; i++) {
  const g = clamp(Object.fromEntries(keys.map((k) => [k, bounds[k][0] + rnd() * (bounds[k][1] - bounds[k][0])])) as unknown as Gains);
  const m = run(g);
  if (m.cost < bestM.cost) { best = g; bestM = m; console.log('rand', i, fmt(best), bestM.cost.toFixed(2), bestM.settle.map((x) => x.toFixed(1))); }
}
// local refinement (shrinking random perturbations)
let step = 0.3;
for (let i = 0; i < 240; i++) {
  const g = clamp(Object.fromEntries(keys.map((k) => [k, best[k] * (1 + step * (2 * rnd() - 1)) + 0.02 * (2 * rnd() - 1)])) as unknown as Gains);
  const m = run(g);
  if (m.cost < bestM.cost) { best = g; bestM = m; console.log('local', i, fmt(best), bestM.cost.toFixed(2), bestM.settle.map((x) => x.toFixed(1))); }
  if (i % 60 === 59) step *= 0.5;
}

function fmt(g: Gains) { return keys.map((k) => `${k}=${g[k].toFixed(3)}`).join(' '); }

console.log('\nBEST', fmt(best));
console.log('settling times [s] A, B+0.5, B−0.3, C push:', bestM.settle.map((x) => x.toFixed(2)).join(', '));
console.log('residual rms tilt [deg]:', (bestM.rmsTail / DEG / 4).toFixed(4), ' stroke hits [s]:', bestM.strokeHits.toFixed(3));
