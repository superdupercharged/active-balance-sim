/** Shared lift scenario used by the tuning script and ad-hoc evaluations. */
import type { SimParams } from './params';
import { Simulation } from './simulation';

export interface Result { peak: number; resid: number; duration: number; peakPel: number; energy: number; peakF: number }

export function liftRun(p: SimParams, e: number, speed = p.hoist.defaultSpeed, seed = 1): Result {
  const s = new Simulation(p, seed, e);
  s.hoistSpeed = speed;
  s.setBalancer(true);
  s.advance(1);
  s.setHoist('up');
  const t0 = s.t;
  s.runUntil((x) => x.hoistCmd === 'stop', 600);
  const duration = s.t - t0;
  let resid = 0;
  const n = Math.round(30 / p.dt);
  for (let i = 0; i < n; i++) { s.step(); resid = Math.max(resid, Math.abs(s.s.ps)); }
  const t = s.telemetry();
  return { peak: t.peakTiltHanging, resid, duration, peakPel: t.peakPel, energy: t.energyJ, peakF: t.peakF };
}

