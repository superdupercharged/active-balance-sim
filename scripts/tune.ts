/**
 * Gain search for the quasi-static balancer on the full lift (floor contact, elastic slings, drive limits, noise).
 *   npm run tune
 * Each scenario: bundle on the floor with misalignment δ, balancer on, lift to 1 m clearance at the given speed,
 * hold 30 s. Cost = peak tilt while hanging (dominant) + residual swing + lift duration.
 */
import { defaultParams, type SimParams } from '../src/sim/params';
import { liftRun, type Result } from '../src/sim/scenarios';

const DEG = Math.PI / 180;
const scen: [number, number][] = [[0.5, 2 / 60], [0.25, 2 / 60], [-0.4, 2 / 60], [0.1, 2 / 60], [0.5, 4 / 60]];

function cost(p: SimParams) {
  let c = 0;
  const rs: Result[] = [];
  for (const [e, v] of scen) {
    const r = liftRun(p, e, v);
    rs.push(r);
    c += 10 * (r.peak / DEG) + 20 * (r.resid / DEG) + r.duration / 30;
  }
  return { c, rs };
}

{
  let best: { c: number; g: number[] } = { c: Infinity, g: [] };
  for (const Kfast of [2, 4, 8])
    for (const tauFast of [0.1, 0.3])
      for (const K of [0.1, 0.2, 0.35, 0.5])
        for (const tauFilter of [1, 2, 3]) {
          const p = defaultParams();
          Object.assign(p.ctrl, { Kfast, tauFast, K, tauFilter });
          const { c, rs } = cost(p);
          if (c < best.c) {
            best = { c, g: [Kfast, tauFast, K, tauFilter] };
            console.log(`Kfast=${Kfast} tauFast=${tauFast} K=${K} tauFilter=${tauFilter} cost=${c.toFixed(2)}`,
              rs.map((r) => `${(r.peak / DEG).toFixed(2)}°/${(r.resid / DEG).toFixed(2)}°/${r.duration.toFixed(0)}s`).join('  '));
          }
        }
  console.log('BEST', best);
}
