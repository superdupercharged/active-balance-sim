import { describe, expect, it } from 'vitest';
import { defaultParams } from '../src/sim/params';
import { accelerations, derive, energy, type MechState } from '../src/sim/model';
import { Simulation } from '../src/sim/simulation';
import { idealCarriage, maxCorrectable, requiredMass, restoringD, staticTilt } from '../src/sim/sizing';

const DEG = Math.PI / 180;
const p = defaultParams();
const k = derive(p.plant);

describe('sizing', () => {
  it('matches the numbers in docs/physics.md', () => {
    expect(restoringD(p.plant)).toBeCloseTo(5270, 6);
    expect(requiredMass(p.plant)).toBeCloseTo(2352.94, 1);
    expect(maxCorrectable(p.plant)).toBeCloseTo(0.53125, 5);
    expect(staticTilt(p.plant, 0.5) / DEG).toBeCloseTo(20.78, 2);
    expect(idealCarriage(p.plant, 0.5)).toBeCloseTo(0.8, 6);
  });
});

describe('equations of motion', () => {
  it('static equilibrium from the EOM equals the closed-form tilt', () => {
    for (const [e, u] of [[0.5, 0], [0.2, 0.1], [-0.4, -0.2]]) {
      const s: MechState = { th: staticTilt(p.plant, e, u), ph: 0, u, dth: 0, dph: 0, du: 0 };
      const Fhold = p.plant.mc * p.plant.g * Math.sin(s.th); // force holding the carriage
      const acc = accelerations(p.plant, k, s, e, { Fu: Fhold, Qth: 0, Qph: 0 });
      for (const a of acc) expect(Math.abs(a)).toBeLessThan(1e-9);
    }
  });

  it('conserves energy without damping, drive or friction', () => {
    const pp = { ...p.plant, zetaPitch: 0, zetaSway: 0 };
    const kk = derive(pp);
    let s: MechState = { th: 0.02, ph: -0.1, u: 0.2, dth: 0, dph: 0.2, du: -0.1 };
    const e = 0.3;
    const E0 = energy(pp, kk, s, e);
    const dt = 0.0005;
    const f = (x: MechState) => accelerations(pp, kk, x, e, { Fu: 0, Qth: 0, Qph: 0 });
    for (let i = 0; i < 3000; i++) {
      // RK4
      const add = (a: MechState, d: number[], h: number): MechState => ({
        th: a.th + h * d[0], ph: a.ph + h * d[1], u: a.u + h * d[2], dth: a.dth + h * d[3], dph: a.dph + h * d[4], du: a.du + h * d[5],
      });
      const der = (a: MechState) => [a.dth, a.dph, a.du, ...f(a)];
      const k1 = der(s), k2 = der(add(s, k1, dt / 2)), k3 = der(add(s, k2, dt / 2)), k4 = der(add(s, k3, dt));
      s = add(s, k1.map((v, j) => (v + 2 * k2[j] + 2 * k3[j] + k4[j]) / 6), dt);
    }
    // 1.5 s of free motion: the unbraked carriage slides along the tilted rail while pitch and sway exchange energy
    expect(Math.abs(energy(pp, kk, s, e) - E0)).toBeLessThan(1e-3);
  });

  it('balancer off: the bundle hangs at the analytic tilt and the carriage stays parked', () => {
    const sim = new Simulation();
    sim.settleStatic(0.5, 0);
    sim.advance(5);
    expect(sim.s.th / DEG).toBeCloseTo(20.78, 1);
    expect(Math.abs(sim.s.u)).toBeLessThan(0.002);
  });
});

describe('closed loop', () => {
  it('levels the worst case (δ = +0.5 m) within tolerance in < 10 s and stays there', () => {
    const sim = new Simulation();
    sim.settleStatic(0.5, 0);
    sim.setBalancer(true);
    sim.advance(10);
    let maxTh = 0;
    for (let i = 0; i < 20000; i++) { sim.step(); maxTh = Math.max(maxTh, Math.abs(sim.s.th)); }
    expect(maxTh).toBeLessThan(p.ctrl.tolerance);
    expect(sim.s.u).toBeCloseTo(0.8, 2);
  });

  it('follows slider changes over the full ±0.5 m range', () => {
    const sim = new Simulation();
    sim.settleStatic(0, 0);
    sim.setBalancer(true);
    for (const e of [-0.5, 0.35, 0.5, -0.1]) {
      sim.setMisalignment(e);
      sim.advance(20);
      expect(Math.abs(sim.s.th)).toBeLessThan(p.ctrl.tolerance);
      expect(sim.s.u).toBeCloseTo(idealCarriage(p.plant, e), 1);
    }
  });

  it('rejects a push on the bundle end', () => {
    const sim = new Simulation();
    sim.settleStatic(0.2, 0.32);
    sim.setBalancer(true);
    sim.advance(5);
    sim.push(1, 1500);
    sim.advance(15);
    expect(Math.abs(sim.s.th)).toBeLessThan(p.ctrl.tolerance);
  });
});
