import { describe, expect, it } from 'vitest';
import { defaultParams } from '../src/sim/params';
import { derive, dynamics, energy, type State } from '../src/sim/model';
import { Simulation } from '../src/sim/simulation';
import { idealCarriage, maxCorrectable, powerCase, requiredMass, restoringD, staticTilt } from '../src/sim/sizing';

const DEG = Math.PI / 180;
const p = defaultParams();

const lift = (e: number, balancer: boolean, speed = p.hoist.defaultSpeed) => {
  const s = new Simulation(defaultParams(), 1, e);
  s.hoistSpeed = speed;
  s.setBalancer(balancer);
  s.advance(1);
  s.setHoist('up');
  s.runUntil((x) => x.hoistCmd === 'stop', 400);
  s.advance(20);
  return s;
};

describe('sizing', () => {
  it('matches the numbers in docs/physics.md', () => {
    expect(restoringD(p.plant)).toBeCloseTo(5270, 6);
    expect(requiredMass(p.plant)).toBeCloseTo(2352.94, 1);
    expect(maxCorrectable(p.plant)).toBeCloseTo(0.53125, 5);
    expect(staticTilt(p.plant, 0.5) / DEG).toBeCloseTo(20.78, 2);
    expect(idealCarriage(p.plant, 0.5)).toBeCloseTo(0.8, 6);
  });

  it('drive power for the slow profile is small', () => {
    const level = powerCase(p.plant, p.drive, 1, 'level');
    expect(level.Pel).toBeLessThan(150);
    const tilted = powerCase(p.plant, p.drive, 20.8, 'tilted');
    expect(tilted.Fgravity).toBeCloseTo(8700, -2);
  });
});

describe('model', () => {
  it('conserves energy without damping (bundle hanging, slings elastic, carriage free)', () => {
    const pp = { ...p.plant };
    const k = derive(pp);
    const yH = 4.0;
    // start slightly off equilibrium: pitch, sway and a bounce
    let s: State = { th: 0.05, u: 0.1, xB: 0.05, yB: yH - pp.h - pp.L - 0.02 - k.d, ps: 0.03, dth: 0, du: 0.05, dxB: 0, dyB: 0, dps: 0 };
    const inp = { yH, vH: 0, aH: 0, e: 0.2, Fu: 0, Fd: [0, 0] as [number, number] };
    const E0 = energy(pp, k, s, yH, inp.e);
    const dt = 0.0002;
    const der = (x: State) => {
      const a = dynamics(pp, k, x, inp, undefined, false);
      return [x.dth, x.du, x.dxB, x.dyB, x.dps, ...a];
    };
    const add = (x: State, d: number[], h: number): State => ({
      th: x.th + h * d[0], u: x.u + h * d[1], xB: x.xB + h * d[2], yB: x.yB + h * d[3], ps: x.ps + h * d[4],
      dth: x.dth + h * d[5], du: x.du + h * d[6], dxB: x.dxB + h * d[7], dyB: x.dyB + h * d[8], dps: x.dps + h * d[9],
    });
    for (let i = 0; i < 10000; i++) {
      const k1 = der(s), k2 = der(add(s, k1, dt / 2)), k3 = der(add(s, k2, dt / 2)), k4 = der(add(s, k3, dt));
      s = add(s, k1.map((v, j) => (v + 2 * k2[j] + 2 * k3[j] + k4[j]) / 6), dt);
    }
    expect(Math.abs(energy(pp, k, s, yH, inp.e) - E0)).toBeLessThan(0.05);
  });

  it('bundle rests on the floor with slack belts at the start', () => {
    const s = new Simulation(defaultParams(), 1, 0.3);
    s.advance(2);
    const t = s.telemetry();
    expect(t.phase).toBe('slack');
    expect(t.tension[0] + t.tension[1]).toBe(0);
    expect(t.normal[0] + t.normal[1]).toBeCloseTo(p.plant.M * p.plant.g, -1);
    expect(Math.abs(t.ps)).toBeLessThan(1e-4);
  });

  it('without balancer the lifted bundle hangs at the analytic tilt (+ unequal sling stretch)', () => {
    const s = lift(0.25, false);
    const th = s.telemetry().ps / DEG;
    const rigid = staticTilt(p.plant, 0.25) / DEG;
    expect(th).toBeGreaterThan(rigid);
    expect(th - rigid).toBeLessThan(0.7);
  });

  it('belts can only be re-positioned while slack on the floor', () => {
    const s = new Simulation(defaultParams(), 1, 0);
    s.advance(0.5);
    expect(s.setMisalignment(0.2)).toBe(true);
    s.setHoist('up');
    s.advance(15);
    expect(s.setMisalignment(0.4)).toBe(false);
  });
});

describe('quasi-static balancer during a slow lift', () => {
  for (const e of [0.5, 0.25, -0.4]) {
    it(`δ = ${e} m at 2 m/min: lifts off nearly level and ends within tolerance`, () => {
      const s = lift(e, true);
      const t = s.telemetry();
      expect(t.peakTiltHanging / DEG).toBeLessThan(1.0);
      expect(Math.abs(t.ps)).toBeLessThan(p.ctrl.tolerance);
      expect(t.u).toBeCloseTo(idealCarriage(p.plant, e), 1);
      expect(t.peakPel).toBeLessThan(100);
      expect(t.peakF).toBeLessThan(2000);
    });
  }

  it('δ = 0.5 m at 4 m/min stays below 2°', () => {
    const s = lift(0.5, true, 4 / 60);
    expect(s.telemetry().peakTiltHanging / DEG).toBeLessThan(2);
    expect(Math.abs(s.telemetry().ps)).toBeLessThan(p.ctrl.tolerance);
  });
});
