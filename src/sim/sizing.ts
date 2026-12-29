/** Closed-form statics, sizing and drive power (docs/physics.md). */
import { type DriveParams, type PlantParams, usableStroke } from './params';

/** Restoring "moment arm mass" D = m_b h + m_c h + M (h + d). */
export const restoringD = (p: PlantParams) => p.beamMass * p.h + p.mc * p.h + p.M * (p.h + p.bundleHeight / 2);

/** Static tilt of the hanging load for misalignment e and carriage position u (rigid slings). */
export const staticTilt = (p: PlantParams, e: number, u = 0) => Math.atan((p.M * e - p.mc * u) / restoringD(p));

/** Carriage position that levels the bundle. */
export const idealCarriage = (p: PlantParams, e: number) => (p.M * e) / p.mc;

/** Minimum counterweight for a given worst-case misalignment. */
export const requiredMass = (p: PlantParams, eMax = 0.5) => (p.M * eMax) / usableStroke(p);

/** Largest misalignment the chosen counterweight can correct. */
export const maxCorrectable = (p: PlantParams) => (usableStroke(p) * p.mc) / p.M;

/** Static sling loads [left, right] of the hanging, level bundle. */
export const staticSlingLoads = (p: PlantParams, e: number): [number, number] => {
  const W = p.M * p.g;
  const half = p.beamLength / 2;
  return [(W * (half + e)) / (2 * half), (W * (half - e)) / (2 * half)];
};

export const hookLoadKg = (p: PlantParams) => p.M + p.beamMass + p.mc;

export interface PowerCase {
  label: string;
  tiltDeg: number;
  Finertia: number;
  Fgravity: number;
  Ffriction: number;
  F: number;
  Pmech: number;
  Pel: number;
}

/**
 * Theoretical drive force and power to move the counterweight at speed v with acceleration a while the rail is
 * tilted by θ: F = m_c·a + m_c·g·sin θ + μ·m_c·g·cos θ,  P = F·v,  P_el = P / η.
 * (Peak acceleration and peak speed are taken together, which is conservative.)
 */
export function powerCase(p: PlantParams, d: DriveParams, tiltDeg: number, label: string, v = d.speedMax, a = d.accelMax): PowerCase {
  const th = (tiltDeg * Math.PI) / 180;
  const Finertia = p.mc * a;
  const Fgravity = p.mc * p.g * Math.sin(th);
  const Ffriction = d.muCoulomb * p.mc * p.g * Math.cos(th) + d.viscous * v;
  const F = Finertia + Fgravity + Ffriction;
  const Pmech = F * v;
  return { label, tiltDeg, Finertia, Fgravity, Ffriction, F, Pmech, Pel: Pmech / d.efficiency };
}

/** Time to move a distance s with a trapezoidal profile (v_max, a_max). */
export function moveTime(d: DriveParams, s: number): number {
  const tA = d.speedMax / d.accelMax;
  const sA = d.speedMax * tA; // accel + decel distance
  if (s <= sA) return 2 * Math.sqrt(s / d.accelMax);
  return 2 * tA + (s - sA) / d.speedMax;
}

/** Power the hoist needs to lift the whole rig at speed v. */
export const hoistPower = (p: PlantParams, v: number) => hookLoadKg(p) * p.g * v;
