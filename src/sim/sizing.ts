/** Closed-form statics and sizing (docs/physics.md §5–6). */
import { type PlantParams, usableStroke } from './params';

/** Restoring "moment arm mass" D = m_b h + m_c h + M (h + d). */
export const restoringD = (p: PlantParams) => p.beamMass * p.h + p.mc * p.h + p.M * (p.h + p.bundleHeight / 2);

/** Static tilt for misalignment e and carriage position u. */
export const staticTilt = (p: PlantParams, e: number, u = 0) => Math.atan((p.M * e - p.mc * u) / restoringD(p));

/** Carriage position that levels the bundle. */
export const idealCarriage = (p: PlantParams, e: number) => (p.M * e) / p.mc;

/** Minimum counterweight for a given worst-case misalignment. */
export const requiredMass = (p: PlantParams, eMax = 0.5) => (p.M * eMax) / usableStroke(p);

/** Largest misalignment the chosen counterweight can correct. */
export const maxCorrectable = (p: PlantParams) => (usableStroke(p) * p.mc) / p.M;

/** Static sling loads [left, right] for misalignment e (level bundle). */
export const staticSlingLoads = (p: PlantParams, e: number): [number, number] => {
  const W = p.M * p.g;
  const half = p.beamLength / 2;
  return [(W * (half + e)) / (2 * half), (W * (half - e)) / (2 * half)];
};

export const hookLoadKg = (p: PlantParams) => p.M + p.beamMass + p.mc;
