/**
 * 3-DOF nonlinear rigid-body model (Lagrangian, derivation in docs/physics.md).
 *   q = [θ  pitch of beam (and bundle) about the hook pin,
 *        φ  sling angle from vertical (bundle sway),
 *        u  carriage position along the beam]
 * Origin at the hook pin, x right, y up, angles CCW positive.
 */
import type { PlantParams } from './params';

export type Vec = [number, number];

export interface MechState {
  th: number;
  ph: number;
  u: number;
  dth: number;
  dph: number;
  du: number;
}

export interface Derived {
  /** distance pivot → bundle CG, normal to beam */
  b: number;
  /** CG depth below the belt line */
  d: number;
  IB: number;
  Ib: number;
  /** damping coefficients */
  cTh: number;
  cPh: number;
}

export function derive(p: PlantParams): Derived {
  const d = p.bundleHeight / 2;
  const b = p.h + d;
  const IB = (p.M * (p.bundleLength ** 2 + p.bundleHeight ** 2)) / 12;
  const Ib = (p.beamMass * p.beamLength ** 2) / 12;
  // linearised stiffness and inertia (level, u = 0, e = 0) for damping coefficients
  const D = p.beamMass * p.h + p.mc * p.h + p.M * b;
  const J = p.beamMass * p.h ** 2 + Ib + IB + p.M * b * b + p.mc * p.h ** 2;
  const cTh = 2 * p.zetaPitch * Math.sqrt(p.g * D * J);
  const cPh = 2 * p.zetaSway * Math.sqrt(p.g * p.M * p.L * p.M * p.L * p.L);
  return { b, d, IB, Ib, cTh, cPh };
}

/** Generalised external forces in addition to gravity and damping. */
export interface Loads {
  /** net force on the carriage along the rail (drive − friction − buffers) */
  Fu: number;
  /** generalised disturbance on θ and φ */
  Qth: number;
  Qph: number;
}

/** Solve 3×3 linear system A x = r (Cramer, A symmetric positive definite here). */
function solve3(A: number[], r: number[]): [number, number, number] {
  const [a, b, c, d, e, f, g, h, i] = A;
  const det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
  const x = (r[0] * (e * i - f * h) - b * (r[1] * i - f * r[2]) + c * (r[1] * h - e * r[2])) / det;
  const y = (a * (r[1] * i - f * r[2]) - r[0] * (d * i - f * g) + c * (d * r[2] - r[1] * g)) / det;
  const z = (a * (e * r[2] - r[1] * h) - b * (d * r[2] - r[1] * g) + r[0] * (d * h - e * g)) / det;
  return [x, y, z];
}

/**
 * Accelerations [θ̈, φ̈, ü] for misalignment e (CG behind belt midpoint along the bundle).
 */
export function accelerations(
  p: PlantParams,
  k: Derived,
  s: MechState,
  e: number,
  loads: Loads,
): [number, number, number] {
  const { g, M, L, mc, h, beamMass: mb } = p;
  const { b, IB, Ib, cTh, cPh } = k;
  const { th, ph, u, dth, dph, du } = s;
  const sT = Math.sin(th);
  const cT = Math.cos(th);
  const dTP = th - ph;
  const Gam = b * Math.cos(dTP) + e * Math.sin(dTP);
  const Lam = e * Math.cos(dTP) - b * Math.sin(dTP);

  const J = mb * h * h + Ib + IB + M * (b * b + e * e) + mc * (h * h + u * u);
  const Mtp = M * L * Gam;
  const A = [J, Mtp, mc * h, Mtp, M * L * L, 0, mc * h, 0, mc];

  const Vth = g * (mb * h * sT + mc * (u * cT + h * sT) + M * (b * sT - e * cT));
  const Vph = g * M * L * Math.sin(ph);
  const Vu = g * mc * sT;

  const r = [
    loads.Qth - cTh * dth - 2 * mc * u * du * dth + M * L * Lam * dph * dph - Vth,
    loads.Qph - cPh * dph - M * L * Lam * dth * dth - Vph,
    loads.Fu + mc * u * dth * dth - Vu,
  ];
  return solve3(A, r);
}

/** Total mechanical energy (for verification). */
export function energy(p: PlantParams, k: Derived, s: MechState, e: number): number {
  const { g, M, L, mc, h, beamMass: mb } = p;
  const { b, IB, Ib } = k;
  const { th, ph, u, dth, dph, du } = s;
  const Gam = b * Math.cos(th - ph) + e * Math.sin(th - ph);
  const J = mb * h * h + Ib + IB + M * (b * b + e * e) + mc * (h * h + u * u);
  const T =
    0.5 * J * dth * dth + 0.5 * M * L * L * dph * dph + 0.5 * mc * du * du + mc * h * dth * du + M * L * dth * dph * Gam;
  const V =
    g * (-mb * h * Math.cos(th) + mc * (u * Math.sin(th) - h * Math.cos(th)) - M * (e * Math.sin(th) + b * Math.cos(th) + L * Math.cos(ph)));
  return T + V;
}

// ---------- kinematics (for rendering & loads) ----------

export interface Kinematics {
  e1: Vec;
  n: Vec;
  sling: Vec;
  beamCenter: Vec;
  beamEnds: [Vec, Vec];
  carriage: Vec;
  /** belt attachment points on the bundle (top line) */
  belts: [Vec, Vec];
  bundleCG: Vec;
  /** bundle end points on the belt line (left, right) */
  bundleEndsTop: [Vec, Vec];
}

export function kinematics(p: PlantParams, k: Derived, s: MechState, e: number): Kinematics {
  const e1: Vec = [Math.cos(s.th), Math.sin(s.th)];
  const n: Vec = [-Math.sin(s.th), Math.cos(s.th)];
  const sl: Vec = [Math.sin(s.ph), -Math.cos(s.ph)];
  const half = p.beamLength / 2;
  const bc: Vec = [-p.h * n[0], -p.h * n[1]];
  const end = (x: number): Vec => [bc[0] + x * e1[0], bc[1] + x * e1[1]];
  const beamEnds: [Vec, Vec] = [end(-half), end(half)];
  const belts: [Vec, Vec] = [
    [beamEnds[0][0] + p.L * sl[0], beamEnds[0][1] + p.L * sl[1]],
    [beamEnds[1][0] + p.L * sl[0], beamEnds[1][1] + p.L * sl[1]],
  ];
  const mid: Vec = [(belts[0][0] + belts[1][0]) / 2, (belts[0][1] + belts[1][1]) / 2];
  // bundle centre (CG) on the belt line is e behind the belt midpoint
  const cgTop: Vec = [mid[0] - e * e1[0], mid[1] - e * e1[1]];
  const bundleCG: Vec = [cgTop[0] - k.d * n[0], cgTop[1] - k.d * n[1]];
  const hl = p.bundleLength / 2;
  const bundleEndsTop: [Vec, Vec] = [
    [cgTop[0] - hl * e1[0], cgTop[1] - hl * e1[1]],
    [cgTop[0] + hl * e1[0], cgTop[1] + hl * e1[1]],
  ];
  return { e1, n, sling: sl, beamCenter: bc, beamEnds, carriage: end(s.u), belts, bundleCG, bundleEndsTop };
}

/** Generalised forces of a force F applied at the right bundle end (belt line). */
export function endForceToGeneralised(p: PlantParams, k: Derived, s: MechState, e: number, F: Vec): [number, number] {
  const e1: Vec = [Math.cos(s.th), Math.sin(s.th)];
  const n: Vec = [-Math.sin(s.th), Math.cos(s.th)];
  // point = CG + (L_B/2) e1 + d n  (top right corner)
  const arm = p.bundleLength / 2;
  // ∂p/∂θ = b e1 − e n + arm n + d(−e1)  → (b − d) e1 + (arm − e) n
  const dTh: Vec = [(k.b - k.d) * e1[0] + (arm - e) * n[0], (k.b - k.d) * e1[1] + (arm - e) * n[1]];
  const dPh: Vec = [p.L * Math.cos(s.ph), p.L * Math.sin(s.ph)];
  return [F[0] * dTh[0] + F[1] * dTh[1], F[0] * dPh[0] + F[1] * dPh[1]];
}

/**
 * Sling tensions [left, right] from the bundle's Newton–Euler equations, given the accelerations.
 * Fd: optional disturbance force at the right bundle end.
 */
export function slingTensions(
  p: PlantParams,
  k: Derived,
  s: MechState,
  e: number,
  acc: [number, number, number],
  Fd: Vec = [0, 0],
): [number, number] {
  const [ddth, ddph] = acc;
  const { th, ph, dth, dph } = s;
  const e1: Vec = [Math.cos(th), Math.sin(th)];
  const n: Vec = [-Math.sin(th), Math.cos(th)];
  const sl: Vec = [Math.sin(ph), -Math.cos(ph)];
  const t: Vec = [Math.cos(ph), Math.sin(ph)];
  const { b, d, IB } = k;
  const L = p.L;
  // p̈_B = θ̈(b e1 − e n) + θ̇²(b n + e e1) + L φ̈ t − L φ̇² s
  const a: Vec = [
    ddth * (b * e1[0] - e * n[0]) + dth * dth * (b * n[0] + e * e1[0]) + L * ddph * t[0] - L * dph * dph * sl[0],
    ddth * (b * e1[1] - e * n[1]) + dth * dth * (b * n[1] + e * e1[1]) + L * ddph * t[1] - L * dph * dph * sl[1],
  ];
  const up: Vec = [-sl[0], -sl[1]];
  const net: Vec = [p.M * a[0] - Fd[0], p.M * a[1] + p.M * p.g - Fd[1]];
  const S = net[0] * up[0] + net[1] * up[1];
  const cross = (r: Vec, f: Vec) => r[0] * f[1] - r[1] * f[0];
  const half = p.beamLength / 2;
  const rL: Vec = [(e - half) * e1[0] + d * n[0], (e - half) * e1[1] + d * n[1]];
  const rR: Vec = [(e + half) * e1[0] + d * n[0], (e + half) * e1[1] + d * n[1]];
  const arm = p.bundleLength / 2;
  const rE: Vec = [arm * e1[0] + d * n[0], arm * e1[1] + d * n[1]];
  const cL = cross(rL, up);
  const cR = cross(rR, up);
  const rhs = IB * ddth - cross(rE, Fd);
  const TL = (rhs - cR * S) / (cL - cR);
  return [TL, S - TL];
}
