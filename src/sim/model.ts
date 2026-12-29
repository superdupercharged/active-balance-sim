/**
 * Multibody model of the lift (derivation in docs/physics.md).
 *
 * Bodies
 *  - spreader beam + counterweight carriage: rotates about the hook pin (θ), carriage slides on the beam (u).
 *    The hook pin moves vertically with the hoist (yH, vH, aH prescribed); its acceleration enters as g + aH.
 *  - bundle: free rigid body in the plane (xB, yB, ψ).
 *  - two textile slings: tension-only springs (stretch > 0) with damping, so they can hang slack.
 *  - floor: penalty contact at the two bottom corners of the bundle with regularised Coulomb friction.
 *
 * World frame: floor at y = 0, hook vertical line at x = 0, x right, y up, angles CCW positive.
 */
import { type PlantParams, slingStiffness } from './params';

export type Vec = [number, number];

export interface State {
  th: number;
  u: number;
  xB: number;
  yB: number;
  ps: number;
  dth: number;
  du: number;
  dxB: number;
  dyB: number;
  dps: number;
}

export interface Derived {
  /** CG depth below the belt line */
  d: number;
  IB: number;
  Ib: number;
  ks: number;
  cs: number;
  kg: number;
  cg: number;
}

export function derive(p: PlantParams): Derived {
  const d = p.bundleHeight / 2;
  const IB = (p.M * (p.bundleLength ** 2 + p.bundleHeight ** 2)) / 12;
  const Ib = (p.beamMass * p.beamLength ** 2) / 12;
  const ks = slingStiffness(p);
  const cs = 2 * p.slingDampingRatio * Math.sqrt(ks * (p.M / 2));
  const kg = p.groundStiffness;
  const cg = 2 * p.groundDampingRatio * Math.sqrt(kg * (p.M / 2));
  return { d, IB, Ib, ks, cs, kg, cg };
}

export interface Inputs {
  /** hook pin height, speed, acceleration */
  yH: number;
  vH: number;
  aH: number;
  /** misalignment: bundle CG lies e behind the belt midpoint (belts at 1+e, 3+e) */
  e: number;
  /** net force on the carriage along the rail (drive − friction − buffers) */
  Fu: number;
  /** external force at the bundle's right top corner */
  Fd: Vec;
}

export interface Diagnostics {
  tension: [number, number];
  stretch: [number, number];
  normal: [number, number];
  /** vertical force the hook has to carry */
  hookForce: number;
}

const cross = (a: Vec, b: Vec) => a[0] * b[1] - a[1] * b[0];

export interface Geometry {
  e1: Vec;
  n: Vec;
  b1: Vec;
  bn: Vec;
  pivot: Vec;
  beamCenter: Vec;
  beamEnds: [Vec, Vec];
  carriage: Vec;
  belts: [Vec, Vec];
  bundleCG: Vec;
  /** bundle corners: top-left, top-right, bottom-right, bottom-left */
  corners: [Vec, Vec, Vec, Vec];
}

export function geometry(p: PlantParams, k: Derived, s: State, yH: number, e: number): Geometry {
  const e1: Vec = [Math.cos(s.th), Math.sin(s.th)];
  const n: Vec = [-e1[1], e1[0]];
  const b1: Vec = [Math.cos(s.ps), Math.sin(s.ps)];
  const bn: Vec = [-b1[1], b1[0]];
  const a = p.beamLength / 2;
  const pivot: Vec = [0, yH];
  const at = (x: number): Vec => [pivot[0] + x * e1[0] - p.h * n[0], pivot[1] + x * e1[1] - p.h * n[1]];
  const C: Vec = [s.xB, s.yB];
  const onB = (x: number, y: number): Vec => [C[0] + x * b1[0] + y * bn[0], C[1] + x * b1[1] + y * bn[1]];
  const hl = p.bundleLength / 2;
  return {
    e1,
    n,
    b1,
    bn,
    pivot,
    beamCenter: at(0),
    beamEnds: [at(-a), at(a)],
    carriage: at(s.u),
    belts: [onB(-a + e, k.d), onB(a + e, k.d)],
    bundleCG: C,
    corners: [onB(-hl, k.d), onB(hl, k.d), onB(hl, -k.d), onB(-hl, -k.d)],
  };
}

/**
 * Time derivatives of the mechanical state: [θ̈, ü, ẍB, ÿB, ψ̈].
 * `withDamping = false` removes every dissipative term (used by the energy test).
 */
export function dynamics(
  p: PlantParams,
  k: Derived,
  s: State,
  inp: Inputs,
  diag?: Diagnostics,
  withDamping = true,
): [number, number, number, number, number] {
  const { g, M, mc, h, beamMass: mb } = p;
  const a = p.beamLength / 2;
  const sT = Math.sin(s.th);
  const cT = Math.cos(s.th);
  const e1: Vec = [cT, sT];
  const n: Vec = [-sT, cT];
  const b1: Vec = [Math.cos(s.ps), Math.sin(s.ps)];
  const bn: Vec = [-b1[1], b1[0]];

  let tauBeam = 0;
  let Fx = 0;
  let Fy = -M * g;
  let tauB = 0;
  let hookSling = 0;

  // ----- slings -----
  for (let i = 0; i < 2; i++) {
    const sg = i === 0 ? -1 : 1;
    const r: Vec = [sg * a * e1[0] - h * n[0], sg * a * e1[1] - h * n[1]];
    const A: Vec = [r[0], inp.yH + r[1]];
    const vA: Vec = [-s.dth * r[1], inp.vH + s.dth * r[0]];
    const lx = sg * a + inp.e;
    const rho: Vec = [lx * b1[0] + k.d * bn[0], lx * b1[1] + k.d * bn[1]];
    const B: Vec = [s.xB + rho[0], s.yB + rho[1]];
    const vB: Vec = [s.dxB - s.dps * rho[1], s.dyB + s.dps * rho[0]];
    const D: Vec = [A[0] - B[0], A[1] - B[1]];
    const len = Math.hypot(D[0], D[1]);
    const uv: Vec = [D[0] / len, D[1] / len];
    const stretch = len - p.L;
    const rate = (vA[0] - vB[0]) * uv[0] + (vA[1] - vB[1]) * uv[1];
    let T = 0;
    if (stretch > 0) T = Math.max(0, k.ks * stretch + (withDamping ? k.cs * rate : 0));
    const fB: Vec = [T * uv[0], T * uv[1]];
    Fx += fB[0];
    Fy += fB[1];
    tauB += cross(rho, fB);
    tauBeam += cross(r, [-fB[0], -fB[1]]);
    hookSling += fB[1];
    if (diag) {
      diag.tension[i] = T;
      diag.stretch[i] = stretch;
    }
  }

  // ----- floor contact at the bottom corners -----
  const hl = p.bundleLength / 2;
  for (let i = 0; i < 2; i++) {
    const sg = i === 0 ? -1 : 1;
    const rho: Vec = [sg * hl * b1[0] - k.d * bn[0], sg * hl * b1[1] - k.d * bn[1]];
    const y = s.yB + rho[1];
    let N = 0;
    if (y < 0) {
      const vx = s.dxB - s.dps * rho[1];
      const vy = s.dyB + s.dps * rho[0];
      N = Math.max(0, -k.kg * y - (withDamping ? k.cg * vy : 0));
      const Ft = withDamping ? -p.groundFriction * N * Math.tanh(vx / 0.004) : 0;
      Fx += Ft;
      Fy += N;
      tauB += cross(rho, [Ft, N]);
    }
    if (diag) diag.normal[i] = N;
  }

  // ----- disturbance at the right top corner, air drag -----
  if (inp.Fd[0] || inp.Fd[1]) {
    const rho: Vec = [hl * b1[0] + k.d * bn[0], hl * b1[1] + k.d * bn[1]];
    Fx += inp.Fd[0];
    Fy += inp.Fd[1];
    tauB += cross(rho, inp.Fd);
  }
  if (withDamping) {
    Fx -= p.airDamping * s.dxB;
    Fy -= p.airDamping * s.dyB;
    tauB -= p.airDampingRot * s.dps;
  }

  // ----- beam + carriage (Lagrange, pivot frame accelerating with aH) -----
  const gE = g + inp.aH;
  const J = mb * h * h + k.Ib + mc * (h * h + s.u * s.u);
  const r1 =
    tauBeam -
    (withDamping ? p.pivotDamping * s.dth : 0) -
    2 * mc * s.u * s.du * s.dth -
    gE * (mb * h * sT + mc * (s.u * cT + h * sT));
  const r2 = inp.Fu + mc * s.u * s.dth * s.dth - gE * mc * sT;
  const a11 = J;
  const a12 = mc * h;
  const a22 = mc;
  const det = a11 * a22 - a12 * a12;
  const ddth = (r1 * a22 - a12 * r2) / det;
  const ddu = (a11 * r2 - a12 * r1) / det;

  if (diag) diag.hookForce = (mb + mc) * gE + hookSling;
  return [ddth, ddu, Fx / M, Fy / M, tauB / k.IB];
}

/** Total mechanical energy incl. sling springs (for the energy test: floor not touched, hook at rest). */
export function energy(p: PlantParams, k: Derived, s: State, yH: number, e: number): number {
  const { g, M, mc, h, beamMass: mb } = p;
  const J = mb * h * h + k.Ib + mc * (h * h + s.u * s.u);
  const T =
    0.5 * J * s.dth ** 2 +
    0.5 * mc * s.du ** 2 +
    mc * h * s.dth * s.du +
    0.5 * M * (s.dxB ** 2 + s.dyB ** 2) +
    0.5 * k.IB * s.dps ** 2;
  const sT = Math.sin(s.th);
  const cT = Math.cos(s.th);
  let V = g * (mb * (yH - h * cT) + mc * (yH + s.u * sT - h * cT) + M * s.yB);
  const geo = geometry(p, k, s, yH, e);
  for (let i = 0; i < 2; i++) {
    const A = geo.beamEnds[i];
    const B = geo.belts[i];
    const st = Math.hypot(A[0] - B[0], A[1] - B[1]) - p.L;
    if (st > 0) V += 0.5 * k.ks * st * st;
  }
  return T + V;
}
