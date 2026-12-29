/**
 * Quasi-static balancer controller (100 Hz).
 *
 * Measured: beam tilt (IMU on the beam) and the two sling forces (load pins in the beam's sling shackles).
 * Estimated: bundle tilt = beam tilt + (stretch_left − stretch_right) / belt spacing, because textile slings
 *            stretch ~2 % at WLL and the heavier one lengthens more.
 * Law:       carriage speed = K · filtered bundle tilt (an integral controller on position), with a
 *            deadband, a 1.5 s filter and the drive's low speed/acceleration limits.
 *            - hanging freely: small K (quasi-static; a larger K would destabilise the lightly damped
 *              2.7 s pendulum, see docs/controller.md)
 *            - hoist paused by the tilt interlock, heavy end still on the floor: large Kfast, the drive's
 *              speed limit (0.05 m/s) caps the motion; the floor blocks the pendulum, so this is safe.
 * Off:       the carriage creeps back to the centre and parks.
 */
import type { ControllerParams, PlantParams } from './params';
import { slingStiffness, usableStroke } from './params';

export type Mode = 'off' | 'active';

export interface CtrlState {
  mode: Mode;
  psF: number;
  psFast: number;
  thF: number;
  psEst: number;
  vCmd: number;
  onFloor: boolean;
  fastMode: boolean;
  tNext: number;
  rng: () => number;
}

/** Deterministic Gaussian noise (mulberry32 + Box–Muller). */
export function makeRng(seed = 1): () => number {
  let a = seed >>> 0;
  const uni = () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
  return () => Math.sqrt(-2 * Math.log(Math.max(uni(), 1e-12))) * Math.cos(2 * Math.PI * uni());
}

export const initCtrl = (seed = 1): CtrlState => ({
  mode: 'off',
  psF: 0,
  psFast: 0,
  thF: 0,
  psEst: 0,
  vCmd: 0,
  onFloor: true,
  fastMode: false,
  tNext: 0,
  rng: makeRng(seed),
});

export function controllerTick(
  cp: ControllerParams,
  pp: PlantParams,
  st: CtrlState,
  th: number,
  tension: [number, number],
  u: number,
  fast: boolean,
  fastAbove: number,
): number {
  const ks = slingStiffness(pp);
  const thM = th + cp.noiseAngle * st.rng();
  const TL = tension[0] * (1 + cp.noiseLoad * st.rng());
  const TR = tension[1] * (1 + cp.noiseLoad * st.rng());
  // sling stretch correction is only valid while both slings carry load
  const both = TL > 500 && TR > 500;
  st.psEst = thM + (both ? (TL - TR) / ks / pp.beamLength : 0);
  const a = cp.Ts / (cp.tauFilter + cp.Ts);
  st.psF += a * (st.psEst - st.psF);
  st.psFast += (cp.Ts / (cp.tauFast + cp.Ts)) * (st.psEst - st.psFast);
  st.thF += a * (thM - st.thF);

  if (st.mode === 'off') {
    st.vCmd = 0; // parking handled by the simulation (position loop to 0)
    return st.vCmd;
  }
  const db = cp.deadband;
  // fast creep only while the hoist is paused, part of the load still rests on the floor (load pins read less
  // than 98 % of the nominal bundle weight) and the bundle is clearly tilted
  st.onFloor = TL + TR < 0.98 * pp.M * pp.g;
  const useFast = fast && st.onFloor && Math.abs(st.psFast) > fastAbove;
  st.fastMode = useFast;
  const sig = useFast ? st.psFast : st.psF;
  const err = Math.abs(sig) > db ? sig - Math.sign(sig) * db : 0;
  let v = (useFast ? cp.Kfast : cp.K) * err;
  const lim = usableStroke(pp);
  if ((u >= lim && v > 0) || (u <= -lim && v < 0)) v = 0;
  st.vCmd = v;
  return v;
}
