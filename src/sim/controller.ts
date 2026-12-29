/**
 * Balancer controller (runs at 1/Ts, i.e. 100 Hz).
 *  - IMU model: true tilt/rate + Gaussian noise, first-order filter.
 *  - Tilt PID → carriage position setpoint u_ref (integral action is needed because δ is unknown).
 *  - Anti-windup: conditional integration when u_ref is at the stroke limit or the drive saturates.
 *  - Bumpless switch-on: integrator is preset so u_ref starts at the current carriage position.
 *  - Off: setpoint = 0 (park at centre).
 */
import type { ControllerParams, PlantParams } from './params';
import { usableStroke } from './params';

export type Mode = 'off' | 'active';

export interface CtrlState {
  mode: Mode;
  integ: number;
  thF: number;
  wF: number;
  uRef: number;
  /** time until next controller tick */
  tNext: number;
  rng: () => number;
}

/** Deterministic PRNG (mulberry32) + Box–Muller for reproducible noise. */
export function makeRng(seed = 1): () => number {
  let a = seed >>> 0;
  const uni = () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
  return () => {
    const u1 = Math.max(uni(), 1e-12);
    return Math.sqrt(-2 * Math.log(u1)) * Math.cos(2 * Math.PI * uni());
  };
}

export const initCtrl = (seed = 1): CtrlState => ({
  mode: 'off',
  integ: 0,
  thF: 0,
  wF: 0,
  uRef: 0,
  tNext: 0,
  rng: makeRng(seed),
});

/** Sample IMU and update filters (call every controller tick). */
function sampleImu(cp: ControllerParams, st: CtrlState, th: number, dth: number) {
  const a = cp.Ts / (cp.tauFilter + cp.Ts);
  const thM = th + cp.noiseAngle * st.rng();
  const wM = dth + cp.noiseRate * st.rng();
  st.thF += a * (thM - st.thF);
  st.wF += a * (wM - st.wF);
}

export function setMode(cp: ControllerParams, st: CtrlState, mode: Mode, uNow: number) {
  if (mode === st.mode) return;
  st.mode = mode;
  if (mode === 'active' && cp.Ki > 0) {
    // bumpless transfer
    st.integ = (uNow - cp.Kp * st.thF - cp.Kd * st.wF) / cp.Ki;
  } else {
    st.integ = 0;
  }
}

/** One controller tick: returns the carriage position setpoint. */
export function controllerTick(
  cp: ControllerParams,
  pp: PlantParams,
  st: CtrlState,
  th: number,
  dth: number,
  driveSaturated: boolean,
): number {
  sampleImu(cp, st, th, dth);
  if (st.mode === 'off') {
    st.uRef = 0;
    return 0;
  }
  const lim = usableStroke(pp);
  const raw = cp.Kp * st.thF + cp.Ki * st.integ + cp.Kd * st.wF;
  const atLimit = (raw >= lim && st.thF > 0) || (raw <= -lim && st.thF < 0);
  if (!atLimit && !driveSaturated) st.integ += st.thF * cp.Ts;
  st.uRef = Math.max(-lim, Math.min(lim, cp.Kp * st.thF + cp.Ki * st.integ + cp.Kd * st.wF));
  return st.uRef;
}
