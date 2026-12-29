/**
 * Slow servo drive of the counterweight carriage (gear motor + rack and pinion).
 * Speed command → acceleration-limited speed reference → speed loop with acceleration and
 * gravity feed-forward → first-order force lag → force limit. Rail friction and end buffers act as
 * external forces on the carriage.
 */
import type { DriveParams, PlantParams } from './params';
import { usableStroke } from './params';

export interface DriveState {
  /** actual force at the rack (lagged) */
  F: number;
  /** acceleration-limited speed reference */
  vRef: number;
  /** speed-loop integrator */
  integ: number;
  forceSat: boolean;
}

export const initDrive = (): DriveState => ({ F: 0, vRef: 0, integ: 0, forceSat: false });

export function driveCommand(
  dp: DriveParams,
  pp: PlantParams,
  st: DriveState,
  vCmd: number,
  du: number,
  thMeas: number,
  gEff: number,
  dt: number,
): number {
  const v = Math.max(-dp.speedMax, Math.min(dp.speedMax, vCmd));
  const dvMax = dp.accelMax * dt;
  const vNew = st.vRef + Math.max(-dvMax, Math.min(dvMax, v - st.vRef));
  const aFF = (vNew - st.vRef) / dt;
  st.vRef = vNew;
  const ev = st.vRef - du;
  // PI speed loop + acceleration, gravity and friction feed-forward
  const Ffric = dp.muCoulomb * pp.mc * pp.g * Math.cos(thMeas) * Math.tanh(st.vRef / 0.002) + dp.viscous * st.vRef;
  let F = pp.mc * (dp.kVel * ev + dp.kVelI * st.integ + aFF) + pp.mc * gEff * Math.sin(thMeas) + Ffric;
  st.forceSat = Math.abs(F) > dp.forceMax;
  if (!st.forceSat) st.integ += ev * dt; // conditional integration (anti-windup)
  F = Math.max(-dp.forceMax, Math.min(dp.forceMax, F));
  return F;
}

/** Rail friction (rolling resistance + viscous). */
export function railFriction(dp: DriveParams, pp: PlantParams, du: number, th: number): number {
  const N = pp.mc * pp.g * Math.cos(th);
  return -dp.muCoulomb * N * Math.tanh(du / 0.002) - dp.viscous * du;
}

/** Compression-only end-stop buffers. */
export function bufferForce(dp: DriveParams, pp: PlantParams, u: number, du: number): number {
  const over = Math.abs(u) - usableStroke(pp);
  if (over <= 0) return 0;
  const sgn = Math.sign(u);
  const vin = du * sgn;
  const push = Math.max(0, dp.bufferStiffness * over + (vin > 0 ? dp.bufferDamping : 0.2 * dp.bufferDamping) * vin);
  return -sgn * push;
}
