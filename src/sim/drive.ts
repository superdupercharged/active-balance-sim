/**
 * Servo drive of the counterweight carriage (rack and pinion).
 * Cascade inside the drive: position loop → speed (with accel limit) → force, with gravity
 * feed-forward, a first-order force lag and force saturation. Rail friction and end buffers
 * act on the carriage as external forces.
 */
import type { DriveParams, PlantParams } from './params';
import { usableStroke } from './params';

export interface DriveState {
  /** actual motor force (lagged) */
  F: number;
  /** current speed reference (accel-limited) */
  vRef: number;
  forceSat: boolean;
  speedSat: boolean;
}

export const initDrive = (): DriveState => ({ F: 0, vRef: 0, forceSat: false, speedSat: false });

/**
 * Compute the motor force command for one physics step.
 * uRef: position setpoint, u/du: encoder, thMeas: tilt (for gravity feed-forward).
 */
export function driveCommand(
  dp: DriveParams,
  pp: PlantParams,
  st: DriveState,
  uRef: number,
  u: number,
  du: number,
  thMeas: number,
  dt: number,
): number {
  let v = dp.kPos * (uRef - u);
  st.speedSat = Math.abs(v) > dp.speedMax;
  v = Math.max(-dp.speedMax, Math.min(dp.speedMax, v));
  const dvMax = dp.accelMax * dt;
  const vNew = st.vRef + Math.max(-dvMax, Math.min(dvMax, v - st.vRef));
  const aFF = (vNew - st.vRef) / dt;
  st.vRef = vNew;
  let F = pp.mc * (dp.kVel * (st.vRef - du) + aFF) + pp.mc * pp.g * Math.sin(thMeas);
  st.forceSat = Math.abs(F) > dp.forceMax;
  F = Math.max(-dp.forceMax, Math.min(dp.forceMax, F));
  return F;
}

/** Passive forces on the carriage: friction and end-stop buffers. */
export function railForces(dp: DriveParams, pp: PlantParams, u: number, du: number, th: number): number {
  const N = pp.mc * pp.g * Math.cos(th);
  let f = -dp.muCoulomb * N * Math.tanh(du / 0.003) - dp.viscous * du;
  const lim = usableStroke(pp);
  const over = Math.abs(u) - lim;
  if (over > 0) {
    const sgn = Math.sign(u);
    const vin = du * sgn; // speed into the buffer
    // compression-only buffer: never pulls the carriage back in
    const push = Math.max(0, dp.bufferStiffness * over + (vin > 0 ? dp.bufferDamping : 0.2 * dp.bufferDamping) * vin);
    f += -sgn * push;
  }
  return f;
}
