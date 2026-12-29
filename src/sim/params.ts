/**
 * Single source of truth for every parameter. SI units.
 * See docs/assumptions.md for the reasoning behind each value.
 */

export interface PlantParams {
  g: number;
  /** bundle */
  M: number;
  bundleLength: number;
  bundleHeight: number;
  /** spreader beam */
  beamMass: number;
  beamLength: number;
  /** hook pin to beam axis */
  h: number;
  /** sling length, beam axis to belt line */
  L: number;
  /** counterweight (carriage + ballast) */
  mc: number;
  carriageLength: number;
  railHalf: number;
  bufferGap: number;
  /** damping ratios for pitch / sway */
  zetaPitch: number;
  zetaSway: number;
}

export interface DriveParams {
  forceMax: number;
  speedMax: number;
  accelMax: number;
  /** first-order force (torque) lag of the motor */
  tauForce: number;
  /** position loop gain [1/s] */
  kPos: number;
  /** velocity loop bandwidth [rad/s] */
  kVel: number;
  /** rail friction */
  muCoulomb: number;
  viscous: number;
  /** end-stop buffers */
  bufferStiffness: number;
  bufferDamping: number;
}

export interface ControllerParams {
  /** controller sample time */
  Ts: number;
  /** tilt PID → carriage position setpoint [m/rad], [m/(rad s)], [m s/rad] */
  Kp: number;
  Ki: number;
  Kd: number;
  /** IMU model */
  noiseAngle: number;
  noiseRate: number;
  tauFilter: number;
  /** level tolerance [rad] */
  tolerance: number;
}

export interface SimParams {
  plant: PlantParams;
  drive: DriveParams;
  ctrl: ControllerParams;
  /** physics step */
  dt: number;
  /** max speed at which the bundle position in the belts follows the slider [m/s] */
  slingRate: number;
}

const deg = Math.PI / 180;

export const defaultParams = (): SimParams => ({
  plant: {
    g: 9.81,
    M: 4000,
    bundleLength: 4.0,
    bundleHeight: 0.55,
    beamMass: 450,
    beamLength: 2.0,
    h: 0.6,
    L: 2.0,
    mc: 2500,
    carriageLength: 0.2,
    railHalf: 1.0,
    bufferGap: 0.05,
    zetaPitch: 0.02,
    zetaSway: 0.02,
  },
  drive: {
    forceMax: 12000,
    speedMax: 0.3,
    accelMax: 1.0,
    tauForce: 0.02,
    kPos: 6.35,
    kVel: 25,
    muCoulomb: 0.01,
    viscous: 400,
    bufferStiffness: 2e6,
    bufferDamping: 4e4,
  },
  ctrl: {
    Ts: 0.01,
    // tuned with `npm run tune` (see docs/controller.md)
    Kp: 0.24,
    Ki: 1.53,
    Kd: 1.25,
    noiseAngle: 0.01 * deg,
    noiseRate: 0.02 * deg,
    tauFilter: 0.02,
    tolerance: 0.5 * deg,
  },
  dt: 0.0005,
  slingRate: 0.25,
});

/** Usable carriage CG stroke: rail half-length minus half carriage minus buffer gap. */
export const usableStroke = (p: PlantParams) => p.railHalf - p.carriageLength / 2 - p.bufferGap;
