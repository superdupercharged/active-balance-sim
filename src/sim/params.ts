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
  /** unstretched sling length, beam end to belt line */
  L: number;
  /** counterweight (carriage + ballast) */
  mc: number;
  carriageLength: number;
  railHalf: number;
  bufferGap: number;
  /** textile round slings: WLL and elongation at WLL */
  slingWLL: number;
  slingElongationAtWLL: number;
  slingDampingRatio: number;
  /** floor contact (per bundle corner) */
  groundStiffness: number;
  groundDampingRatio: number;
  groundFriction: number;
  /** damping: hook pin friction [N m s], air drag on bundle [N s/m], [N m s] */
  pivotDamping: number;
  airDamping: number;
  airDampingRot: number;
}

export interface HoistParams {
  /** selectable lifting speeds [m/s] */
  speeds: number[];
  defaultSpeed: number;
  accel: number;
  /** stop automatically when the bundle bottom is this high above the floor */
  liftClearance: number;
  /** sling slack at the start (hook lowered so the belts hang loose) */
  initialSlack: number;
  /** tilt interlock: pause hoisting above this estimated tilt, resume below the second value [rad] */
  pauseAbove: number;
  resumeBelow: number;
  /** safety interlock once the load hangs freely [rad] */
  pauseAboveHanging: number;
  resumeBelowHanging: number;
}

export interface DriveParams {
  forceMax: number;
  speedMax: number;
  accelMax: number;
  /** first-order force lag of motor + gearbox */
  tauForce: number;
  /** position gain for parking [1/s] */
  kPos: number;
  /** speed loop: proportional [1/s] and integral [1/s²] gains */
  kVel: number;
  kVelI: number;
  /** rail friction (rolling resistance coefficient + viscous) */
  muCoulomb: number;
  viscous: number;
  /** end-stop buffers */
  bufferStiffness: number;
  bufferDamping: number;
  /** overall efficiency motor × gearbox × rack */
  efficiency: number;
}

export interface ControllerParams {
  Ts: number;
  /** carriage speed command per rad of estimated bundle tilt while hanging freely [m/s per rad] */
  K: number;
  /** same while the hoist is paused by the interlock (load partly on the floor) */
  Kfast: number;
  /** filter time constants on the tilt estimate: slow (hanging) and fast (heavy end on the floor) */
  tauFilter: number;
  tauFast: number;
  /** no motion below this tilt [rad] */
  deadband: number;
  /** IMU and load-pin noise */
  noiseAngle: number;
  noiseLoad: number;
  /** level tolerance [rad] */
  tolerance: number;
}

export interface SimParams {
  plant: PlantParams;
  hoist: HoistParams;
  drive: DriveParams;
  ctrl: ControllerParams;
  dt: number;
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
    slingWLL: 3000,
    slingElongationAtWLL: 0.02,
    slingDampingRatio: 0.1,
    groundStiffness: 2e7,
    groundDampingRatio: 0.7,
    groundFriction: 0.3,
    pivotDamping: 800,
    airDamping: 150,
    airDampingRot: 400,
  },
  hoist: {
    speeds: [1 / 60, 2 / 60, 4 / 60],
    defaultSpeed: 2 / 60,
    accel: 0.05,
    liftClearance: 1.0,
    initialSlack: 0.15,
    pauseAbove: 0.3 * deg,
    resumeBelow: 0.15 * deg,
    pauseAboveHanging: 1.0 * deg,
    resumeBelowHanging: 0.5 * deg,
  },
  drive: {
    forceMax: 10000,
    speedMax: 0.05,
    accelMax: 0.05,
    tauForce: 0.05,
    kPos: 0.4,
    kVel: 10,
    kVelI: 25,
    muCoulomb: 0.01,
    viscous: 400,
    bufferStiffness: 2e6,
    bufferDamping: 4e4,
    efficiency: 0.75,
  },
  ctrl: {
    Ts: 0.01,
    // tuned with `npm run tune` (see docs/controller.md)
    K: 0.3,
    Kfast: 4,
    tauFilter: 1.0,
    tauFast: 0.3,
    deadband: 0.03 * deg,
    noiseAngle: 0.01 * deg,
    noiseLoad: 0.005,
    tolerance: 0.5 * deg,
  },
  dt: 0.0005,
});

/** Usable carriage CG stroke: rail half-length minus half carriage minus buffer gap. */
export const usableStroke = (p: PlantParams) => p.railHalf - p.carriageLength / 2 - p.bufferGap;

/** Axial stiffness of one sling [N/m]. */
export const slingStiffness = (p: PlantParams) => (p.slingWLL * p.g) / (p.slingElongationAtWLL * p.L);
