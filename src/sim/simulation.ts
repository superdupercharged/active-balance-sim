/**
 * Fixed-step simulation of the complete lift: hoist + multibody plant (RK4) + carriage drive + 100 Hz controller.
 * Shared by the browser UI, the tests and the tuning script.
 */
import { defaultParams, type SimParams, usableStroke } from './params';
import { derive, type Derived, type Diagnostics, dynamics, type State, type Vec } from './model';
import { bufferForce, driveCommand, initDrive, railFriction, type DriveState } from './drive';
import { controllerTick, initCtrl, type CtrlState, type Mode } from './controller';
import { idealCarriage } from './sizing';

export type HoistCmd = 'up' | 'down' | 'stop';
export type HoistState = HoistCmd | 'paused';
export type Phase = 'slack' | 'taking-load' | 'tipping' | 'hanging';

export interface Telemetry {
  t: number;
  phase: Phase;
  hoist: HoistState;
  interlock: boolean;
  yH: number;
  vH: number;
  clearance: number;
  /** beam tilt and bundle tilt */
  th: number;
  ps: number;
  psEst: number;
  u: number;
  du: number;
  ddu: number;
  vCmd: number;
  uIdeal: number;
  e: number;
  F: number;
  Finertia: number;
  Fgravity: number;
  Ffriction: number;
  Pmech: number;
  Pel: number;
  energyJ: number;
  peakPel: number;
  peakF: number;
  tension: [number, number];
  normal: [number, number];
  hookForce: number;
  mode: Mode;
  forceSat: boolean;
  speedSat: boolean;
  atStroke: boolean;
  inTol: boolean;
  /** time since lift-off (null while on the floor) */
  sinceLiftOff: number | null;
  /** peak bundle tilt since lift-off */
  peakTiltHanging: number;
  /** time from lift-off until the bundle stayed within tolerance (null while not yet) */
  levelAfter: number | null;
  pushing: boolean;
}

export class Simulation {
  p: SimParams;
  k: Derived;
  s!: State;
  drive: DriveState = initDrive();
  ctrl: CtrlState;
  t = 0;
  e = 0;
  yH = 0;
  vH = 0;
  aH = 0;
  yH0 = 0;
  hoistCmd: HoistCmd = 'stop';
  hoistSpeed: number;
  /** pause hoisting while the bundle is out of level (only with the balancer active) */
  interlock = true;
  private paused = false;
  private pushLeft = 0;
  private pushForce: Vec = [0, -1500];
  private diag: Diagnostics = { tension: [0, 0], stretch: [0, 0], normal: [0, 0], hookForce: 0 };
  private acc: number[] = [0, 0, 0, 0, 0];
  private liftOff: number | null = null;
  private lastOutOfTol = 0;
  private levelAt: number | null = null;
  private peakTilt = 0;
  private energy = 0;
  private peakPel = 0;
  private peakF = 0;

  constructor(p: SimParams = defaultParams(), seed = 1, e = 0.25) {
    this.p = p;
    this.k = derive(p.plant);
    this.ctrl = initCtrl(seed);
    this.hoistSpeed = p.hoist.defaultSpeed;
    this.placeOnFloor(e);
  }

  /** Bundle lying on the floor under the beam, belts slack, carriage centred. */
  placeOnFloor(e: number) {
    const pp = this.p.plant;
    this.e = e;
    const sink = (pp.M * pp.g) / 2 / this.k.kg;
    this.s = { th: 0, u: 0, xB: -e, yB: this.k.d - sink, ps: 0, dth: 0, du: 0, dxB: 0, dyB: 0, dps: 0 };
    this.yH0 = pp.bundleHeight + pp.L - this.p.hoist.initialSlack + pp.h;
    this.yH = this.yH0;
    this.vH = 0;
    this.aH = 0;
    this.hoistCmd = 'stop';
    this.paused = false;
    this.drive = initDrive();
    this.liftOff = null;
    this.levelAt = null;
    this.peakTilt = 0;
  }

  /** Re-slinging is only possible while the belts are slack on the floor. */
  canReposition(): boolean {
    return this.diag.tension[0] < 1 && this.diag.tension[1] < 1 && this.diag.normal[0] > 0 && this.diag.normal[1] > 0 && this.vH === 0;
  }

  setMisalignment(e: number): boolean {
    if (!this.canReposition()) return false;
    const keepU = this.s.u;
    const keepDu = this.s.du;
    const keepTh = this.s.th;
    const keepDth = this.s.dth;
    const sink = (this.p.plant.M * this.p.plant.g) / 2 / this.k.kg;
    this.e = e;
    this.s = { ...this.s, xB: -e, yB: this.k.d - sink, ps: 0, dxB: 0, dyB: 0, dps: 0, u: keepU, du: keepDu, th: keepTh, dth: keepDth };
    return true;
  }

  setBalancer(on: boolean) {
    this.ctrl.mode = on ? 'active' : 'off';
  }

  setHoist(cmd: HoistCmd) {
    this.hoistCmd = cmd;
  }

  push(duration = 1.0, force = 1500) {
    this.pushLeft = duration;
    this.pushForce = [0, -force];
  }

  private clearanceOf(s: State): number {
    const pp = this.p.plant;
    const hl = pp.bundleLength / 2;
    const d = this.k.d;
    const c = Math.cos(s.ps);
    const sn = Math.sin(s.ps);
    // bottom corners: CG + (±hl)·b1 − d·bn
    const yL = s.yB - hl * sn - d * c;
    const yR = s.yB + hl * sn - d * c;
    return Math.min(yL, yR);
  }

  private deriv(s: State, F: number, Fcmd: number, yH: number, vH: number, Fd: Vec, diag?: Diagnostics) {
    const pp = this.p.plant;
    const dp = this.p.drive;
    const Fu = F + railFriction(dp, pp, s.du, s.th) + bufferForce(dp, pp, s.u, s.du);
    const a = dynamics(pp, this.k, s, { yH, vH, aH: this.aH, e: this.e, Fu, Fd }, diag);
    return [s.dth, s.du, s.dxB, s.dyB, s.dps, a[0], a[1], a[2], a[3], a[4], (Fcmd - F) / dp.tauForce, a];
  }

  step() {
    const { dt, ctrl: cp, plant: pp, drive: dp, hoist: hp } = this.p;

    // ---- hoist: accel-limited speed profile, automatic stops ----
    if (this.hoistCmd === 'up' && this.clearanceOf(this.s) >= hp.liftClearance) this.hoistCmd = 'stop';
    if (this.hoistCmd === 'down' && this.yH <= this.yH0) this.hoistCmd = 'stop';
    const lockActive = this.interlock && this.ctrl.mode === 'active' && this.hoistCmd !== 'stop';
    const tilt = Math.abs(this.ctrl.psFast);
    // The balance only changes while part of the load rests on the floor; lifting a freely hanging
    // load further does not change its tilt, so the interlock only acts during the pick-up.
    const onFloor = this.ctrl.onFloor;
    const pauseAt = onFloor ? hp.pauseAbove : hp.pauseAboveHanging;
    const resumeAt = onFloor ? hp.resumeBelow : hp.resumeBelowHanging;
    if (!lockActive) this.paused = false;
    else if (!this.paused && tilt > pauseAt) this.paused = true;
    else if (this.paused && tilt < resumeAt) this.paused = false;
    const vTarget = this.paused ? 0 : this.hoistCmd === 'up' ? this.hoistSpeed : this.hoistCmd === 'down' ? -this.hoistSpeed : 0;
    const dv = Math.max(-hp.accel * dt, Math.min(hp.accel * dt, vTarget - this.vH));
    this.aH = dv / dt;
    const vH0 = this.vH;
    this.vH += dv;
    if (Math.abs(this.vH) < 1e-9 && vTarget === 0) this.vH = 0;

    // ---- controller ----
    this.ctrl.tNext -= dt;
    if (this.ctrl.tNext <= 1e-12) {
      this.ctrl.tNext += cp.Ts;
      controllerTick(cp, pp, this.ctrl, this.s.th, this.diag.tension, this.s.u, this.paused, hp.pauseAbove);
    }
    const vCmd = this.ctrl.mode === 'active' ? this.ctrl.vCmd : dp.kPos * (0 - this.s.u);
    const Fcmd = driveCommand(dp, pp, this.drive, vCmd, this.s.du, this.ctrl.thF, pp.g + this.aH, dt);
    const Fd: Vec = this.pushLeft > 0 ? this.pushForce : [0, 0];
    if (this.pushLeft > 0) this.pushLeft -= dt;

    // ---- RK4 on [θ u xB yB ψ θ̇ u̇ ẋB ẏB ψ̇ F] ----
    const toS = (x: number[]): State => ({ th: x[0], u: x[1], xB: x[2], yB: x[3], ps: x[4], dth: x[5], du: x[6], dxB: x[7], dyB: x[8], dps: x[9] });
    const x0 = [this.s.th, this.s.u, this.s.xB, this.s.yB, this.s.ps, this.s.dth, this.s.du, this.s.dxB, this.s.dyB, this.s.dps, this.drive.F];
    const y0 = this.yH;
    const f = (x: number[], tt: number, diag?: Diagnostics) => {
      const vH = vH0 + (this.vH - vH0) * tt;
      const yH = y0 + vH0 * dt * tt + 0.5 * this.aH * (dt * tt) ** 2;
      return this.deriv(toS(x), x[10], Fcmd, yH, vH, Fd, diag);
    };
    const add = (x: number[], kk: (number | number[])[], h: number) => x.map((v, i) => v + h * (kk[i] as number));
    const k1 = f(x0, 0, this.diag);
    const k2 = f(add(x0, k1, dt / 2), 0.5);
    const k3 = f(add(x0, k2, dt / 2), 0.5);
    const k4 = f(add(x0, k3, dt), 1);
    const x = x0.map((v, i) => v + (dt / 6) * ((k1[i] as number) + 2 * (k2[i] as number) + 2 * (k3[i] as number) + (k4[i] as number)));
    this.s = toS(x);
    this.drive.F = x[10];
    this.acc = k1[11] as number[];
    this.yH = y0 + vH0 * dt + 0.5 * this.aH * dt * dt;
    this.t += dt;

    // ---- bookkeeping ----
    const P = this.drive.F * this.s.du;
    const Pel = P >= 0 ? P / dp.efficiency : P * dp.efficiency;
    this.energy += Math.max(0, Pel) * dt;
    this.peakPel = Math.max(this.peakPel, Pel);
    this.peakF = Math.max(this.peakF, Math.abs(this.drive.F));

    const airborne = this.diag.normal[0] === 0 && this.diag.normal[1] === 0;
    if (airborne && this.liftOff === null) {
      this.liftOff = this.t;
      this.peakTilt = 0;
      this.lastOutOfTol = this.t;
      this.levelAt = null;
    }
    if (!airborne && this.diag.normal[0] > 0 && this.diag.normal[1] > 0) this.liftOff = null;
    if (this.liftOff !== null) {
      this.peakTilt = Math.max(this.peakTilt, Math.abs(this.s.ps));
      if (Math.abs(this.s.ps) > cp.tolerance) {
        this.lastOutOfTol = this.t;
        this.levelAt = null;
      } else if (this.levelAt === null && this.t - this.lastOutOfTol > 3) {
        this.levelAt = this.lastOutOfTol - this.liftOff;
      }
    }
  }

  advance(span: number) {
    const n = Math.round(span / this.p.dt);
    for (let i = 0; i < n; i++) this.step();
  }

  /** Run until a condition holds or timeout; returns true if reached. */
  runUntil(cond: (s: Simulation) => boolean, timeout: number): boolean {
    const n = Math.round(timeout / this.p.dt);
    for (let i = 0; i < n; i++) {
      this.step();
      if (cond(this)) return true;
    }
    return false;
  }

  phase(): Phase {
    const [TL, TR] = this.diag.tension;
    const [NL, NR] = this.diag.normal;
    if (NL === 0 && NR === 0) return 'hanging';
    if (TL < 1 && TR < 1) return 'slack';
    if (NL > 0 && NR > 0) return 'taking-load';
    return 'tipping';
  }

  telemetry(): Telemetry {
    const pp = this.p.plant;
    const dp = this.p.drive;
    const s = this.s;
    const P = this.drive.F * s.du;
    const ddu = this.acc[1] ?? 0;
    return {
      t: this.t,
      phase: this.phase(),
      hoist: this.paused ? 'paused' : this.hoistCmd,
      interlock: this.interlock,
      yH: this.yH,
      vH: this.vH,
      clearance: Math.max(0, this.clearanceOf(s)),
      th: s.th,
      ps: s.ps,
      psEst: this.ctrl.psF,
      u: s.u,
      du: s.du,
      ddu,
      vCmd: this.ctrl.vCmd,
      uIdeal: idealCarriage(pp, this.e),
      e: this.e,
      F: this.drive.F,
      Finertia: pp.mc * ddu,
      Fgravity: pp.mc * pp.g * Math.sin(s.th),
      Ffriction: -railFriction(dp, pp, s.du, s.th),
      Pmech: P,
      Pel: P >= 0 ? P / dp.efficiency : P * dp.efficiency,
      energyJ: this.energy,
      peakPel: this.peakPel,
      peakF: this.peakF,
      tension: [this.diag.tension[0], this.diag.tension[1]],
      normal: [this.diag.normal[0], this.diag.normal[1]],
      hookForce: this.diag.hookForce,
      mode: this.ctrl.mode,
      forceSat: this.drive.forceSat,
      speedSat: Math.abs(this.drive.vRef) >= dp.speedMax * 0.999,
      atStroke: Math.abs(s.u) >= usableStroke(pp) - 0.005,
      inTol: Math.abs(s.ps) <= this.p.ctrl.tolerance,
      sinceLiftOff: this.liftOff === null ? null : this.t - this.liftOff,
      peakTiltHanging: this.peakTilt,
      levelAfter: this.levelAt,
      pushing: this.pushLeft > 0,
    };
  }
}
