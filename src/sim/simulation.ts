/**
 * Fixed-step simulation: plant (RK4) + servo drive + 100 Hz controller + disturbances.
 * Shared by the browser UI, the tests and the tuning script.
 */
import { defaultParams, type SimParams, usableStroke } from './params';
import {
  accelerations,
  derive,
  type Derived,
  endForceToGeneralised,
  type MechState,
  slingTensions,
  type Vec,
} from './model';
import { driveCommand, initDrive, railForces, type DriveState } from './drive';
import { controllerTick, initCtrl, setMode, type CtrlState, type Mode } from './controller';
import { idealCarriage } from './sizing';

export interface Telemetry {
  t: number;
  th: number;
  ph: number;
  u: number;
  du: number;
  ddu: number;
  uRef: number;
  uIdeal: number;
  e: number;
  eTarget: number;
  F: number;
  power: number;
  tension: [number, number];
  mode: Mode;
  forceSat: boolean;
  speedSat: boolean;
  atStroke: boolean;
  inTol: boolean;
  /** time since the tilt last left the tolerance band */
  timeInTol: number;
  /** time from the last setpoint/mode change until the tilt stayed inside tolerance (null while settling) */
  settleTime: number | null;
  pushing: boolean;
}

export class Simulation {
  p: SimParams;
  k: Derived;
  s: MechState = { th: 0, ph: 0, u: 0, dth: 0, dph: 0, du: 0 };
  drive: DriveState = initDrive();
  ctrl: CtrlState;
  t = 0;
  e = 0;
  eTarget = 0;
  private pushLeft = 0;
  private pushForce: Vec = [0, -1500];
  private lastAcc: [number, number, number] = [0, 0, 0];
  private lastChange = 0;
  private lastOutOfTol = 0;
  private settle: number | null = 0;

  constructor(p: SimParams = defaultParams(), seed = 1) {
    this.p = p;
    this.k = derive(p.plant);
    this.ctrl = initCtrl(seed);
  }

  /** Put the system in static equilibrium for misalignment e with the carriage at u. */
  settleStatic(e: number, u = 0) {
    this.e = this.eTarget = e;
    const pp = this.p.plant;
    const D = pp.beamMass * pp.h + pp.mc * pp.h + pp.M * this.k.b;
    this.s = { th: Math.atan((pp.M * e - pp.mc * u) / D), ph: 0, u, dth: 0, dph: 0, du: 0 };
    this.ctrl.thF = this.s.th;
    this.ctrl.wF = 0;
    this.drive.vRef = 0;
    this.drive.F = pp.mc * pp.g * Math.sin(this.s.th);
  }

  setMisalignment(e: number) {
    if (e !== this.eTarget) this.markChange();
    this.eTarget = e;
  }

  setBalancer(on: boolean) {
    const m: Mode = on ? 'active' : 'off';
    if (m !== this.ctrl.mode) this.markChange();
    setMode(this.p.ctrl, this.ctrl, m, this.s.u);
  }

  push(duration = 1.0, force = 1500) {
    this.pushLeft = duration;
    this.pushForce = [0, -force];
    this.markChange();
  }

  private markChange() {
    this.lastChange = this.t;
    this.settle = null;
  }

  private deriv(s: MechState, F: number, Fcmd: number, Fd: Vec): [number[], [number, number, number]] {
    const pp = this.p.plant;
    const [Qth, Qph] = Fd[0] || Fd[1] ? endForceToGeneralised(pp, this.k, s, this.e, Fd) : [0, 0];
    const Fu = F + railForces(this.p.drive, pp, s.u, s.du, s.th);
    const acc = accelerations(pp, this.k, s, this.e, { Fu, Qth, Qph });
    const dF = (Fcmd - F) / this.p.drive.tauForce;
    return [[s.dth, s.dph, s.du, acc[0], acc[1], acc[2], dF], acc];
  }

  /** Advance one physics step. */
  step() {
    const { dt, ctrl: cp, plant: pp, drive: dp } = this.p;

    // slider → bundle position in the belts (rate limited)
    const de = this.eTarget - this.e;
    const maxDe = this.p.slingRate * dt;
    this.e += Math.max(-maxDe, Math.min(maxDe, de));

    // controller at 1/Ts
    this.ctrl.tNext -= dt;
    if (this.ctrl.tNext <= 1e-12) {
      this.ctrl.tNext += cp.Ts;
      controllerTick(cp, pp, this.ctrl, this.s.th, this.s.dth, this.drive.speedSat);
    }

    const Fcmd = driveCommand(dp, pp, this.drive, this.ctrl.uRef, this.s.u, this.s.du, this.ctrl.thF, dt);
    const Fd: Vec = this.pushLeft > 0 ? this.pushForce : [0, 0];
    if (this.pushLeft > 0) this.pushLeft -= dt;

    // RK4 on [θ, φ, u, θ̇, φ̇, u̇, F]
    const x0 = [this.s.th, this.s.ph, this.s.u, this.s.dth, this.s.dph, this.s.du, this.drive.F];
    const toS = (x: number[]): MechState => ({ th: x[0], ph: x[1], u: x[2], dth: x[3], dph: x[4], du: x[5] });
    const add = (x: number[], k: number[], h: number) => x.map((v, i) => v + h * k[i]);
    const [k1, acc] = this.deriv(toS(x0), x0[6], Fcmd, Fd);
    const x1 = add(x0, k1, dt / 2);
    const [k2] = this.deriv(toS(x1), x1[6], Fcmd, Fd);
    const x2 = add(x0, k2, dt / 2);
    const [k3] = this.deriv(toS(x2), x2[6], Fcmd, Fd);
    const x3 = add(x0, k3, dt);
    const [k4] = this.deriv(toS(x3), x3[6], Fcmd, Fd);
    const x = x0.map((v, i) => v + (dt / 6) * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]));
    this.s = toS(x);
    this.drive.F = x[6];
    this.lastAcc = acc;
    this.t += dt;

    // tolerance bookkeeping
    const inTol = Math.abs(this.s.th) <= cp.tolerance;
    if (!inTol) this.lastOutOfTol = this.t;
    if (this.settle === null && inTol && this.t - this.lastOutOfTol > 2.0 && this.e === this.eTarget) {
      this.settle = Math.max(0, this.lastOutOfTol - this.lastChange);
    }
  }

  /** Advance by a time span (in fixed steps). */
  advance(span: number) {
    const n = Math.round(span / this.p.dt);
    for (let i = 0; i < n; i++) this.step();
  }

  telemetry(): Telemetry {
    const pp = this.p.plant;
    const Fd: Vec = this.pushLeft > 0 ? this.pushForce : [0, 0];
    const tension = slingTensions(pp, this.k, this.s, this.e, this.lastAcc, Fd);
    const inTol = Math.abs(this.s.th) <= this.p.ctrl.tolerance;
    return {
      t: this.t,
      th: this.s.th,
      ph: this.s.ph,
      u: this.s.u,
      du: this.s.du,
      ddu: this.lastAcc[2],
      uRef: this.ctrl.uRef,
      uIdeal: idealCarriage(pp, this.e),
      e: this.e,
      eTarget: this.eTarget,
      F: this.drive.F,
      power: this.drive.F * this.s.du,
      tension,
      mode: this.ctrl.mode,
      forceSat: this.drive.forceSat,
      speedSat: this.drive.speedSat,
      atStroke: Math.abs(this.s.u) >= usableStroke(pp) - 0.005,
      inTol,
      timeInTol: this.t - this.lastOutOfTol,
      settleTime: this.settle,
      pushing: this.pushLeft > 0,
    };
  }
}
