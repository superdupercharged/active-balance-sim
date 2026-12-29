/** Live telemetry, balancer specs and static design figures (DOM). */
import type { SimParams } from '../sim/params';
import { usableStroke } from '../sim/params';
import type { Telemetry } from '../sim/simulation';
import { hookLoadKg, maxCorrectable, requiredMass, restoringD, staticTilt } from '../sim/sizing';
import { derive } from '../sim/model';

const DEG = 180 / Math.PI;
const sgn = (v: number, d = 3) => {
  const r = Math.abs(v) < 0.5 * 10 ** -d ? 0 : v;
  return `${r >= 0 ? '+' : '−'}${Math.abs(r).toFixed(d)}`;
};

type Row = { k: string; id: string };

function build(dl: HTMLElement, rows: Row[]) {
  dl.innerHTML = rows.map((r) => `<dt>${r.k}</dt><dd id="${r.id}">–</dd>`).join('');
}

export class Panel {
  private el = new Map<string, HTMLElement>();

  constructor(private p: SimParams) {
    build(document.getElementById('kvBalancer')!, [
      { k: 'State', id: 'b-state' },
      { k: 'Counterweight (constant)', id: 'b-mass' },
      { k: 'Position u', id: 'b-u' },
      { k: 'Ideal u* = M·δ / m_c', id: 'b-ui' },
      { k: 'Setpoint u_ref', id: 'b-ur' },
      { k: 'Speed', id: 'b-v' },
      { k: 'Acceleration', id: 'b-a' },
      { k: 'Drive force', id: 'b-f' },
      { k: 'Drive power', id: 'b-p' },
      { k: 'Stroke used', id: 'b-stroke' },
      { k: 'Limits', id: 'b-lim' },
    ]);
    build(document.getElementById('kvLoads')!, [
      { k: 'Bundle tilt θ', id: 'l-th' },
      { k: 'End height difference', id: 'l-dh' },
      { k: 'Tilt without balancer', id: 'l-th0' },
      { k: 'Sway in slings φ', id: 'l-ph' },
      { k: 'Sling left (3 t WLL)', id: 'l-tl' },
      { k: 'Sling right (3 t WLL)', id: 'l-tr' },
      { k: 'Hook load (static)', id: 'l-hook' },
      { k: 'In tolerance for', id: 'l-intol' },
      { k: 'Last settling time', id: 'l-settle' },
    ]);
    document.querySelectorAll<HTMLElement>('.kv dd').forEach((e) => this.el.set(e.id, e));
    this.specs();
  }

  private set(id: string, v: string, cls = '') {
    const e = this.el.get(id);
    if (!e) return;
    if (e.textContent !== v) e.textContent = v;
    if (e.className !== cls) e.className = cls;
  }

  update(t: Telemetry) {
    const p = this.p;
    const pp = p.plant;
    const dp = p.drive;
    const tol = p.ctrl.tolerance;
    const lim = usableStroke(pp);
    const parked = t.mode === 'off' && Math.abs(t.u) < 0.002 && Math.abs(t.du) < 0.002;
    this.set('b-state', t.mode === 'active' ? 'ACTIVE · levelling' : parked ? 'OFF · parked at centre' : 'OFF · returning to centre', t.mode === 'active' ? 'ok' : '');
    this.set('b-mass', `${pp.mc.toFixed(0)} kg`, 'hi');
    this.set('b-u', `${sgn(t.u)} m`, 'hi');
    const uiTxt = Math.abs(t.uIdeal) > lim ? `${sgn(t.uIdeal)} m (beyond stroke!)` : `${sgn(t.uIdeal)} m`;
    this.set('b-ui', uiTxt, Math.abs(t.uIdeal) > lim ? 'bad' : '');
    this.set('b-ur', `${sgn(t.uRef)} m`);
    this.set('b-v', `${sgn(t.du, 3)} m/s`, Math.abs(t.du) > 0.97 * dp.speedMax ? 'warn' : '');
    this.set('b-a', `${sgn(t.ddu, 2)} m/s²`);
    const fu = Math.abs(t.F) / dp.forceMax;
    this.set('b-f', `${sgn(t.F / 1000, 2)} kN · ${(fu * 100).toFixed(0)} %`, fu > 0.97 ? 'bad' : fu > 0.75 ? 'warn' : '');
    this.set('b-p', `${sgn(t.power / 1000, 2)} kW`);
    this.set('b-stroke', `${((Math.abs(t.u) / lim) * 100).toFixed(0)} % of ±${lim.toFixed(2)} m`, t.atStroke ? 'bad' : '');
    const flags = [t.forceSat && 'force', t.speedSat && 'speed', t.atStroke && 'stroke end'].filter(Boolean).join(' · ');
    this.set('b-lim', flags ? `saturated: ${flags}` : 'none', flags ? 'warn' : 'ok');

    const thd = t.th * DEG;
    this.set('l-th', `${sgn(thd, 2)}°`, Math.abs(t.th) <= tol ? 'ok' : Math.abs(t.th) <= 4 * tol ? 'warn' : 'bad');
    this.set('l-dh', `${(pp.bundleLength * Math.sin(Math.abs(t.th)) * 1000).toFixed(0)} mm`);
    this.set('l-th0', `${sgn(staticTilt(pp, t.e) * DEG, 2)}°`);
    this.set('l-ph', `${sgn(t.ph * DEG, 2)}°`);
    const wll = 3000 * pp.g;
    for (const [id, T] of [['l-tl', t.tension[0]], ['l-tr', t.tension[1]]] as const) {
      const u = T / wll;
      this.set(id, `${(T / 1000).toFixed(1)} kN · ${(u * 100).toFixed(0)} % WLL`, u > 0.9 ? 'bad' : u > 0.6 ? 'warn' : '');
    }
    this.set('l-hook', `${(hookLoadKg(pp) / 1000).toFixed(2)} t`);
    this.set('l-intol', t.inTol ? `${t.timeInTol.toFixed(1)} s` : 'out of tolerance', t.inTol ? 'ok' : 'bad');
    this.set('l-settle', t.settleTime === null ? 'settling…' : `${t.settleTime.toFixed(1)} s`);
  }

  private specs() {
    const p = this.p;
    const pp = p.plant;
    const dp = p.drive;
    const cp = p.ctrl;
    const k = derive(pp);
    const D = restoringD(pp);
    const J = pp.beamMass * pp.h ** 2 + k.Ib + k.IB + pp.M * k.b ** 2 + pp.mc * pp.h ** 2;
    const Tp = (2 * Math.PI) / Math.sqrt((pp.g * D) / J);
    const Ts = 2 * Math.PI * Math.sqrt(pp.L / pp.g);
    const lim = usableStroke(pp);
    const items: [string, string, string][] = [
      ['Bundle', `${pp.M} kg · ${pp.bundleLength} m`, 'copper tubes, CG at 2.0 m'],
      ['Belts (ideal)', '1.00 m / 3.00 m', `δ range ±0.50 m`],
      ['Sensitivity (uncontrolled)', `${((staticTilt(pp, 0.01) * DEG)).toFixed(2)}° per cm`, 'tan θ = M·δ / D'],
      ['Worst tilt without balancer', `${(staticTilt(pp, 0.5) * DEG).toFixed(1)}°`, `δ = 0.5 m, D = ${D.toFixed(0)} kg·m`],
      ['Minimum counterweight', `${requiredMass(pp).toFixed(0)} kg`, `m_c ≥ M·δmax / u_max = ${pp.M}·0.5 / ${lim}`],
      ['Chosen counterweight', `${pp.mc} kg`, `+${(((pp.mc / requiredMass(pp)) - 1) * 100).toFixed(0)} % reserve · lead-filled U-saddle`],
      ['Rail / usable stroke', `±${pp.railHalf.toFixed(2)} m / ±${lim.toFixed(2)} m`, `carriage ${pp.carriageLength} m, buffers ${pp.bufferGap} m`],
      ['Max correctable δ', `±${maxCorrectable(pp).toFixed(3)} m`, 'u_max · m_c / M'],
      ['Hook load', `${(hookLoadKg(pp) / 1000).toFixed(2)} t`, `+${((pp.mc + pp.beamMass) / pp.M * 100).toFixed(0)} % over bundle`],
      ['Drive', `${dp.forceMax / 1000} kN · ${dp.speedMax} m/s`, `a_max ${dp.accelMax} m/s², ${dp.tauForce * 1000} ms lag, ≈${((dp.forceMax * dp.speedMax) / 1000).toFixed(1)} kW`],
      ['Pendulum periods', `${Tp.toFixed(2)} s / ${Ts.toFixed(2)} s`, 'pitch about hook / sway in slings'],
      ['Controller', `PID @ ${(1 / cp.Ts).toFixed(0)} Hz`, `Kp ${cp.Kp} · Ki ${cp.Ki} · Kd ${cp.Kd} (m/rad), tol ±${(cp.tolerance * DEG).toFixed(1)}°`],
    ];
    document.getElementById('specs')!.innerHTML = items
      .map(([k, v, f]) => `<div class="spec"><div class="k">${k}</div><div class="v">${v}</div><div class="f">${f}</div></div>`)
      .join('');
  }
}
