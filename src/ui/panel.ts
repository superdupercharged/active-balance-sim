/** Live telemetry, drive force/power breakdown, specs and the theoretical power table (DOM). */
import type { SimParams } from '../sim/params';
import { slingStiffness, usableStroke } from '../sim/params';
import type { Telemetry } from '../sim/simulation';
import { hoistPower, hookLoadKg, maxCorrectable, moveTime, powerCase, requiredMass, restoringD, staticTilt } from '../sim/sizing';

const DEG = 180 / Math.PI;
const sgn = (v: number, d = 3) => {
  const r = Math.abs(v) < 0.5 * 10 ** -d ? 0 : v;
  return `${r >= 0 ? '+' : '−'}${Math.abs(r).toFixed(d)}`;
};
const kN = (v: number, d = 2) => `${sgn(v / 1000, d)} kN`;

type Row = { k: string; id: string };
const build = (dl: HTMLElement, rows: Row[]) => (dl.innerHTML = rows.map((r) => `<dt>${r.k}</dt><dd id="${r.id}">–</dd>`).join(''));

const PHASE: Record<string, string> = {
  slack: 'On the floor · belts slack',
  'taking-load': 'Taking the load · both ends on the floor',
  tipping: 'Tipping · one end still on the floor',
  hanging: 'Hanging free',
};

export class Panel {
  private el = new Map<string, HTMLElement>();

  constructor(private p: SimParams) {
    build(document.getElementById('kvBalancer')!, [
      { k: 'State', id: 'b-state' },
      { k: 'Counterweight (constant)', id: 'b-mass' },
      { k: 'Position u', id: 'b-u' },
      { k: 'Ideal u* = M·δ/m_c', id: 'b-ui' },
      { k: 'Speed', id: 'b-v' },
      { k: 'Acceleration', id: 'b-a' },
      { k: 'Stroke used', id: 'b-stroke' },
      { k: 'Limits', id: 'b-lim' },
    ]);
    build(document.getElementById('kvPower')!, [
      { k: 'Inertia m_c·a', id: 'p-in' },
      { k: 'Gravity m_c·g·sin θ', id: 'p-g' },
      { k: 'Rail friction', id: 'p-f' },
      { k: 'Drive force (max 10)', id: 'p-F' },
      { k: 'Mechanical F·v', id: 'p-P' },
      { k: 'Electrical (η 75 %)', id: 'p-Pel' },
      { k: 'Peak electrical', id: 'p-peak' },
      { k: 'Energy used', id: 'p-E' },
    ]);
    build(document.getElementById('kvLoads')!, [
      { k: 'Phase', id: 'l-phase' },
      { k: 'Bundle tilt θ (true)', id: 'l-th' },
      { k: 'Tilt seen by controller', id: 'l-est' },
      { k: 'Beam tilt', id: 'l-beam' },
      { k: 'Tilt without balancer', id: 'l-th0' },
      { k: 'Clearance above floor', id: 'l-clr' },
      { k: 'Hoist', id: 'l-hoist' },
      { k: 'Sling left (3 t WLL)', id: 'l-tl' },
      { k: 'Sling right (3 t WLL)', id: 'l-tr' },
      { k: 'Floor reaction L / R', id: 'l-n' },
      { k: 'Hook load (live)', id: 'l-hook' },
      { k: 'Hoist power', id: 'l-hp' },
      { k: 'Peak tilt after lift-off', id: 'l-peak' },
    ]);
    document.querySelectorAll<HTMLElement>('.kv dd').forEach((e) => this.el.set(e.id, e));
    this.specs();
    this.powerTable();
  }

  private set(id: string, v: string, cls = '') {
    const e = this.el.get(id);
    if (!e) return;
    if (e.textContent !== v) e.textContent = v;
    if (e.className !== cls) e.className = cls;
  }

  update(t: Telemetry, fastMode: boolean) {
    const p = this.p;
    const pp = p.plant;
    const dp = p.drive;
    const tol = p.ctrl.tolerance;
    const lim = usableStroke(pp);
    const parked = t.mode === 'off' && Math.abs(t.u) < 0.002 && Math.abs(t.du) < 0.001;
    const state =
      t.mode === 'active'
        ? fastMode
          ? 'ACTIVE · creep (on floor)'
          : Math.abs(t.du) > 0.0005
            ? 'ACTIVE · trimming'
            : 'ACTIVE · holding'
        : parked
          ? 'OFF · parked'
          : 'OFF · parking';
    this.set('b-state', state, t.mode === 'active' ? 'ok' : '');
    this.set('b-mass', `${pp.mc.toFixed(0)} kg`, 'hi');
    this.set('b-u', `${sgn(t.u)} m`, 'hi');
    this.set('b-ui', Math.abs(t.uIdeal) > lim ? `${sgn(t.uIdeal)} m (beyond stroke!)` : `${sgn(t.uIdeal)} m`, Math.abs(t.uIdeal) > lim ? 'bad' : '');
    this.set('b-v', `${sgn(t.du, 4)} m/s`, Math.abs(t.du) > 0.97 * dp.speedMax ? 'warn' : '');
    this.set('b-a', `${sgn(t.ddu, 3)} m/s²`);
    this.set('b-stroke', `${((Math.abs(t.u) / lim) * 100).toFixed(0)} % of ±${lim.toFixed(2)} m`, t.atStroke ? 'bad' : '');
    const flags = [t.forceSat && 'force', t.speedSat && 'speed', t.atStroke && 'stroke end'].filter(Boolean).join(' · ');
    this.set('b-lim', flags ? `at limit: ${flags}` : 'none', flags ? 'warn' : 'ok');

    this.set('p-in', kN(t.Finertia, 3));
    this.set('p-g', kN(t.Fgravity, 3));
    this.set('p-f', kN(Math.abs(t.du) > 1e-4 ? t.Ffriction : 0, 3));
    const fu = Math.abs(t.F) / dp.forceMax;
    this.set('p-F', `${kN(t.F)} · ${(fu * 100).toFixed(0)} %`, fu > 0.9 ? 'bad' : fu > 0.6 ? 'warn' : '');
    this.set('p-P', `${sgn(t.Pmech, 1)} W`);
    this.set('p-Pel', `${sgn(t.Pel, 1)} W`, 'hi');
    this.set('p-peak', `${t.peakPel.toFixed(0)} W`);
    this.set('p-E', `${(t.energyJ / 1000).toFixed(2)} kJ · ${(t.energyJ / 3600).toFixed(2)} Wh`);

    this.set('l-phase', PHASE[t.phase]);
    const thd = t.ps * DEG;
    this.set('l-th', `${sgn(thd, 2)}°`, Math.abs(t.ps) <= tol ? 'ok' : Math.abs(t.ps) <= 4 * tol ? 'warn' : 'bad');
    this.set('l-est', `${sgn(t.psEst * DEG, 2)}°`);
    this.set('l-beam', `${sgn(t.th * DEG, 2)}°`);
    this.set('l-th0', `${sgn(staticTilt(pp, t.e) * DEG, 1)}°`);
    this.set('l-clr', `${(t.clearance * 100).toFixed(1)} cm`);
    const hs = t.hoist === 'paused' ? 'PAUSED (interlock)' : t.hoist === 'up' ? 'lifting' : t.hoist === 'down' ? 'lowering' : 'stopped';
    this.set('l-hoist', `${hs} · ${(t.vH * 60).toFixed(2)} m/min`, t.hoist === 'paused' ? 'warn' : '');
    const wll = pp.slingWLL * pp.g;
    for (const [id, T] of [['l-tl', t.tension[0]], ['l-tr', t.tension[1]]] as const) {
      const u = T / wll;
      this.set(id, T < 1 ? 'slack' : `${(T / 1000).toFixed(1)} kN · ${(u * 100).toFixed(0)} %`, u > 0.9 ? 'bad' : u > 0.6 ? 'warn' : '');
    }
    this.set('l-n', `${(t.normal[0] / 1000).toFixed(1)} / ${(t.normal[1] / 1000).toFixed(1)} kN`);
    this.set('l-hook', `${(t.hookForce / pp.g / 1000).toFixed(2)} t`);
    this.set('l-hp', `${((t.hookForce * Math.max(0, t.vH)) / 1000).toFixed(2)} kW (mech.)`);
    this.set('l-peak', t.sinceLiftOff === null ? '–' : `${(t.peakTiltHanging * DEG).toFixed(2)}°`, t.peakTiltHanging <= 2 * tol ? 'ok' : 'warn');
  }

  private specs() {
    const p = this.p;
    const pp = p.plant;
    const dp = p.drive;
    const cp = p.ctrl;
    const D = restoringD(pp);
    const lim = usableStroke(pp);
    const items: [string, string, string][] = [
      ['Bundle', `${pp.M} kg · ${pp.bundleLength} m`, 'copper tubes, CG at 2.0 m'],
      ['Sensitivity (uncontrolled)', `${(staticTilt(pp, 0.01) * DEG).toFixed(2)}° per cm`, 'tan θ = M·δ / D'],
      ['Worst tilt without balancer', `${(staticTilt(pp, 0.5) * DEG).toFixed(1)}°`, `δ = 0.5 m, D = ${D.toFixed(0)} kg·m`],
      ['Minimum counterweight', `${requiredMass(pp).toFixed(0)} kg`, `m_c ≥ M·δmax / u_max = ${pp.M}·0.5 / ${lim}`],
      ['Chosen counterweight', `${pp.mc} kg`, `max correctable δ ±${maxCorrectable(pp).toFixed(2)} m`],
      ['Rail / usable stroke', `±${pp.railHalf.toFixed(2)} m / ±${lim.toFixed(2)} m`, `carriage ${pp.carriageLength} m, buffers ${pp.bufferGap} m`],
      ['Hook load', `${(hookLoadKg(pp) / 1000).toFixed(2)} t`, `+${(((pp.mc + pp.beamMass) / pp.M) * 100).toFixed(0)} % over bundle`],
      ['Carriage drive', `${dp.speedMax * 60} m/min · ${dp.accelMax} m/s²`, `${dp.forceMax / 1000} kN max, gear motor + rack, η ${dp.efficiency * 100} %`],
      ['Full stroke move 0.8 m', `${moveTime(dp, 0.8).toFixed(1)} s`, 'trapezoidal profile'],
      ['Hoist', `1 / 2 / 4 m/min`, `≈${(hoistPower(pp, 2 / 60) / 1000).toFixed(1)} kW at 2 m/min (6.95 t)`],
      ['Slings', `2 × ${pp.slingWLL / 1000} t WLL, ${pp.L} m`, `textile, ${pp.slingElongationAtWLL * 100} % stretch at WLL (k ${(slingStiffness(pp) / 1e3).toFixed(0)} kN/m)`],
      ['Controller', `quasi-static I-control`, `K ${cp.K} / ${cp.Kfast} m/s per rad, interlock ${(p.hoist.pauseAbove * DEG).toFixed(1)}°`],
    ];
    document.getElementById('specs')!.innerHTML = items
      .map(([k, v, f]) => `<div class="spec"><div class="k">${k}</div><div class="v">${v}</div><div class="f">${f}</div></div>`)
      .join('');
  }

  private powerTable() {
    const pp = this.p.plant;
    const dp = this.p.drive;
    const cases = [
      powerCase(pp, dp, 0.5, 'Slow lift with interlock: trim at ≤0.5° tilt'),
      powerCase(pp, dp, 1.5, 'Pick-up creep: heavy end on the floor, ~1.5° tilt'),
      powerCase(pp, dp, staticTilt(pp, 0.25) * DEG, 'Correcting a load already hanging tilted (δ 0.25 m)'),
      powerCase(pp, dp, staticTilt(pp, 0.5) * DEG, 'Correcting a load already hanging tilted (δ 0.5 m)'),
      powerCase(pp, { ...dp, speedMax: 0.3, accelMax: 1.0 }, staticTilt(pp, 0.5) * DEG, 'For comparison: "dynamic" drive 0.3 m/s, 1 m/s², at 20.8°', 0.3, 1.0),
    ];
    const f = (v: number) => (v >= 1000 ? `${(v / 1000).toFixed(2)} k` : v.toFixed(0) + ' ');
    const rows = cases
      .map(
        (c) =>
          `<tr><td>${c.label}</td><td>${c.tiltDeg.toFixed(1)}°</td><td>${f(c.Finertia)}N</td><td>${f(c.Fgravity)}N</td><td>${f(c.Ffriction)}N</td><td>${f(c.F)}N</td><td>${f(c.Pmech)}W</td><td class="hi">${f(c.Pel)}W</td></tr>`,
      )
      .join('');
    document.getElementById('powerTable')!.innerHTML = `<table>
      <caption>Theoretical drive power to move ${pp.mc} kg (at v = ${dp.speedMax} m/s, a = ${dp.accelMax} m/s² unless noted)</caption>
      <thead><tr><th>Case</th><th>tilt</th><th>m·a</th><th>m·g·sin θ</th><th>friction</th><th>F</th><th>P mech</th><th>P el (η 75 %)</th></tr></thead>
      <tbody>${rows}</tbody></table>`;
  }
}
