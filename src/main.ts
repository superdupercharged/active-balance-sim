import './style.css';
import { defaultParams, usableStroke } from './sim/params';
import { Simulation } from './sim/simulation';
import { Scene } from './ui/scene';
import { Plot } from './ui/plot';
import { Panel } from './ui/panel';

const DEG = 180 / Math.PI;
const $ = <T extends HTMLElement>(id: string) => document.getElementById(id) as T;

const params = defaultParams();
const START_DELTA = 0.25;

const slider = $<HTMLInputElement>('delta');
const deltaOut = $<HTMLOutputElement>('deltaOut');
const deltaLock = $('deltaLock');
const balancer = $<HTMLInputElement>('balancer');
const interlock = $<HTMLInputElement>('interlock');
const balState = $('balState');
const status = $('status');
const hudTilt = $('hudTilt');
const hudPhase = $('hudPhase');
const pauseBtn = $<HTMLButtonElement>('pause');
const speedSel = $<HTMLSelectElement>('speed');
const hoistSel = $<HTMLSelectElement>('hoistSpeed');
const liftBtn = $<HTMLButtonElement>('lift');
const stopBtn = $<HTMLButtonElement>('stop');
const lowerBtn = $<HTMLButtonElement>('lower');

let sim = makeSim();
const scene = new Scene($('scene'), params);
const plot = new Plot($('plot'), params.ctrl.tolerance * DEG, usableStroke(params.plant));
const panel = new Panel(params);
let paused = false;
let speed = 1;

function makeSim() {
  const s = new Simulation(params, (Math.random() * 1e9) | 0, parseFloat(slider.value) / 100);
  s.hoistSpeed = parseFloat(hoistSel.value) / 60;
  s.interlock = interlock.checked;
  s.setBalancer(balancer.checked);
  return s;
}

function showDelta(cm: number) {
  deltaOut.textContent = `${cm >= 0 ? '+' : '−'}${Math.abs(cm).toFixed(1)} cm`;
  const d = cm / 100;
  $('beltL').style.left = `${((1 + d) / 4) * 100}%`;
  $('beltR').style.left = `${((3 + d) / 4) * 100}%`;
  $('beltLtxt').textContent = (1 + d).toFixed(2);
  $('beltRtxt').textContent = (3 + d).toFixed(2);
}

function setDelta(cm: number) {
  if (!sim.setMisalignment(cm / 100)) {
    slider.value = String(sim.e * 100);
    return;
  }
  slider.value = String(cm);
  showDelta(cm);
}

slider.addEventListener('input', () => setDelta(parseFloat(slider.value)));
document.querySelectorAll<HTMLButtonElement>('.presets button').forEach((b) =>
  b.addEventListener('click', () => setDelta(parseFloat(b.dataset.delta!))),
);

balancer.addEventListener('change', () => {
  sim.setBalancer(balancer.checked);
  balState.textContent = balancer.checked ? 'ON' : 'OFF';
  plot.mark(sim.t, balancer.checked ? 'balancer ON' : 'balancer OFF');
});
interlock.addEventListener('change', () => (sim.interlock = interlock.checked));
hoistSel.addEventListener('change', () => (sim.hoistSpeed = parseFloat(hoistSel.value) / 60));

liftBtn.addEventListener('click', () => {
  sim.setHoist('up');
  plot.mark(sim.t, 'lift');
});
stopBtn.addEventListener('click', () => sim.setHoist('stop'));
lowerBtn.addEventListener('click', () => {
  sim.setHoist('down');
  plot.mark(sim.t, 'lower');
});
$('push').addEventListener('click', () => {
  sim.push(1.0, 1500);
  plot.mark(sim.t, 'push 1.5 kN');
});
pauseBtn.addEventListener('click', () => {
  paused = !paused;
  pauseBtn.textContent = paused ? 'Resume' : 'Pause';
});
speedSel.addEventListener('change', () => (speed = parseFloat(speedSel.value)));
$('reset').addEventListener('click', () => {
  sim = makeSim();
  plot.reset();
});
const zoomAuto = $('zoomAuto');
const zoomTol = $('zoomTol');
zoomAuto.addEventListener('click', () => { plot.zoom = 'auto'; zoomAuto.classList.add('on'); zoomTol.classList.remove('on'); });
zoomTol.addEventListener('click', () => { plot.zoom = 'tol'; zoomTol.classList.add('on'); zoomAuto.classList.remove('on'); });

slider.value = String(START_DELTA * 100);
showDelta(START_DELTA * 100);
sim = makeSim();

// ---------- main loop ----------
let last = performance.now();
let acc = 0;
let lastPanel = 0;
let lastSample = -1;
let lastPhase = '';

function frame(now: number) {
  const real = Math.min(0.1, (now - last) / 1000);
  last = now;
  if (!paused) {
    acc += real * speed;
    const n = Math.floor(acc / params.dt);
    acc -= n * params.dt;
    for (let i = 0; i < n; i++) {
      sim.step();
      if (sim.t - lastSample >= 0.05) {
        lastSample = sim.t;
        const pe = sim.drive.F * sim.s.du;
        plot.push({ t: sim.t, th: sim.s.ps, u: sim.s.u, ui: (params.plant.M * sim.e) / params.plant.mc, P: pe >= 0 ? pe / params.drive.efficiency : 0 });
      }
    }
  }
  const tm = sim.telemetry();
  if (tm.phase !== lastPhase) {
    if (lastPhase && tm.phase === 'hanging') plot.mark(tm.t, 'lift-off');
    if (lastPhase === 'hanging') plot.mark(tm.t, 'touch-down');
    lastPhase = tm.phase;
  }
  scene.draw(tm, sim.s);
  plot.draw();

  const thd = tm.ps * DEG;
  hudTilt.textContent = `${thd >= 0 ? '+' : '−'}${Math.abs(thd).toFixed(2)}°`;
  const tol = params.ctrl.tolerance;
  hudTilt.style.color = tm.inTol ? 'var(--ok)' : Math.abs(tm.ps) <= 4 * tol ? 'var(--warn)' : 'var(--bad)';
  const ph =
    tm.hoist === 'paused'
      ? 'Hoist paused · counterweight creeping'
      : { slack: 'On the floor · belts slack', 'taking-load': 'Taking the load', tipping: 'Tipping · one end on the floor', hanging: tm.hoist === 'up' ? 'Lifting' : tm.hoist === 'down' ? 'Lowering' : 'Hanging' }[tm.phase];
  const phTxt = `${ph}${tm.clearance > 0.005 ? ` · ${(tm.clearance * 100).toFixed(0)} cm` : ''}`;
  if (hudPhase.textContent !== phTxt) hudPhase.textContent = phTxt;
  hudPhase.className = tm.hoist === 'paused' ? 'phase paused' : 'phase';

  const cls = tm.phase === 'slack' ? 'ok' : tm.inTol ? 'ok' : tm.mode === 'active' ? 'warn' : 'bad';
  const txt =
    tm.phase === 'slack'
      ? 'READY TO LIFT'
      : tm.inTol
        ? `LEVEL · within ±${(tol * DEG).toFixed(1)}°`
        : tm.atStroke && tm.mode === 'active'
          ? 'STROKE LIMIT'
          : tm.mode === 'active'
            ? `LEVELLING · ${Math.abs(thd).toFixed(1)}°`
            : `TILTED · ${Math.abs(thd).toFixed(1)}°`;
  if (status.textContent !== txt) status.textContent = txt;
  if (status.className !== `status ${cls}`) status.className = `status ${cls}`;

  const canMove = sim.canReposition();
  slider.disabled = !canMove;
  deltaLock.hidden = canMove;
  document.querySelectorAll<HTMLButtonElement>('.presets button').forEach((b) => (b.disabled = !canMove));
  liftBtn.classList.toggle('active', tm.hoist === 'up' || tm.hoist === 'paused');
  lowerBtn.classList.toggle('active', tm.hoist === 'down');
  stopBtn.classList.toggle('active', tm.hoist === 'stop' && tm.phase !== 'slack');

  if (now - lastPanel > 100) {
    lastPanel = now;
    panel.update(tm, sim.ctrl.fastMode);
    $('strokePos').style.left = `${((tm.u + 1) / 2) * 100}%`;
    $('strokeIdeal').style.left = `${((Math.max(-1, Math.min(1, tm.uIdeal)) + 1) / 2) * 100}%`;
  }
  requestAnimationFrame(frame);
}
requestAnimationFrame(frame);
