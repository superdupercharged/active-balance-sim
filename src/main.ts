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

let sim = new Simulation(params, (Math.random() * 1e9) | 0);
sim.settleStatic(START_DELTA, 0);

const scene = new Scene($('scene'), params);
const plot = new Plot($('plot'), params.ctrl.tolerance * DEG, usableStroke(params.plant));
const panel = new Panel(params);

const slider = $<HTMLInputElement>('delta');
const deltaOut = $<HTMLOutputElement>('deltaOut');
const balancer = $<HTMLInputElement>('balancer');
const balState = $('balState');
const status = $('status');
const hudTilt = $('hudTilt');
const pauseBtn = $<HTMLButtonElement>('pause');
const speedSel = $<HTMLSelectElement>('speed');

let paused = false;
let speed = 1;

function showDelta(cm: number) {
  deltaOut.textContent = `${cm >= 0 ? '+' : '−'}${Math.abs(cm).toFixed(1)} cm`;
  const d = cm / 100;
  $('beltL').style.left = `${((1 + d) / 4) * 100}%`;
  $('beltR').style.left = `${((3 + d) / 4) * 100}%`;
  $('beltLtxt').textContent = (1 + d).toFixed(2);
  $('beltRtxt').textContent = (3 + d).toFixed(2);
}

let markTimer = 0;
function setDelta(cm: number, mark = true) {
  slider.value = String(cm);
  showDelta(cm);
  sim.setMisalignment(cm / 100);
  if (mark) {
    // collapse rapid slider drags into one marker
    clearTimeout(markTimer);
    markTimer = window.setTimeout(() => plot.mark(sim.t, `δ ${cm >= 0 ? '+' : '−'}${Math.abs(cm).toFixed(0)} cm`), 250);
  }
}

slider.addEventListener('input', () => setDelta(parseFloat(slider.value)));
document.querySelectorAll<HTMLButtonElement>('.presets button').forEach((b) =>
  b.addEventListener('click', () => setDelta(parseFloat(b.dataset.delta!))),
);

function applyBalancer() {
  sim.setBalancer(balancer.checked);
  balState.textContent = balancer.checked ? 'ON' : 'OFF';
  plot.mark(sim.t, balancer.checked ? 'balancer ON' : 'balancer OFF');
}
balancer.addEventListener('change', applyBalancer);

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
  sim = new Simulation(params, (Math.random() * 1e9) | 0);
  sim.settleStatic(START_DELTA, 0);
  balancer.checked = false;
  balState.textContent = 'OFF';
  slider.value = String(START_DELTA * 100);
  showDelta(START_DELTA * 100);
  plot.reset();
});
const zoomAuto = $('zoomAuto');
const zoomTol = $('zoomTol');
zoomAuto.addEventListener('click', () => { plot.zoom = 'auto'; zoomAuto.classList.add('on'); zoomTol.classList.remove('on'); });
zoomTol.addEventListener('click', () => { plot.zoom = 'tol'; zoomTol.classList.add('on'); zoomAuto.classList.remove('on'); });

showDelta(START_DELTA * 100);

// ---------- main loop: fixed physics steps, render per frame ----------
let last = performance.now();
let acc = 0;
let lastPanel = 0;
let lastSample = -1;

function frame(now: number) {
  const real = Math.min(0.1, (now - last) / 1000);
  last = now;
  if (!paused) {
    acc += real * speed;
    const n = Math.floor(acc / params.dt);
    acc -= n * params.dt;
    for (let i = 0; i < n; i++) {
      sim.step();
      if (sim.t - lastSample >= 0.02) {
        lastSample = sim.t;
        plot.push({ t: sim.t, th: sim.s.th, u: sim.s.u, ui: (params.plant.M * sim.e) / params.plant.mc, ur: sim.ctrl.uRef });
      }
    }
  }
  const tm = sim.telemetry();
  scene.draw(tm, sim.s, tm.mode === 'active');
  plot.draw();

  const thd = tm.th * DEG;
  hudTilt.textContent = `${thd >= 0 ? '+' : '−'}${Math.abs(thd).toFixed(2)}°`;
  const tol = params.ctrl.tolerance;
  const cls = tm.inTol ? 'ok' : tm.mode === 'active' ? 'warn' : 'bad';
  hudTilt.style.color = tm.inTol ? 'var(--ok)' : Math.abs(tm.th) <= 4 * tol ? 'var(--warn)' : 'var(--bad)';
  const txt = tm.inTol
    ? `LEVEL · within ±${(tol * DEG).toFixed(1)}°`
    : tm.atStroke && tm.mode === 'active'
      ? 'STROKE LIMIT'
      : tm.mode === 'active'
        ? `LEVELLING · ${Math.abs(thd).toFixed(1)}°`
        : `TILTED · ${Math.abs(thd).toFixed(1)}°`;
  if (status.textContent !== txt) status.textContent = txt;
  if (status.className !== `status ${cls}`) status.className = `status ${cls}`;

  if (now - lastPanel > 100) {
    lastPanel = now;
    panel.update(tm);
    $('strokePos').style.left = `${((tm.u + 1) / 2) * 100}%`;
    $('strokeIdeal').style.left = `${((Math.max(-1, Math.min(1, tm.uIdeal)) + 1) / 2) * 100}%`;
  }
  requestAnimationFrame(frame);
}
requestAnimationFrame(frame);
