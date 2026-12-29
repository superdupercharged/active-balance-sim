# active-balance-sim

**Live demo:** https://superdupercharged.github.io/active-balance-sim/

A physics simulation of an **active load balancer** for an overhead (Cartesian/bridge) crane
handling 4 t bundles of copper tubes.

![scenario](docs/scenario.svg)

## The problem

A ceiling crane lifts a copper tube bundle (4 m long, 4 t) with a **2 m spreader beam**
on its hook. Two belts (slings) hang from the beam ends and wrap around the bundle.
Ideally the belts sit at **1 m and 3 m** along the bundle, so the bundle's centre of
gravity (CG) is exactly below the hook and the bundle hangs level.

In practice the worker rarely places the belts perfectly. If the belts are shifted by δ along the bundle,
the whole assembly rotates around the hook until the combined CG sits below it again.
**A 10 cm misplacement already tilts the bundle by about 4.3°, and 50 cm tilts it by about 21°.**

## The idea

A **counterweight carriage** runs on a rail along the spreader beam (±1 m rail). An inclinometer/IMU
measures the beam's tilt, and a controller drives the carriage so that the combined CG moves back
under the hook. The bundle then hangs level even when the belts are off by up to **±50 cm**.

## What the simulation shows

* **Misalignment slider** (δ = −50 … +50 cm): the belt positions on the bundle (ideal: 1 m / 3 m).
* **Nonlinear rigid-body dynamics** (Lagrangian, 3 DOF): beam/bundle pitch around the hook, longitudinal
  sway of the bundle in the slings (parallelogram mode) and the counterweight carriage. All inertial coupling is included.
* **Realistic drive**: a servo with force, speed and acceleration limits, motor lag, rail friction and end-stop buffers.
  The counterweight is heavy (2.5 t), so its motion lags. That lag and the reaction forces on the load are what the controller has to handle.
* **Tuned cascade controller**: tilt PID → carriage position → velocity → force, with gravity feed-forward and anti-windup.
* **Live visualisation**: tilting bundle, moving counterweight, sling loads, tilt angle, all specs and a
  real-time plot of the tilt against the tolerance band and the carriage motion.

## Key numbers (derived in [docs/physics.md](docs/physics.md))

| Quantity | Value |
|---|---|
| Bundle | 4000 kg, 4.0 m × ⌀≈0.55 m |
| Spreader beam | 2.0 m, 450 kg, hook pin 0.6 m above beam axis |
| Required counterweight (min) | m_c ≥ M·δ_max / u_max = 4000·0.5 / 0.85 = **2353 kg** |
| Chosen counterweight | **2500 kg** (6 % reserve, corrects up to δ = ±0.53 m) |
| Usable carriage travel | ±0.85 m on the ±1.0 m rail |
| Uncontrolled tilt per cm of misalignment | ≈ 0.43° / cm (20.8° at 50 cm) |
| Pendulum periods (pitch / sway) | ≈ 2.7 s / 2.8 s (coupled) |
| Level tolerance | ±0.5° |
| Total hook load | 6.95 t (bundle + beam + counterweight) |
| Levelling time | 6.9 s from the 20.8° worst case, 2.8 s from 10.7° (to stay within ±0.5°) |

## Run locally

```bash
npm install
npm run dev        # dev server
npm test           # physics + controller tests
npm run tune       # re-run the controller gain search
npm run build      # static build into dist/
```

Pushes to `main` are built and deployed to GitHub Pages by `.github/workflows/pages.yml`.

## Repository layout

```
src/sim/        physics model, drive, controller, simulation loop (framework-free TypeScript)
src/ui/         canvas scene renderer, real-time plot, telemetry panel
scripts/        controller tuning (node)
tests/          vitest: statics vs. analytic formula, energy conservation, closed-loop performance
docs/           physics derivation, sizing math, controller design, assumptions
```

## Documentation

* [CONTEXT.md](CONTEXT.md): full project context (brief, design decisions, architecture, status)
* [docs/physics.md](docs/physics.md): model, equations of motion, sizing of the counterweight
* [docs/controller.md](docs/controller.md): control architecture, tuning and achieved performance
* [docs/assumptions.md](docs/assumptions.md): every assumption we made where the spec was silent
