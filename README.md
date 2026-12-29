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

* **The lift from the floor.** The bundle starts on the floor with slack slings. **▲ Lift** raises the hook slowly (1 / 2 / 4 m/min)
  up to 1 m clearance. The belts tighten, the light end lifts off first and the bundle tips, then it hangs free.
* **Misalignment slider** (δ = −50 … +50 cm): belt positions on the bundle (ideal 1 m / 3 m). It only works while the bundle lies on
  the floor, like re-slinging in reality.
* **Multibody physics**: beam and carriage pivot on a hook that is moving up, the bundle is a free rigid body on elastic, tension-only
  textile slings, and the floor contact has friction.
* **Quasi-static balancer**: a 2.5 t weight is not moved dynamically. A slow gear-motor drive (0.05 m/s, 0.05 m/s²) trims the weight
  *during* the pick-up. A tilt interlock pauses the hoist while the bundle tips with one end still on the floor, and the weight then creeps
  to its position.
* **Drive force and power**: live breakdown into inertia, gravity on the tilted rail and friction, mechanical and electrical
  power and energy, plus a table of the theoretical power for each case.
* **Real-time plot**: tilt against the ±0.5° tolerance, carriage against the ideal position, drive power.

## Key numbers (derived in [docs/physics.md](docs/physics.md))

| Quantity | Value |
|---|---|
| Bundle | 4000 kg, 4.0 m × ⌀≈0.55 m |
| Spreader beam | 2.0 m, 450 kg, hook pin 0.6 m above beam axis |
| Required counterweight (min) | m_c ≥ M·δ_max / u_max = 4000·0.5 / 0.85 = **2353 kg** |
| Chosen counterweight | **2500 kg** (6 % reserve, corrects up to δ = ±0.53 m) |
| Usable carriage travel | ±0.85 m on the ±1.0 m rail |
| Uncontrolled tilt per cm of misalignment | ≈ 0.43° / cm (20.8° at 50 cm) |
| Level tolerance | ±0.5° |
| Total hook load | 6.95 t (bundle + beam + counterweight) |
| Carriage drive | 0.05 m/s, 0.05 m/s², 10 kN max, η 0.75 |
| Peak tilt after lift-off (balancer on, 2 m/min) | 0.63–0.81° for δ from 0.1 to 0.5 m, settling to < 0.05° |
| Drive power, levelling during the lift | **≈ 50 W peak, < 0.8 kN** |
| Drive power, correcting a load already hanging 21° | ≈ 635 W peak, 9 kN (gravity on the tilted rail dominates) |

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
tests/          vitest: sizing, energy conservation, floor rest state, full lifts in tolerance and power
docs/           physics derivation, sizing math, controller design, assumptions
```

## Documentation

* [CONTEXT.md](CONTEXT.md): full project context (brief, design decisions, architecture, status)
* [docs/physics.md](docs/physics.md): model, equations of motion, sizing of the counterweight
* [docs/controller.md](docs/controller.md): control architecture, tuning and achieved performance
* [docs/assumptions.md](docs/assumptions.md): every assumption we made where the spec was silent
