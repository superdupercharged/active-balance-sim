# CONTEXT: active-balance-sim

This file is the full project context: the brief, the reasoning behind every design decision, the architecture and the current
status. Read it before changing anything. The README is the short public overview. The derivations are in `docs/`.

---

## 1. The brief (owner's requirements)

**Scenario.** An industrial hall with a Cartesian overhead crane (bridge + trolley + hoist) running under the ceiling. It handles
**bundles of copper tubes: 4 m long, 4 t**. A **2 m structure (spreader beam)** hangs on the crane hook. From each end of it a **belt
(sling)** goes down and around the bundle.

**Problem.** If the worker does not align the belts perfectly, the bundle hangs to one side. Ideally the belts sit at **1 m and 3 m**
along the bundle.

**Idea.** A device on the spreader beam that **actively balances** imperfect alignment, with a scope of **±50 cm** misalignment.

**The simulation must have:**

1. A realistic ("reality close") physics simulation of the scenario.
2. A **slider** for the belt position on the 4 m bundle, ideal 1 m / 3 m, adjustable by **±50 cm**.
3. A visualisation that **tilts the bundle dynamically** to match the misalignment and **shows the tilt angle**.
4. A **balancer on/off switch**. When it is on, the balancer counters any off-centring from the slider so the bundle stays **level at all times**.
5. A **proper controller** moving the **balance weight**, and the weight's motion **visualised**.
6. All **balancer specs** displayed: position, constant counterweight mass, anything else interesting.
7. **Do the math first** to find the mass needed.
8. The weight sits on a **rail on the structure** with **±1 m** travel (the structure is 2 m long).
9. **Inertia causes lag** when the weight moves. Model this realistically and **tune the controller** to do its job anyway.
10. A **real-time plot** of the tilt against the tolerance band, showing that motion.
11. A README and proper context in the repo. **GitHub Pages** hosts the online visualisation.
12. Anything unspecified gets reasonable assumptions, **clearly documented**.
13. Free choice of tech stack. Pick the best. A **cool, responsive, web-based** visualisation.
14. Push straight to the default branch (`main`).

---

## 2. Physical reasoning (summary, details in docs/physics.md)

### Why the bundle tilts
The beam, the slings and the bundle hang from a single hook pin. The two equal slings form a **parallelogram**, so the bundle stays
parallel to the beam. The whole assembly can only rotate about the hook until the **combined CG is vertically below the pin**.
Misplacing the belts by δ moves the bundle CG by δ relative to the beam centre:

    tan θ = (M·δ − m_c·u) / D,     D = m_b·h + m_c·h + M·(h + d) = 5270 kg·m

At 0.43° per cm, the ±0.5° tolerance is lost after only about 1 cm of misplacement. Without a balancer, δ = 50 cm gives θ ≈ 21°.

### What the balancer has to do
Move a mass m_c to u* = M·δ / m_c so that the moments about the hook cancel. With a usable stroke of ±0.85 m (±1 m rail minus
carriage length and buffers):

    m_c ≥ 4000 · 0.5 / 0.85 = 2353 kg   →   chosen 2500 kg

This is heavy: the hook load grows from 4.45 t to 6.95 t. That is a real engineering finding, so the docs state it openly.

### Why control is hard (the "lag")
* Pitch (T ≈ 2.7 s) and bundle sway in the slings (T ≈ 2.8 s) are two lightly damped, strongly coupled pendulum modes.
* Accelerating 2.5 t below the pivot creates a reaction torque that briefly pushes the wrong way.
* The drive has finite force (12 kN), speed (0.3 m/s) and acceleration, plus motor lag, sensor filtering, discrete control (100 Hz),
  friction and end stops.

---

## 3. Design decisions

| Decision | Choice | Rationale |
|---|---|---|
| Model fidelity | 3-DOF nonlinear Lagrangian (θ, φ, u) | Captures large-angle statics (up to 21°), the coupled modes and the carriage reaction. Rigid-body only. |
| Integrator | RK4, 0.5 ms fixed step, decoupled from rendering | Stable with stiff end-stop buffers, deterministic, the same in tests and browser |
| Actuator | Servo cascade: position → velocity → force, limits on every level, first-order force lag | This is how a real drive behaves. The inertia lag emerges from the physics instead of being faked. |
| Controller | PID on tilt producing the carriage position setpoint, gravity feed-forward in the drive, anti-windup | Integral action is needed because δ is unknown. D damps the pendulum. Gains come from a scripted search (`npm run tune`). |
| Sensor | IMU-fused tilt + rate with noise and filtering | Realistic measurement, no access to the true state |
| Slider semantics | Target δ, applied rate-limited (0.25 m/s) | 4 t cannot teleport. Treated as re-slinging the bundle. |
| Balancer off | Carriage returns to centre and holds | Fail-safe parking. Shows the natural tilt. |
| Stack | Vite + TypeScript, zero runtime deps, Canvas 2D | Fast, small, fully static (Pages), testable physics core |
| Tests | vitest: statics vs. formula, energy conservation, closed-loop tolerance | Guards the physics when parameters change |
| Deployment | GitHub Actions → `actions/deploy-pages` | Build + test on every push to `main` |

---

## 4. Architecture

```
src/
  sim/                 pure TypeScript, no DOM
    params.ts          every physical/drive/controller parameter (single source of truth)
    model.ts           kinematics, mass matrix, EOM (derivatives), sling tensions, energy
    drive.ts           servo drive: position/velocity loops, force lag, limits, friction, buffers
    controller.ts      tilt PID → carriage setpoint, IMU model, anti-windup, state machine (off/parking/active)
    simulation.ts      fixed-step loop tying model + drive + controller + disturbances; telemetry
    sizing.ts          closed-form statics/sizing formulas (used in UI and tests)
  ui/
    scene.ts           canvas renderer: hall, crane, hook, beam, rail, carriage, slings, bundle, angle arc
    plot.ts            real-time scrolling plot (tilt with tolerance band, carriage vs. ideal position)
    panel.ts           live telemetry + specs
  main.ts              wiring, controls, animation loop
scripts/tune.ts        gain search for the controller on the full nonlinear model
tests/                 vitest suites
docs/                  physics.md, controller.md, assumptions.md, scenario.svg
```

Data flow per animation frame: real elapsed time → N fixed physics steps (controller ticks every 10 ms) → telemetry snapshot → scene,
panel and plot render.

---

## 5. Sign conventions
x to the right, y up, θ counter-clockwise positive (bundle's right end up). δ > 0 means the belts are shifted toward the bundle's
right end, so the bundle CG lies left of the belts and θ > 0. The correction is u > 0 (carriage to the right).

---

## 6. Status / roadmap
- [x] Brief captured, assumptions and sizing math documented
- [x] Physics core + tests (energy drift 1.5e-7 J over 10 s undamped, statics match the closed form)
- [x] Drive + controller + tuning (`npm run tune`; results in docs/controller.md)
- [x] Visualisation (scene, plot, panel), responsive layout (desktop grid, mobile: scene → controls → plot → panels)
- [x] Pages deployment workflow (build + test + deploy). One-time setup: Settings → Pages → Source = "GitHub Actions"

Key results: worst case (δ = 0.5 m, 20.8°) is levelled within ±0.5° in 6.9 s; δ = 0.25 m in 2.8 s. Fast slider moves are limited by
the 0.3 m/s drive speed (see docs/controller.md).

Ideas beyond the brief (not implemented): out-of-plane swing, trolley motion with anti-sway, beam flexibility, an alternative
concept with a *shifting hook point* (moves the pivot instead of a mass, so no extra hook load).
