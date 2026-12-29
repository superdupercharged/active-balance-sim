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

**Change request 2 (after the first version):** "A 2.5 t weight is not moved that easily." Make the physics realistic:
15. The sim **starts with the bundle on the floor**. A button lifts it **slowly**.
16. While lifting, the bundle tips according to the offset. The counterweight compensates **directly but quasi-statically**, not
    dynamically (unrealistic at 2.5 t).
17. Show the **theoretical power** (and force) needed to move the weight with the required acceleration. The slow lift keeps the
    acceleration small.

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

### Why the lift is the right moment to balance
* Moving 2.5 t along a beam that is already tilted 20° means pushing it uphill: m_c·g·sinθ ≈ 8.7 kN and about 600 W.
* If the weight trims while the load comes off the floor, the beam never tilts by more than about a degree. The drive then needs about
  50 W and < 1 kN, and the floor holds the bundle during the critical tipping phase.
* The free-hanging load is a lightly damped double pendulum (about 2.7 s). A slow, low-gain integral loop does not excite it.

---

## 3. Design decisions

| Decision | Choice | Rationale |
|---|---|---|
| Model fidelity | Multibody: beam + carriage on a moving hook (θ, u), free bundle (x, y, ψ), elastic tension-only slings, floor contact with friction | Needed to start on the floor, take the load, tip about one end and lift off realistically |
| Integrator | RK4, 0.5 ms fixed step, decoupled from rendering | Stable with stiff floor contact, deterministic, the same in tests and browser |
| Actuator | Slow gear motor + rack: accel-limited speed reference, PI speed loop with gravity/friction feed-forward, 50 ms force lag, 10 kN / 0.05 m/s / 0.05 m/s² | Quasi-static by design (owner's change request). Power and force are computed live. |
| Controller | Integral action on position (speed = K·tilt), two gains: fast creep only while the hoist is paused and the load is partly on the floor, slow trim otherwise | No dynamic fighting of the pendulum. The floor stabilises the load during creep. |
| Hoist interlock | Pause at 0.3° of tilt while on the floor (resume at 0.15°), safety pause at 1.0° while hanging | Gives the slow weight time. A realistic crane integration. |
| Sensors | Beam IMU + load pins in both shackles (noise), sling-stretch correction, "on floor" when the pins read < 98 % of the bundle weight | Realistic measurements, no access to the true state |
| Slider semantics | Only while the bundle lies on the floor with slack slings | Re-slinging happens on the floor |
| Balancer off | Carriage parks at the centre | Shows the natural tilt (21° at δ 0.5) |
| Stack | Vite + TypeScript, zero runtime deps, Canvas 2D | Fast, small, fully static (Pages), testable physics core |
| Tests | vitest: statics vs. formula, energy conservation, closed-loop tolerance | Guards the physics when parameters change |
| Deployment | GitHub Actions → `actions/deploy-pages` | Build + test on every push to `main` |

---

## 4. Architecture

```
src/
  sim/                 pure TypeScript, no DOM
    params.ts          every physical/drive/controller parameter (single source of truth)
    model.ts           geometry, multibody EOM (beam/carriage + free bundle, slings, floor contact), energy
    drive.ts           gear-motor drive: speed loop, feed-forwards, force lag, limits, friction, buffers
    controller.ts      quasi-static tilt → carriage speed law, IMU + load-pin model, floor detection
    simulation.ts      fixed-step loop: hoist + interlock + controller + drive + model; power/energy bookkeeping; telemetry
    scenarios.ts       shared lift scenario (tests, tuning)
    sizing.ts          closed-form statics/sizing, drive power cases, move time, hoist power
  ui/
    scene.ts           canvas renderer: hall, trolley + ropes, moving hook, beam, carriage, slack/taut slings, bundle, floor, clearance
    plot.ts            real-time plot: tilt with tolerance band, carriage vs. ideal position, drive power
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
- [x] v1: hanging-load 3-DOF model with a dynamic PID balancer (superseded)
- [x] v2 (change request 2): start on the floor, slow lift by button, multibody model with floor contact and elastic slings,
      quasi-static balancer with hoist interlock, drive force/power/energy live and as a theoretical table
- [x] Tests: sizing, power cases, energy conservation, rest on the floor, full lifts within tolerance and power limits (`npm test`)
- [x] Visualisation (scene, three-pane plot, panels), responsive layout
- [x] Pages deployment (build + test + deploy on every push to `main`)

Key results (2 m/min, balancer on): peak tilt after lift-off 0.63–0.81°, settling to < 0.05°. The drive needs about 50 W and < 0.8 kN.
Correcting a load that already hangs at 21° needs about 635 W and 9 kN, so balancing during the pick-up is the way to go.

Ideas beyond the brief (not implemented): out-of-plane swing, trolley motion with anti-sway, beam flexibility, an alternative
concept with a *shifting hook point* (moves the pivot instead of a mass, so no extra hook load), automatic δ estimation from the
load pins before lift-off (feed-forward to u*).
