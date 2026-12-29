# Project context for Claude

**Read [CONTEXT.md](CONTEXT.md) first.** It holds the full brief, design decisions, architecture and status. This file is the short version.
Keep CONTEXT.md's status section current when you finish work.

## What this is
A browser-based, physically realistic simulation of an **active counterweight balancer** on a crane
spreader beam (2 m) that keeps a 4 m / 4 t copper-tube bundle level when the slings are misplaced by
up to ±0.5 m. It is deployed to GitHub Pages at https://superdupercharged.github.io/active-balance-sim/.

## Owner's requirements (keep these satisfied)
- Slider for sling position δ ∈ [−0.5, +0.5] m around the ideal belt positions 1 m / 3 m on the bundle.
- The scene tilts the bundle physically and shows the tilt angle.
- Balancer on/off toggle. When it is on, a real controller moves the counterweight on a ±1 m rail and keeps the bundle level.
- The counterweight mass is a *constant* derived by proper math (docs/physics.md), not a guess.
- Realistic inertia and lag of the moving mass. The controller must be tuned to handle it.
- Real-time plot of tilt against the tolerance band, the carriage motion and the drive power.
- Start on the floor, lift by button at a slow speed, the counterweight compensates quasi-statically during the lift.
- Specs shown live: carriage position, mass, force, speed and other interesting quantities.
- Responsive and visually polished web UI.
- Anything unspecified gets a reasonable assumption, documented in docs/assumptions.md.

## Tech
- Vite + TypeScript, no runtime dependencies. Canvas 2D for the scene and the plot.
- `src/sim/` is pure TS (no DOM). It is used by the UI, the tests (vitest) and `scripts/tune.ts`.
- Physics: multibody lift model. Beam (θ) and carriage (u) on a hook moving up, the bundle as a free rigid body (x, y, ψ),
  tension-only elastic slings and floor contact with friction. RK4, fixed step of 0.5 ms. Controller at 100 Hz (quasi-static), drive loops at the physics rate.
- The simulation starts with the bundle on the floor. The owner wants slow lifting and quasi-static balancing (not dynamic) and
  the drive power shown.
- Deployment: `.github/workflows/pages.yml` (build + test + deploy-pages) on every push to `main`.

## Conventions
- SI units internally (m, kg, s, N, rad). Convert to degrees and tonnes only in the UI.
- Sign: x to the right, y up, θ counter-clockwise positive (right end up). δ > 0 means the belts are
  shifted toward the bundle's right end, so the CG is left of the belts and the bundle tilts left-down (θ > 0).
  The carriage must move right (u > 0) to correct.
- If you change a parameter in `src/sim/params.ts`, update the numbers in README.md and docs/*.md,
  and re-run `npm run tune` if dynamics change.
- Work is pushed directly to `main` (owner's instruction).
