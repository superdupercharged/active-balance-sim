# Physics model and sizing

All quantities are SI. x points right, y points up, the floor is at y = 0 and the hook hangs at x = 0. Angles are positive counter-clockwise
(right end up). Parameter values live in `src/sim/params.ts`.

## 1. Statics and counterweight sizing (done before any coding)

With the load hanging freely, the beam, the slings and the bundle can only rotate about the hook pin until the combined CG lies
vertically below it. With the beam's CG h = 0.6 m below the pin, the bundle CG h + d below it (d = sling length + half bundle height),
a misplacement δ of the belts and the counterweight at u:

    tan θ = (M·δ − m_c·u) / D,    D = m_b·h + m_c·h + M·(h + d) = 5270 kg·m

| Quantity | Value |
|---|---|
| Sensitivity without balancer | 0.43° per cm of δ |
| Tilt at δ = 0.25 m / 0.5 m | 10.7° / 20.8° |
| Ideal carriage position | u* = M·δ / m_c |
| Usable stroke | ±(1.0 − 0.2/2 − 0.05) = ±0.85 m |
| Minimum mass | m_c ≥ M·δ_max / u_max = 4000·0.5 / 0.85 = **2353 kg** |
| Chosen | **2500 kg** (corrects up to ±0.53 m) |
| Hook load | 4000 + 450 + 2500 = **6.95 t** |

The level condition M·δ = m_c·u does not depend on h or d. The pendulum geometry only sets how fast and how far the load tilts.

## 2. Multibody model of the lift (`src/sim/model.ts`)

The simulation starts with the bundle **on the floor** and the slings slack. The hoist raises the hook at 1, 2 or 4 m/min, with
0.05 m/s² ramps and an auto-stop at 1.0 m clearance. That makes it a contact problem, so the model is no longer a single pendulum:

| Body | DOF | Notes |
|---|---|---|
| Beam + carriage | θ (pitch about the hook pin), u (carriage on the rail) | Lagrange equations about a pin moving vertically: its acceleration a_H enters as an effective gravity g + a_H |
| Bundle | x_B, y_B, ψ (free rigid body, 3 DOF) | M = 4000 kg, I = M(L² + H²)/12 |
| Slings | massless, **tension-only** spring-dampers | textile, 3 t WLL, 2 % stretch at WLL → k = 736 kN/m per 2 m sling, damping ratio 0.1 |
| Floor | penalty contact at the two bottom corners | k = 2·10⁷ N/m, damping ratio 0.7, Coulomb friction μ = 0.3 (tanh-regularised, v₀ = 4 mm/s) |
| Carriage drive | first-order force lag in the state | see `drive.ts` |

Beam equations (mass matrix with J = m_b h² + I_b + m_c(h² + u²) and off-diagonal coupling m_c·h):

    [ J      m_c h ] [θ̈]   [ τ_slings − (m_b + m_c) gE h sinθ − m_c gE u cosθ − 2 m_c u u̇ θ̇ − c_p θ̇ ]
    [ m_c h  m_c   ] [ü] = [ F_drive − F_friction − m_c gE sinθ + m_c u θ̇² + F_buffer        ]

with gE = g + a_H. The sling forces act at the beam ends (±1 m, h below the pin) and at the belt points on the top of the bundle
(local x = σ·1 m + δ). The bundle feels gravity, the two sling forces, the floor contact forces and light air damping.

The equations are integrated with RK4 at a fixed step of 0.5 ms (11 states, including the drive force). Without damping, total
energy, sling spring energy included, is conserved to better than 0.05 J over 2 s (test `energy conservation`).

### What happens during a lift
1. **Slack**: the hook rises, the belts tighten.
2. **Taking the load**: both bundle ends still rest on the floor while sling tension builds up.
3. **Tipping**: because of δ, the light end leaves the floor first and the bundle pivots about the heavy end. Without a balancer
   it would swing to the full 10.7° / 20.8° when the heavy end lifts off.
4. **Hanging**: the bundle hangs free.

## 3. Drive force and power (`sizing.ts → powerCase`, live values in the panel)

Moving the carriage along a beam tilted by θ takes

    F = m_c·a + m_c·g·sin θ + μ·m_c·g·cos θ + c_v·v
    P_mech = F·v,   P_el = P_mech / η (motoring),  η = 0.75 (gear motor + rack)

Gear motor drive: v_max = 0.05 m/s (3 m/min), a_max = 0.05 m/s², F_max = 10 kN.

| Case | tilt | m·a | m·g·sinθ | friction | F | P_el |
|---|---|---|---|---|---|---|
| Slow lift with interlock (trim at ≤ 0.5°) | 0.5° | 125 N | 214 N | 265 N | 0.60 kN | **40 W** |
| Pick-up creep, heavy end on the floor | 1.5° | 125 N | 642 N | 265 N | 1.03 kN | **69 W** |
| Correcting a load already hanging (δ 0.25) | 10.7° | 125 N | 4.57 kN | 261 N | 4.96 kN | 331 W |
| Correcting a load already hanging (δ 0.5) | 20.8° | 125 N | 8.70 kN | 249 N | 9.08 kN | 605 W |
| "Dynamic" drive 0.3 m/s, 1 m/s², at 20.8° | 20.8° | 2.50 kN | 8.70 kN | 349 N | 11.6 kN | 4.6 kW |

**Key finding.** The dominant term is not inertia, it is **gravity on the tilted rail** (m_c·g·sinθ). When the weight trims
*during* the slow lift, the beam never tilts by more than a degree, so the drive needs about 50 W and under 1 kN. When it has to correct
a load that already hangs 20° skewed, it pushes 2.5 t uphill: about 9 kN and 600 W. A "dynamic" balancer that moves at 0.3 m/s
would need around 4.6 kW. For comparison, the hoist itself lifts 6.95 t at 2 m/min with about 2.3 kW of mechanical power.

Moving the full stroke of 0.8 m takes 17 s on the trapezoidal 0.05 m/s / 0.05 m/s² profile. That is quick enough, because a lift
from the floor to 1 m takes 30 s at 2 m/min.
