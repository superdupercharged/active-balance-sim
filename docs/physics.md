# Physics model and counterweight sizing

All quantities are SI. Coordinates: origin at the **hook pin** (pivot), x to the right, y up.
Angles are counter-clockwise positive.

## 1. Geometry

```
                 ● hook pin (pivot, fixed)
                 |  h = 0.60 m  (lug + shackle)
   ●=============+=============●   spreader beam, 2a = 2.0 m, mass m_b
   |        [■] carriage at u   |   counterweight m_c, moves on rail, |u| ≤ 0.85 m
   |  sling                     |  sling, length L = 2.0 m, both equal → parallelogram
   |                            |
 ┌─●────────────────────────────●──────────┐  bundle, 4.0 m, mass M, CG depth d below belt line
 └─────────────────⊕───────────────────────┘
 0 m             2 m (CG)                  4 m
       belts at ξ = 1 + δ  and  3 + δ
```

| Symbol | Meaning | Value |
|---|---|---|
| M | bundle mass | 4000 kg |
| L_B, H_B | bundle length, height | 4.0 m, 0.55 m |
| d | CG of the bundle below the belt contact line (H_B/2) | 0.275 m |
| I_B | bundle pitch inertia about its CG, M(L_B²+H_B²)/12 | 5434 kg m² |
| m_b, I_b | beam mass, inertia about its centre (m_b·2²/12) | 450 kg, 150 kg m² |
| h | hook pin to beam axis | 0.60 m |
| L | sling length (beam axis to belt line) | 2.0 m |
| m_c | counterweight (carriage + ballast), CG on the beam axis (saddle type) | 2500 kg |
| u | carriage position along the beam, from the centre | ±0.85 m usable |
| δ (= e) | sling misplacement along the bundle | ±0.5 m |

The belts sit at 1 + δ and 3 + δ along the bundle, so the bundle CG (at 2 m) lies **e = δ behind the
belt midpoint**, measured along the bundle axis.

## 2. Generalised coordinates

* θ: pitch of the spreader beam about the hook pin. The two equal slings form a parallelogram, so the bundle always stays **parallel to the beam** and the bundle tilt equals θ.
* φ: sling angle from vertical. This is the longitudinal swing of the bundle in the slings.
* u: carriage position on the rail (actuated by the drive force F).

Unit vectors of the beam: **e₁** = (cos θ, sin θ) along it, **n** = (−sin θ, cos θ) normal to it.
Sling direction: **s** = (sin φ, −cos φ).

Positions:

* beam centre: **p_b** = −h **n**
* carriage: **p_c** = −h **n** + u **e₁**
* bundle CG: **p_B** = −h **n** + L **s** − e **e₁** − d **n**

## 3. Energies

With b = h + d (pivot to bundle CG, measured normal to the beam):

T = ½ (m_b h² + I_b + I_B + M(b² + e²) + m_c(h² + u²)) θ̇²
  + ½ M L² φ̇² + ½ m_c u̇² + m_c h θ̇ u̇
  + M L θ̇ φ̇ Γ,  where Γ = b cos(θ−φ) + e sin(θ−φ)

V = g [ −m_b h cos θ + m_c (u sin θ − h cos θ) − M (e sin θ + b cos θ + L cos φ) ]

## 4. Equations of motion (Lagrange)

With Λ = ∂Γ/∂θ = e cos(θ−φ) − b sin(θ−φ), the mass matrix is

```
      | J(u)      M L Γ    m_c h |        J(u) = m_b h² + I_b + I_B + M(b²+e²) + m_c(h²+u²)
 𝐌 =  | M L Γ     M L²     0     |
      | m_c h     0        m_c   |
```

and

```
 𝐌 · [θ̈ φ̈ ü]ᵀ = [ Q_θ − 2 m_c u u̇ θ̇ + M L Λ φ̇² − V_θ ,
                    Q_φ − M L Λ θ̇²             − V_φ ,
                    F   + m_c u θ̇²             − V_u ]
```

V_θ = g [ m_b h sin θ + m_c (u cos θ + h sin θ) + M (b sin θ − e cos θ) ]
V_φ = g M L sin φ
V_u = g m_c sin θ

Q_θ, Q_φ are viscous damping terms (≈2 % of critical, from hook friction and air) plus an optional disturbance
(the "push" button: a vertical force on the bundle end, mapped through its Jacobian). F is the drive force minus
rail friction and end-stop buffer forces. The system is integrated with RK4 at Δt = 0.5 ms.

## 5. Statics: why the bundle tilts

In equilibrium φ = 0 and V_θ = 0:

```
            M·e − m_c·u
 tan θ = ─────────────────          D = m_b h + m_c h + M (h + d) = 5270 kg·m
                 D
```

Without correction (u = 0):

| δ | 1 cm | 5 cm | 10 cm | 25 cm | 50 cm |
|---|---|---|---|---|---|
| tilt θ | 0.43° | 2.2° | 4.3° | 10.7° | **20.8°** |

The sling length L does not appear: with parallel vertical slings, only the vertical offset between the hook pin
and the CGs gives a restoring moment. A small h (a compact hook) makes the tilt *worse*.

The sling loads follow from the bundle's statics. The CG sits at distance 1 − e from the left belt and 1 + e from the right belt, so

```
 T_left = M g (1 + e)/2,   T_right = M g (1 − e)/2      → at δ = 0.5 m: 29.4 kN / 9.8 kN (75 % / 25 %)
```

The balancer does **not** change this split, because it only acts on the beam. The slings must be rated for 75 % of the bundle
weight (3 t WLL each).

## 6. Sizing the counterweight

The bundle is level (θ = 0) when the moments about the hook balance:

```
 m_c · u* = M · e         ⟹      u* = M e / m_c
```

The carriage has to reach u* for the worst case e = 0.5 m inside its usable stroke. The rail is ±1.0 m, the carriage is 0.20 m long
and buffers take 0.05 m, so the carriage CG can travel **u_max = ±0.85 m**:

```
 m_c ≥ M · e_max / u_max = 4000 · 0.5 / 0.85 = 2353 kg
```

**Chosen: m_c = 2500 kg.** Then:

* worst-case steady position u* = 0.80 m, leaving 5 cm of dynamic headroom for overshoot,
* maximum correctable misalignment is u_max·m_c/M = **±0.53 m**,
* realised as a steel saddle box filled with lead (≈0.23 m³, e.g. 0.2 m along the beam × 1.6 m across × 0.7 m high). It is a **U-shaped saddle**: the cheeks run on either side of the beam and join underneath, so the hook lug at the beam centre passes between them, and the CG stays on the beam axis.

Consequences worth knowing:

* **Hook load rises from 4.45 t to 6.95 t.** The crane must be rated for it.
* The mass ratio m_c/M = 0.625 is unavoidable with a 2 m beam. Halving the needed mass would need a 4 m beam (±1.7 m stroke).
* Drive force: at the worst-case start (θ = 20.8°) gravity pulls the carriage along the tilted rail with
  m_c g sin θ = **8.7 kN**. The drive is sized for **12 kN** peak and 0.3 m/s (≈3.6 kW, a rack-and-pinion gear motor), which leaves
  ≈1.3 m/s² for acceleration.

## 7. Dynamics: where the lag comes from

Linearised about level, pitch and sway are two pendulum modes with almost the same natural frequency:

* pitch: ω_θ = √(g D / J) = √(51 700 / 9 710) = 2.31 rad/s (T ≈ 2.7 s)
* sway: ω_φ = √(g/L) = 2.21 rad/s (T ≈ 2.8 s)

They are strongly coupled (M L b ≈ 7000 kg m² off-diagonal), so they exchange energy. The carriage couples in three ways:

1. **Gravity:** its moment m_c g u cos θ is what does the levelling.
2. **Reaction:** accelerating 2.5 t at 0.6 m below the pivot puts a torque m_c h ü on the beam that *opposes* the intended
   correction at first. The u → θ transfer function has zeros at ±j√(g/h) ≈ ±4 rad/s.
3. **Drive limits:** speed (0.3 m/s), acceleration (≈1 m/s²) and force (12 kN), plus a 20 ms motor lag, a 100 Hz controller with sensor
   filtering, rail friction and end stops.

A naive "move the weight to where it should be" controller therefore rings or overshoots. The tuned cascade controller is in
[controller.md](controller.md).
