# Controller design and tuning

## Architecture

```
            ┌──────────── balancer controller, 100 Hz ────────────┐      ┌──────── servo drive, 2 kHz ────────┐
 IMU θ, θ̇ ─►│ noise + 20 ms filter → PID on tilt → clamp ±0.85 m  │─u_ref─►│ P position → speed (±0.3 m/s,     │─F─► carriage
            │ anti-windup (stroke limit / speed saturation)       │      │ ±1 m/s² slew) → PI-like speed loop │
            │ bumpless switch-on                                  │      │ + accel FF + gravity FF m_c g sinθ │
            └─────────────────────────────────────────────────────┘      │ → 20 ms force lag → clamp ±12 kN  │
                                                                         └────────────────────────────────────┘
```

**Why the PID generates a position setpoint.** The levelling condition is m_c·u = M·δ, and δ is unknown. The integral term
is what finds the right position. Proportional and derivative action damp the two pendulum modes. Written out:

    u_ref = Kp·θ + Ki·∫θ dt + Kd·θ̇          (θ in rad, u in m)

θ > 0 means the bundle's left side is heavy, so the carriage must move right (u > 0). All gains are positive.

**Drive.** A real servo drive closes its own position and speed loops. The simulated drive has the real limits: speed, acceleration,
peak force and the torque rise time. Gravity feed-forward is essential, because at a 20° tilt the 2.5 t carriage is pulled along the
rail with 8.7 kN.

**IMU, not inclinometer.** A pure accelerometer on a swinging load measures the apparent vertical, which is wrong by the swing
acceleration. The model assumes a fused IMU (gyro + accelerometer) with small noise and filter lag.

## Tuning

`npm run tune` (scripts/tune.ts) searches Kp, Ki, Kd and the drive's position gain on the **full nonlinear model**, with noise, limits
and lag included. Scenarios:

* **A**: hanging at δ = +0.5 m (20.8°), balancer switched on
* **B**: levelled at δ = 0, slider to +0.5 m, later to −0.3 m (slider rate-limited, as in the UI)
* **C**: a worker pushes the bundle end down with 1.5 kN for 1 s

The cost is the sum of the times until the tilt stays within ±0.5°, plus a small ITAE term, residual oscillation and
end-stop contact. 160 random samples followed by 240 local refinements gave:

| Gain | Value |
|---|---|
| Kp | 0.24 m/rad |
| Ki | 1.53 m/(rad·s) |
| Kd | 1.25 m·s/rad |
| drive position gain | 6.35 1/s |

The result is mostly I + D. "Move at a speed proportional to the tilt" removes the steady-state tilt. "Move in proportion to the tilt
rate" damps the pendulum. A large P term would fight the pendulum's own stiffness and excite the reaction-torque zero.

## Performance (full model)

| Scenario | Peak tilt | Within ±0.5° and stays after | Peak drive force | Peak speed | Final u |
|---|---|---|---|---|---|
| A: switch on at δ = +0.50 m | 20.78° | **6.9 s** (overshoot 0.65°) | 11.7 kN | 0.30 m/s | 0.800 m |
| A: switch on at δ = +0.25 m | 10.74° | **2.8 s** (overshoot 0.41°) | 7.6 kN | 0.17 m/s | 0.400 m |
| B: slider 0 → +0.50 m | 13.7° | 11.7 s | 7.3 kN | 0.30 m/s | 0.800 m |
| B: slider +0.50 → −0.50 m | 18.0° | 12.5 s | 9.0 kN | 0.30 m/s | −0.800 m |
| B: slider 0 → +0.10 m | 3.7° | 7.4 s | 3.7 kN | 0.26 m/s | 0.160 m |
| C: 1.5 kN push, 1 s | 2.6° | 8.3 s | 3.5 kN | 0.30 m/s | 0.320 m |

Steady-state residual: about 0.03° RMS, caused by sensor noise and slight sway. The tests in `tests/physics.test.ts` assert the
worst case, the full slider range and the push rejection.

## Limits you can see in the simulation

* **Speed limit.** When the slider moves δ at 0.25 m/s, the ideal position moves at M/m_c × 0.25 = 0.4 m/s. That is faster than
  the 0.3 m/s drive, so the bundle tilts while the slider moves. This is a physical limit of the chosen drive, not of the controller.
  In real operation δ is fixed once the bundle is slung, and the relevant case is A.
* **Force limit.** The worst-case switch-on uses about 98 % of the 12 kN drive force, mostly to hold the carriage against gravity on the tilted rail.
* **Reaction torque.** Accelerating 2.5 t on the beam first tilts the beam the "wrong" way: the u → θ path has zeros at ±j·4 rad/s.
  This is why the derivative action is in the outer loop and the drive's acceleration is limited.
* **Stroke.** Above |δ| ≈ 0.53 m the counterweight runs out of stroke. The UI shows "beyond stroke" and the anti-windup stops the integrator.

## Possible improvements
* Feed-forward from a load-cell pair in the slings: the tension split measures δ directly before lifting starts.
* A sway estimator (observer) for active damping of the φ mode.
* A faster drive (0.5 m/s) to keep up with fast slider changes.
