# Assumptions

These are the choices made where the brief was silent. Each is a parameter in `src/sim/params.ts`.

## Crane and rigging
| Assumption | Value | Why |
|---|---|---|
| Hook pin is a fixed pivot (trolley stationary, hoist ropes stiff) | n/a | Hoist-rope swing is a separate, slower pendulum. The levelling problem is the pitch about the hook. |
| Pivot height above beam axis h | 0.60 m | Top lug + shackle + hook throat of a ~7 t hook block |
| Two equal slings, length L | 2.0 m | Typical vertical sling legs for a 4 m bundle |
| Slings choked around the bundle, no slip, massless, inextensible | n/a | Prevents the bundle from sliding in the belts at 20° tilt |
| Damping of pitch and sway | 2 % critical | Hook pin friction and air drag on a heavy load are small |

## Load
| Assumption | Value | Why |
|---|---|---|
| Bundle mass / length | 4000 kg / 4.0 m | Given |
| Bundle cross-section | ≈0.8 m wide × 0.55 m high | 4 t of copper ≈ 0.45 m³ of metal; hollow tubes at ~25 % fill |
| Bundle is a homogeneous rigid body | CG at 2.0 m, depth 0.275 m below the belt line | Uniform tubes |
| Slider repositions the bundle in the belts at most 0.25 m/s | n/a | You cannot teleport 4 t. The slider is a "what if the belts were here" input. |

## Balancer
| Assumption | Value | Why |
|---|---|---|
| Spreader beam mass | 450 kg (incl. rail, drive, electronics) | HEB-200-class beam, 2 m |
| Rail length / carriage length / buffers | ±1.0 m / 0.20 m / 0.05 m | Usable CG stroke ±0.85 m |
| Counterweight | 2500 kg, U-shaped lead-filled saddle (0.2 × 1.6 × 0.7 m), CG on the beam axis | Sizing in physics.md §6. The U-shape lets the centre hook lug pass between the cheeks. |
| Drive | rack and pinion, 12 kN peak, 0.3 m/s, 1.0 m/s², 20 ms torque lag | ≈4 kW gear motor class |
| Rail friction | Coulomb μ = 0.01 plus viscous 400 N·s/m | Hardened wheels on a steel rail |
| End stops | elastomer buffers, 2 MN/m, damped | Hit only in fault cases |
| Sling rating | 3 t WLL each (worst-case share is 75 % of 4 t) | The UI colours the slings by utilisation |
| Tilt sensor | IMU (gyro + accelerometer fusion) at 100 Hz, noise σ = 0.01°, 20 ms filter | A bare accelerometer would read swing accelerations as tilt |
| Controller rate | 100 Hz; servo inner loops at the physics rate | Typical PLC / drive split |
| Level tolerance | ±0.5° | Handling tolerance for bundles going into racks |
| "Balancer off" | carriage drives to centre and stays there | Fail-safe parking position |

## Not modelled
* Elasticity of beam and belts (the first bending mode is far above the pendulum modes).
* Hoist rope swing, i.e. the crane trolley moving.
* Lateral (out-of-plane) swing and bundle roll.
