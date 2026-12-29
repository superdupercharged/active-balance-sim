# Assumptions

Everything the brief did not specify, with the value used (`src/sim/params.ts`) and the reasoning.

## Geometry and masses
| Item | Value | Why |
|---|---|---|
| Bundle | 4000 kg, 4.0 m × 0.55 m, homogeneous (CG in the middle) | brief, plus a typical bundle height |
| Spreader beam | 2.0 m, 450 kg, hook pin 0.6 m above the beam axis | a welded box beam for about 7 t SWL |
| Slings | 2 m long, vertical when δ = 0, textile round slings, 3 t WLL | a 3 t WLL covers the worst case of 2.5 t per sling |
| Sling stiffness | 2 % elongation at WLL → 736 kN/m | typical polyester round sling |
| Counterweight | 2500 kg (sized in physics.md), carriage 0.2 m long | 0.32 m³ of steel (stacked plates hanging below the rail); the 0.2 m is the carriage's footprint on the rail |
| Rail | ±1.0 m, rubber buffers 0.05 m, usable ±0.85 m | brief: weight travels on the 2 m structure |

## Lift
| Item | Value | Why |
|---|---|---|
| Start | bundle resting on the floor, slings 15 cm slack | brief (latest change) |
| Hoist speed | 1 / 2 / 4 m/min selectable, 2 m/min default, 0.05 m/s² ramps | slow "creep" speeds of a two-speed or VFD hoist |
| Lift height | auto-stop at 1.0 m clearance | enough to show the hanging phase |
| Floor | concrete, μ = 0.3 against the bundle; stiff penalty contact | steel/copper on concrete, dusty |
| Tilt interlock | the balancer may pause the hoist (see controller.md) | a common crane integration (enable signal to the hoist) |

## Drive
| Item | Value | Why |
|---|---|---|
| Type | gear motor + rack and pinion, η = 0.75 | robust, self-holding with a brake |
| v_max / a_max / F_max | 0.05 m/s / 0.05 m/s² / 10 kN | deliberately slow: quasi-static operation; 10 kN still covers the 20.8° worst case |
| Force lag | 50 ms | inverter + gearbox |
| Rail friction | Coulomb 1 % of weight plus viscous 400 N·s/m | linear guide with rollers |

## Sensors and control
| Item | Value | Why |
|---|---|---|
| IMU | beam tilt, 0.01° noise, 100 Hz | industrial MEMS inclinometer |
| Load pins | in both sling shackles, 0.5 % noise | used to correct sling stretch and to detect "load still on the floor" |
| Nominal bundle weight | known (4 t) | bundles are standardised; the controller uses 98 % of it as the "fully lifted" threshold |
| Level tolerance | ±0.5° | rough handling tolerance |

## Not modelled
Out-of-plane swing, trolley and bridge travel, beam bending, slip of the belts on the bundle, sling mass, wind.
