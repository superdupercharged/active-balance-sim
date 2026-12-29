# Controller: quasi-static levelling during the lift

A 2.5 t mass on a 2 m beam is not flicked back and forth. The balancer is designed to be **quasi-static**: the weight creeps toward
its ideal position while the hoist lifts slowly. It never tries to fight the pendulum dynamically.

## Measurements (`controller.ts`, 100 Hz)
* **Beam IMU tilt** θ_beam, with 0.01° noise.
* **Load pins** in both sling shackles, T_L and T_R, with 0.5 % noise.
* The bundle tilt estimate corrects the beam tilt for the elastic stretch of the slings:
  ψ̂ = θ_beam + (T_L − T_R) / (k_s · 2 m), applied only when both slings carry at least 500 N.
* **Load on the floor?** When T_L + T_R < 98 % of the nominal bundle weight, part of the load still rests on the floor.

## Control law
Integral action on the carriage position: carriage speed = K · filtered tilt, with a 0.03° deadband. The speed command stops at the
stroke limits.

| Mode | When | Gain | Filter |
|---|---|---|---|
| Creep (fast) | Hoist paused by the interlock **and** load partly on the floor **and** tilt > 0.3° | K_fast = 4 m/s per rad | τ = 0.3 s |
| Trim (slow) | Otherwise | K = 0.3 m/s per rad | τ = 1 s |

The drive turns the speed command into force (`drive.ts`). It uses an acceleration-limited speed reference and a PI speed loop
(kV = 10, kI = 25) with acceleration, gravity and friction feed-forward and conditional-integration anti-windup. Force lags by τ = 50 ms
and saturates at 10 kN, with v_max = 0.05 m/s and a_max = 0.05 m/s².

### Why two modes
* While the bundle still has one end on the floor, the floor holds it, so there is no pendulum to excite. The weight can creep at
  full speed until the tilt is gone.
* Once the bundle hangs free, it is a lightly damped double pendulum (periods about 2.7 s). A simple Routh estimate for the loop
  "integral on u → tilt" puts the stability limit at K ≈ 0.2 without damping. Sling and air damping make K = 0.3 stable with margin.
  Higher gains cause a ±2° limit cycle (tested).

## Hoist tilt interlock (`simulation.ts`)
The hoist control is part of the system:
* **Load partly on the floor:** pause the hoist above 0.3° of bundle tilt and resume below 0.15°. While it is paused, the counterweight
  creeps toward u* with the heavy end still resting on the floor.
* **Load hanging:** safety pause at 1.0° and resume at 0.5°.
* The interlock can be switched off in the UI to show what happens without it: the bundle tips by several degrees before it lifts off.

## Results (full nonlinear model, sensor noise, `npm run tune` / tests)

| δ | Hoist | Peak tilt after lift-off | Residual after 30 s | Lift duration | Peak P_el | Peak F | Energy |
|---|---|---|---|---|---|---|---|
| +0.50 m | 1 m/min | 0.62° | 0.03° | 120 s | 22 W | 0.59 kN | 0.30 kJ |
| +0.50 m | 2 m/min | 0.63° | 0.04° | 71 s | 46 W | 0.71 kN | 0.42 kJ |
| +0.25 m | 2 m/min | 0.73° | 0.04° | 57 s | 50 W | 0.75 kN | 0.26 kJ |
| +0.10 m | 2 m/min | 0.81° | 0.05° | 51 s | 50 W | 0.75 kN | 0.11 kJ |
| −0.40 m | 2 m/min | 0.67° | 0.04° | 66 s | 49 W | 0.73 kN | 0.37 kJ |
| +0.50 m | 4 m/min | 1.55° | 0.10° | 47 s | 69 W | 1.05 kN | 0.81 kJ |

For comparison: with the balancer **off** the bundle hangs at 21.3° (δ 0.5; the rigid estimate is 20.8°, the extra comes from sling
stretch). Switching the balancer on only then levels the load in 29.7 s, but it takes **635 W peak and 9.0 kN**. That is more than
ten times the power of levelling during the pick-up.

The short excursion of about 0.6–0.8° right at lift-off is physical. While the heavy end leaves the floor, the load moves onto the
slings within a fraction of a second. A 2.5 t mass cannot (and should not) follow that. The swing then decays below 0.5° within a few
seconds.
