# Exercise 5: Fixed-Wing Simulation and Control (Solution)

All numbers below come from simulations of `fw_sim.slx` with the model as saved.
Running `init.m` now simulates the fully autonomous system for 120 s: trim initial conditions, tuned
low-level loops, TECS, and L1 loiter (R = 80 m, counter-clockwise).

## Final values in the model

| Where | Parameter | Value |
|---|---|---|
| `init.m` `ic_u`, Low-level `uE/uA/uR_trim`, High-level `uT_trim` | trims (uT, uE, uA, uR) | 0.395174, 0.023348, 0, 0 |
| High-level `theta_trim`, User Att. `const. theta_d` | θ_trim | 0.034171 rad (1.958°) |
| `init.m` | initial state | u = 13, w = 0.4444 m/s, θ = 1.958° |
| Rate Control | p P-Gain / q P-Gain / r P-Gain | 0.2 / 0.2 / 2 |
| Attitude Control → PI | Roll P / Pitch P (I-gains) | 2 / 3 (0, 0) |
| TECS | all gains | unchanged (defaults) |
| L1 block | MATLAB function | implemented (see 3.3) |
| Switches | Manual → controller, Attitude → High-level, TECS on, Lateral → L1 | |
| Model | Stop time | 120 s |
| `plotting.m` | `plot_path` | 1 |

---

## 2 Model dynamics / open loop

### Task 1: Open-loop response (θ₀ = 5°, V₀ = 14 m/s, all inputs 0)

| t [s] | 0 | 1 | 2 | 5 | 10 | 15 | 20 |
|---|---|---|---|---|---|---|---|
| θ [°] | 5.0 | 1.5 | −6.2 | −21.6 | −20.4 | −18.4 | −18.5 |
| V [m/s] | 14.0 | 11.6 | 10.8 | 14.0 | 16.0 | 15.5 | 15.3 |
| α [°] | 0.0 | 2.3 | 2.8 | 1.2 | 0.7 | 0.8 | 0.9 |

- **Yes, the longitudinal axis is self-stabilizing.** C_mα < 0 gives static stability and C_mq < 0 gives
  pitch damping. The plane doesn't diverge: it settles into a steady **glide** at θ ≈ −18.5°,
  V ≈ 15.4 m/s. Throttle is zero, so it can't hold level flight.
- **The phugoid mode is excited.** The aircraft trades airspeed against altitude (V: 14 → 10.8 → 16.0 → 15.4 m/s)
  with a period of about 20 s, while α stays almost constant (0.7–2.8°). The motion is well damped and dies out within
  about 1–2 cycles. The **short-period** mode (fast α/q motion) is also triggered by the initial
  α mismatch, but it's heavily damped and gone within about 1 s.

### Task 2: Trim for straight, level, steady flight at u = 13 m/s

Yes, a trim exists. With p = q = r = φ = 0 and γ = 0 (so θ = α), three equations have to hold:

- u̇ = 0: −g sin θ + (X_aero + C_T1·δ_T)/m = 0
- ẇ = 0: g cos θ + Z_aero/m = 0
- q̇ = 0: C_m0 + C_mα α + C_mδE δ_E = 0

Solving these with `fsolve` on the model's own force and moment equations gives:

- α = θ = **1.958°**, w = 0.444 m/s, V_A = 13.008 m/s
- δ_E = 0.00945 rad. The mixer scales by δ_max·(14/u)², so **u_E = 0.02335**
- **u_T = 0.3952**, u_A = u_R = 0 (the lateral dynamics are symmetric and thrust produces no torque)

Check: simulating 60 s from this state with these fixed inputs leaves u = 13.0000 m/s, h = 100.000 m,
q ≈ 1e-12. It is an exact equilibrium.

---

## 3.1 Attitude stabilization

### Task 1: Differences from the lecture's cascaded structure

1. **No real rate-tracking loop.** In the lecture, the attitude P-loop produces a rate setpoint and an
   inner loop drives the rate error (p_d − p) to zero. Here the "rate setpoint" from the attitude PI is
   **passed straight through as an actuator command**, and the rate loop only adds a damping term −k·p.
   The rate setpoint itself gets no gain: u = p_d − k_p·p. The result is a parallel PI-D on the
   attitude error, with the derivative acting on the measurement (body rate) instead of the error.
2. **Euler-angle errors are used directly as body-rate commands.** φ̇_d and θ̇_d are fed in as p_d and q_d,
   with no kinematic transformation.
3. **Yaw has no attitude loop.** The rudder only tracks a **turn-coordination feedforward**
   r_d = ψ̇_d = g·tan φ_d / V.
4. **Trim feedforward** is added after the controller saturations, and **gain scheduling** happens in the
   mixer: deflection = u·δ_max·(14/max(u,10))², so the control response stays roughly independent of airspeed
   (the moment scales with V²).

### Task 2: Input/output equations of the attitude controller

Errors: e_φ = φ_d − φ, e_θ = θ_d − θ

- u_A = u_A,trim + sat₋₁¹( k_φ e_φ + k_I,φ ∫e_φ dt − k_p p )
- u_E = u_E,trim + sat₋₁¹( k_θ e_θ + k_I,θ ∫e_θ dt − k_q q )
- u_R = u_R,trim + sat₋₁¹( k_r ( r_d − r ) ),  with r_d = g·tan(φ_d) / sat₅²⁰(V), V = ‖(u,v,w)‖

Mixer: δ_E = u_E δ_max k_asp, δ_A,right = −δ_A,left = u_A δ_max k_asp, δ_R = u_R δ_max k_asp, with k_asp = (14/max(u,10))²

Setpoints from the high-level block in autonomous mode:
θ_d = sat_±15°(θ_trim + Δθ_TECS), u_T = sat₀¹(u_T,trim + Δu_T,TECS), φ_d = sat_±30°(φ_L1)

### Task 3: Rate damping (q damper, attitude gains = 0, starting from θ₀ = 5°, V₀ = 14 m/s)

| k_q | 0 | 0.05 | 0.1 | 0.2 | 0.5 | 1.0 |
|---|---|---|---|---|---|---|
| peak \|q\| [°/s] | 1.26 | 1.10 | 0.98 | 0.80 | 0.52 | 0.34 |
| θ range [°] | 1.0–6.1 | 1.2–6.0 | 1.3–5.9 | 1.5–5.8 | 1.8–5.5 | 2.1–5.3 |

Increasing k_q damps the pitch motion. θ still drifts to wherever the dynamics take it (nothing tracks
the trim attitude yet), as the exercise says. **Chosen: k_q = 0.2, k_p = 0.2.**

### Task 4: Pitch P-gain (k_q = 0.2, starting at trim, θ_d step of +7° from 5 to 7 s)

| k_θ | 0.5 | 1 | 2 | **3** | 5 | 10 |
|---|---|---|---|---|---|---|
| peak (of 7°) | 5.50 | 6.49 | 6.82 | **6.91** | 6.96 | 7.33 (overshoot) |
| t₉₀ [s] | – | 1.44 | 0.67 | **0.44** | 0.23 | – |
| max \|u_E\| | – | 0.14 | 0.26 | **0.38** | 0.62 | 1.0 (saturated) |

**Chosen: k_θ = 3.** It's fast, has no overshoot, and leaves elevator margin.

- **Larger steps (15°):** with k_θ = 3 the elevator already uses 79% of its range (α up to 7°). At k_θ ≥ 5 the
  elevator saturates, which causes overshoot and a dip after the step (−0.85°, then −2.5° at k_θ = 10) and
  pushes α toward stall. Large steps run into the nonlinear limits (actuator saturation,
  α-dependent aerodynamics), so the response is no longer a scaled copy of the small-step one.
- **Smaller steps** behave linearly: the same shape, scaled.
- Because the loop is P-only, a small steady-state error remains (about 0.2° for 7°). The pitch integrator would remove it.

### Task 5: Roll (θ_d constant, φ_d step of +20° from 5 to 7 s)

| k_p \ k_φ | 1 | 1.5 | **2** | 3 |
|---|---|---|---|---|
| 0.1 | 17.3° | 19.0°, t₉₀ 1.6 s | 19.7°, 1.3 s | aileron saturated |
| **0.2** | 16.8° | 18.7°, 1.7 s | **19.5°, t₉₀ 1.4 s, u_A 0.69** | aileron saturated |

**Chosen: k_p = 0.2, k_φ = 2.** Essentially no overshoot, about 70% aileron. k_φ ≥ 3 saturates the aileron.

### Task 6: Turn coordination / yaw damper (same roll steps)

| k_r | 0 | 0.5 | 1 | **2** | 3 | 5 |
|---|---|---|---|---|---|---|
| max \|v\| [m/s] | 1.98 | 0.96 | 0.51 | **0.44** | 0.48 | 0.60 |
| max \|u_R\| | 0 | 0.15 | 0.27 | **0.54** | 0.80 | 1.0 (sat.) |

With k_r = 0 the sideslip reaches about 2 m/s (> 0.5 m/s), so rudder compensation helps. **Chosen: k_r = 2.**
For k_r above about 2 the sideslip **gets worse again**. The reason: r_d is the Euler yaw rate ψ̇_d, but in a
steady banked turn the body yaw rate is r = ψ̇ cos φ cos θ. Forcing r up to ψ̇_d over-yaws the aircraft by
a factor of about 1/cos φ, which creates sideslip of its own. In the rate plots, r follows r_d with a lag and settles
slightly below it (about 14 vs 15.5 °/s at φ = 20°).

---

## 3.2 TECS

TECS splits the problem into total energy E_T = mgh + ½mV² (controlled with throttle, via `Edot_spec`) and
energy distribution E_B = mgh − ½mV² (controlled with pitch, via `Edot_dist`). Test cases: h step 100 → 120 m, and V step
13 → 16 m/s. Each row changes one gain from its default.

| Change | h-step t₉₀ | V dev. during h-step | h dev. during V-step | V error at end | Throttle |
|---|---|---|---|---|---|
| baseline | 13.7 s | 0.40 m/s | 0.58 m | −0.79 m/s | 0.39–0.79 |
| h P 0.5 / 3 | 16.3 / 13.7 s | 0.40 | 1.07 / 0.46 m | −0.79 | – |
| V P 0.3 / 3 | 13.7 s | 0.60 / 0.29 | 0.27 / 1.31 m | −1.63 / −0.32 | 3: saturates |
| Edot_spec P 0.5 / 4 | 19.1 / 11.2 s | 0.32 / 0.83 | 1.04 / 0.44 m | −1.39 / −0.49 | 4: saturates |
| Edot_dist P 0.2 / 1.5 | 20.4 / 10.2 s | 0.79 / 0.32 | 0.28 / 0.80 m | −1.02 / −0.68 | 1.5: saturates |

Trade-offs observed:
- **Higher throttle (total energy) gain:** faster climbs and smaller airspeed error, but the throttle saturates
  and airspeed swings more during transients. Low gain is smooth and economical but slow.
- **Higher pitch (energy distribution) gain:** faster altitude/airspeed redistribution, but more coupling
  (altitude deviates when the speed changes) and more throttle saturation.
- **h / V outer P-gains:** a higher gain holds that variable tighter at the expense of the other. A higher V gain
  reduces the airspeed error but disturbs altitude more.
- **All I-gains are 0**, so a steady-state airspeed error of about 0.8 m/s remains after the speed change, because
  the throttle trim is only valid at 13 m/s. Integrators would remove it at the cost of overshoot and windup.
- Everything relies on well-tuned inner loops: TECS only commands θ_d and Δu_T.

---

## 3.3 L1 lateral-directional guidance

### Task 1: Implementation (the `L1 (Lateral-directional Guidance)` MATLAB Function block)

Everything is done in the horizontal N-E plane:

1. Radial vector from the circle center c to the aircraft, d = ‖p − c‖, unit radial e_r, and unit tangent in
   the loiter direction e_t = dir·[−e_r,E; e_r,N]. Rotating N → E is clockwise seen from above in NED.
2. **Look-ahead point:** where the circle of radius L1 around the aircraft meets the loiter circle.
   These intersect only if |L1 − R| < d < L1 + R. In that case
   a = (d² + R² − L1²)/(2d), h = √(R² − a²), and p_L1 = c + a·e_r + h·e_t (the solution ahead).
   - **If L1 doesn't reach the circle** (aircraft too far out, or deep inside): aim at the
     closest point on the circle, c + R·e_r (Hint 2).
   - If L1 > d + R (L1 chosen too large, the L1 circle encloses the loiter circle): aim a quarter circle ahead, c + R·e_t.
3. η = atan2(v_G × L, v_G · L), using ground velocity and the 2D cross product (> 0 means the point is to the right).
4. **a_cmd = 2·V_G²/L1 · sin η**, then the coordinated turn (Hint 1): **φ_d = atan(a_cmd / g)**, limited to ±30°.
5. **If the look-ahead point is behind the aircraft** (v_G · L < 0): command full bank toward it.
   Without this, the default setup (L1 = 150 ≈ 2R = 160) locked into a **clockwise** orbit
   even though counter-clockwise was requested. In a wrong-way orbit with L1 ≈ 2R, the clamped L1 command
   happens to equal the centripetal acceleration needed, so the aircraft never turns around.

### Task 2: Effects of L1, initial conditions and wind (150 s runs, cross-track error |d − R| for t > 75 s)

| Case | mean / max error | φ in orbit | notes |
|---|---|---|---|
| default, CCW R = 80, L1 = 150 | 1.3 / 4.1 m | −12.2° | correct direction (after the fix) |
| CW R = 80 | 1.0 / 1.9 m | +12.2° | |
| L1 = 120 / 60 / 40 | 0.5 / 0.12 / 0.05 m | −12.3° | tighter as L1 shrinks |
| L1 = 250 (> 2R) | 65 / 71 m | −6.9° | flies a much larger circle |
| far start, R = 120 CW, c = (400, −300) | 1.0 / 4.4 m | +8.1° | on the circle after about 31 s |
| start at circle center, R = 150 | 0.8 / 0.9 m | −6.6° | |
| wind 3 m/s east | 3.2 / 9.9 m | −7 … −18° | |
| wind 6 m/s east (46% of V_A) | 5.8 / 20.7 m | −3 … −24° | bank close to the ±30° limit |
| wind 6 m/s, L1 = 60 | 1.5 / 4.2 m | −3.5 … −26° | |

Observations:
- **Effect of L1:** L1 sets the guidance bandwidth (convergence distance ≈ L1, effective period ∝ L1/V).
  A small L1 gives tight tracking and fast convergence but aggressive bank commands, and in reality it
  oscillates once roll lag, delays and noise matter (this ideal sim stays stable down to L1 = 40). A large L1
  is smooth but sluggish. In steady state, a = V²/R requires sin η = L1/(2R), so **L1 must be < 2R**.
  Otherwise no look-ahead point exists on the circle and the aircraft settles into an orbit offset
  from the path (L1 = 250 gives 65 m). With L1 close to 2R, orbit-direction ambiguity appears (see the fix above).
- **Wind:** because the law uses **ground** velocity and ground speed, the L1 law accounts for wind
  directly and the aircraft still converges. But ground speed varies around the circle (about 7–19 m/s at 6 m/s
  wind), so the required bank varies a lot. Near the downwind side it approaches the ±30° saturation and the
  error grows. A smaller L1 helps here. If the wind speed approaches the airspeed, the circle can no longer be flown.
