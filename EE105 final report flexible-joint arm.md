# Position Control of a Flexible-Joint Robotic Arm

**EE 105 Feedback Control Systems, Fall 2026 · Final Project Report**

**Group:** Matt Bass, Emilio L. Aleman

**Submitted:** December 16, 2026

We model a flexible-joint robotic arm as a 5th-order plant and compare three controllers. A lead-lag compensator, designed by hand with the root locus, is the only one that meets all specifications: 0.229 s settling time, 6.2% overshoot, zero step error, Kv = 62 s⁻¹, PM = 64° and GM = 31 dB. Simulations with actuator saturation, a payload change, a load-torque step and encoder noise show where it needs care in hardware.

## 1. Introduction and significance

Robot arms are lighter and faster when their joints are allowed to flex. Harmonic drives, belts and long shafts all add compliance between the motor and the link. That compliance creates a lightly damped resonance. A controller tuned as if the joint were rigid can excite it, which makes the tip ring or even go unstable. Positioning a flexible link quickly, without overshoot and against load disturbances, is a standard problem in industrial robots, pick-and-place machines and space manipulators.

Our system is a single link moving in a horizontal plane. A maxon RE 35 DC motor with a small flywheel drives it through a 91:1 planetary gearbox and a flexible joint, and an encoder on the link measures its angle.

| Role | Signal |
| --- | --- |
| Reference r(t) | desired link angle (rad) |
| Controlled output y(t) | link angle θL (rad) |
| Manipulated input u(t) | armature voltage Va (V) |
| Disturbances | load torque TL on the link (N·m), encoder noise n (rad) |

Feedback is needed for three reasons. The plant contains an integrator, so open-loop voltage commands drift. Load torques move the link. And the motor alone cannot sense where the link actually is once the joint flexes. This is the open-loop vs. closed-loop argument from Lecture 1: an open-loop command cannot correct an error it cannot see, while feedback measures the output and drives e = r − y toward zero despite disturbances [1, L1]. The signal roles above follow the input/output/disturbance naming used there [1, L1].

## 2. Mathematical modeling

**Assumptions.** Linear viscous friction on both shafts, a linear torsional spring, a rigid and backlash-free gearbox, no gravity (horizontal plane), and constant parameters. These keep the plant in the class used throughout the course: SISO, linear, time-invariant, causal and lumped, described by constant-coefficient ODEs, so transfer functions and state space apply [1, L1–L2]. Nonlinear effects (voltage saturation, friction) are left out of the design model and checked in simulation instead, following the course approach of designing a linear controller around an operating point [1, L2]. The motor angle θm is measured on the motor shaft, so the gearbox output angle is θm/N. The gearbox multiplies torque by N and divides speed by N.

**Parameters**

| Symbol | Meaning | Value | Units |
| --- | --- | --- | --- |
| Jm | motor-shaft inertia: rotor 79 g·cm² + gearhead 15 g·cm² + flywheel 499 g·cm² | 5.93×10⁻⁵ | kg·m² |
| Bm | motor viscous friction (from no-load current) | 4.6×10⁻⁶ | N·m·s/rad |
| Kt, Ke | torque / back-EMF constant | 0.0292 | N·m/A, V·s/rad |
| Ra | armature (terminal) resistance | 0.577 | Ω |
| La | armature (terminal) inductance | 1.91×10⁻⁴ | H |
| N | gear ratio | 91 | – |
| Ks | joint stiffness | 120 | N·m/rad |
| JL | link inertia | 0.0008 | kg·m² |
| BL | link viscous friction | 0.0006 | N·m·s/rad |
| Vmax | driver supply limit (24 V winding) | 24 | V |

The motor values come from the maxon RE 35 datasheet (90 W, graphite brushes, 24 V winding, order no. 323890) [3], and the gearhead values from the maxon GP 42 C 91:1 planetary gearhead (order no. 203125) [4]. The datasheet gives no viscous friction, so Bm is estimated from the no-load current: Bm = Kt·I0/ω0 = 0.0292 × 0.128 A / 811.6 rad/s. A steel flywheel on the motor shaft (60 mm diameter, 5 mm thick, 111 g, J = ½mr² = 4.99×10⁻⁵ kg·m²) adds inertia. Without it, the rotor and gearhead alone (9.4×10⁻⁶ kg·m²) put the motor pole near −165 rad/s, next to the joint resonance, and a proportional loop is stable only up to K ≈ 56 V/rad. With the flywheel the motor pole sits at −25 rad/s, well below the resonance. The reasoning is the first-order time constant τ = 1/a from Lecture 2 [1, L2]: with the electrical pole much faster, the motor shaft behaves like a first-order system with mechanical time constant τm ≈ Jm·Ra/(Kt·Ke) (the standard DC motor model, [2, Ch. 2]). Without the flywheel τm ≈ 6.4 ms (pole near −157 rad/s); with it τm ≈ 40 ms (pole near −25 rad/s). The spring and gear reflection, which divides joint stiffness by N² on the motor side [2, Ch. 2], account for the small difference from the exact poles. The link values are estimates.

**Governing equations.** Newton's second law on each inertia, written the same way as the mass-spring-damper of Lectures 2 and 3 (inertia + damping + spring = applied torque) [1, L2–L3], and Kirchhoff's voltage law on the armature. The flexible-joint form follows Spong [5]:

$$
J_m\ddot\theta_m + B_m\dot\theta_m + \frac{K_s}{N}\left(\frac{\theta_m}{N}-\theta_L\right) = K_t\, i
$$

$$
J_L\ddot\theta_L + B_L\dot\theta_L + K_s\left(\theta_L-\frac{\theta_m}{N}\right) = T_L
$$

$$
L_a\frac{di}{dt} + R_a i + K_e\dot\theta_m = V_a
$$

**State space.** With x = \[θm, ωm, θL, ωL, i\]ᵀ, u = Va and y = θL:

$$
A = \begin{bmatrix} 0 & 1 & 0 & 0 & 0 \\ -\frac{K_s}{N^2J_m} & -\frac{B_m}{J_m} & \frac{K_s}{NJ_m} & 0 & \frac{K_t}{J_m} \\ 0 & 0 & 0 & 1 & 0 \\ \frac{K_s}{NJ_L} & 0 & -\frac{K_s}{J_L} & -\frac{B_L}{J_L} & 0 \\ 0 & -\frac{K_e}{L_a} & 0 & 0 & -\frac{R_a}{L_a}\end{bmatrix},\quad B = \begin{bmatrix}0\\0\\0\\0\\ 1/L_a\end{bmatrix},\quad B_d = \begin{bmatrix}0\\0\\0\\ 1/J_L\\0\end{bmatrix},\quad C = \begin{bmatrix}0&0&1&0&0\end{bmatrix}
$$

There are five energy-storage states (motor inertia: angle and speed; link inertia: angle and speed; armature inductance: current), so the plant is 5th order with no artificial poles. This uses the course rule that state variables are the energy-storing variables, and their number n is fixed by the physics [1, L3].

**Transfer function.** Taking the Laplace transform with zero initial conditions, as in Lecture 3 [1, L3], and eliminating Θm(s) and I(s) (done symbolically in SymPy) gives

$$
G(s) = \frac{\Theta_L(s)}{V_a(s)} = \frac{4.247\times10^{9}}{s\,(s^4 + 3021.8\,s^3 + 2.280\times10^{5}\,s^2 + 4.539\times10^{8}\,s + 1.132\times10^{10})}
$$

In factored form, the poles are at 0, −25.15, −0.395 ± j387.6 and −2996 rad/s. G(s) = C(sI−A)⁻¹B, computed numerically, matches the Laplace result to within 10⁻⁴, and eig(A) equals the poles of G(s). That is expected, because both come from det(sI − A) = 0 [1, L3–L4]; we checked it with eig and pole as in the course example EE105L4.m [1, L4]. The load-torque path Gd(s) = ΘL/TL comes from the same derivation.

**Block diagram.** Unity feedback from the link encoder. The controller C(s) acts on e = r − (θL + n), its output is clipped to ±Vmax, and the load torque enters through Gd(s). Figure 1 shows the loop. The driver and encoder are modeled as constant gains, using the Lecture 1 rule of thumb that a component about ten times faster than the system can be treated as a constant gain. Their limits are kept, as Lecture 1 warns: the driver saturates and the encoder adds noise [1, L1]. Both are tested in Section 6.

![Figure 1: Closed-loop block diagram](figures/fig01_block_diagram.png)

## 3. System analysis

**Poles and zeros.** G(s) has no finite zeros. The link encoder sits on the far side of the spring from the motor (non-collocated), so the numerator is a constant.

| Pole | ωn (rad/s) | ζ | τ (s) | Origin |
| --- | --- | --- | --- | --- |
| 0 | 0 | – | ∞ | rigid-body position (integrator) |
| −25.15 | 25.15 | 1 | 0.040 | motor electromechanical pole |
| −0.395 ± j387.6 | 387.6 | 0.0010 | 2.53 | joint resonance |
| −2996 | 2996 | 1 | 0.0003 | armature electrical pole |

**Stability and transient response.** The pole at the origin makes the plant marginally stable and type 1: an eigenvalue at zero neither decays nor grows, while the others have negative real parts and decay [1, L4]. A constant voltage gives a constant link speed of 0.375 (rad/s)/V, so the angle ramps without bound. The resonant pair has ζ ≈ 0.001, so anything that excites 388 rad/s (62 Hz) rings for seconds. Figure 2 shows the poles and Figure 3 the open-loop response.

![Figure 2: Plant pole map, full view and zoom on the integrator, motor pole and resonance](figures/fig02_pole_map.png)

![Figure 3: Open-loop response to a 1 V step: the link angle ramps and the speed rings at the resonance](figures/fig03_open_loop_step.png)

**Routh-Hurwitz.** With C(s) = K, the characteristic equation is D(s) + 4.247×10⁹ K = 0. The first column of the Routh array [1, L18–L19; 2, Ch. 6] is

| Row | First-column entry |
| --- | --- |
| s⁵ | 1 |
| s⁴ | 3022 |
| s³ | 7.775×10⁴ |
| s² | 5.462×10⁴K + 1.398×10⁷ |
| s¹ | (−7.676×10¹⁰K² + 2.685×10¹⁴K + 1.582×10¹⁷) / (5.462×10⁴K + 1.398×10⁷) |
| s⁰ | 4.247×10⁹K |

All entries are positive for 0 < K < 4012 V/rad. At K = 4012 the loop oscillates at 270 rad/s.

**Root locus.** Using the root-locus rules [1, L16–L18; 2, Ch. 8], two branches leave s = 0 and s = −25.15, meet at about −12.6 and break away vertically. The other branches stay near the resonance and the electrical pole until K becomes very large. Because the dominant pair can never move left of about −12.6, P control cannot settle faster than about 4/12.6 ≈ 0.32 s, using ts ≈ 4/(ζωn) = 4/σ [1, L23; 2, Ch. 4].

![Figure 4: Root locus of the proportional loop, with the ζ = 0.69 line](figures/fig04_root_locus.png)

**Bode plot and margins.** Reading gain and phase margins from the Bode plot of the loop gain L(jω) [1, L16–L17, L25; 2, Ch. 10], the phase crosses −180° at 270 rad/s, where |G| = −72.1 dB. That gives the same gain limit as Routh (K = 4012). The resonance shows as a peak of about 1/(2ζ) ≈ 54 dB, with a 180° phase drop across it.

![Figure 5: Plant Bode plot, G(jω)](figures/fig05_bode.png)

**Steady-state error.** The plant is type 1, so by the system-type and static-error-constant results [1, L19; 2, Ch. 7], with unity feedback every stabilizing controller gives zero step error. The ramp error is 1/Kv, with Kv = C(0) · 0.375 s⁻¹. Under a load torque, the steady deflection also depends only on C(0), because the torque enters after the controller (the disturbance transfer function of [1, L18]).

## 4. Design specifications

Our proposal [6] set tentative specs: ts ≤ 1.0 s, OS ≤ 10%, zero steady-state error, and PM ≥ 45°. With the final model, P control already settles in 0.33 s, so we tightened settling time and added a ramp-error spec. We also added a gain margin, because the payload can change.

| # | Specification | Value | Reason |
| --- | --- | --- | --- |
| 1 | 2% settling time (unit step) | ts ≤ 0.25 s | fast point-to-point moves |
| 2 | Percent overshoot | OS ≤ 10% | link must not swing past the target |
| 3 | Steady-state error | 0 for a step; Kv ≥ 50 s⁻¹ (ramp error ≤ 2%) | accuracy, and stiffness against load |
| 4 | Stability margins | PM ≥ 45°, GM ≥ 10 dB | robustness to model error |

We design for 5% overshoot, which leaves room for the neglected poles. We use the 2% settling-time definition of Lecture 8 [1, L8]. The second-order overshoot formula Mp = 100·e^(−πζ/√(1−ζ²)) [1, L23; 2, Ch. 4] gives ζ = 0.69:

$$
\zeta = \frac{-\ln(0.05)}{\sqrt{\pi^2 + \ln^2(0.05)}} = 0.690
$$

## 5. Controller design

### 5.1 Baseline: proportional control

We use the root-locus angle and magnitude conditions [1, L16, L23; 2, Ch. 8], the same two conditions as the lead design: the angle condition decides whether a desired pole is on the locus, and the magnitude condition gives the gain [1, L23]. The angle condition, ∠G(s₀) = −180°, solved along the ζ = 0.69 line, puts the dominant poles at −12.55 ± j13.16. The magnitude condition, K = 1/|G(s₀)|, then gives K = 35.0 V/rad. That predicts ts = 4/12.55 = 0.319 s, and simulation gives 0.329 s with OS = 5.2%. The margins are large (PM = 64.5°, GM = 41.2 dB), but ts fails, and so does Kv = 35.0 × 0.375 = 13.1 s⁻¹. A higher K only raises the overshoot, because the locus is vertical at −12.6.

### 5.2 Lead compensator (root-locus design)

We follow the root-locus design method of Lecture 23 (desired poles from ts and ζ, then angle and magnitude conditions) [1, L23], applied to a lead compensator, which supplies positive angle at the desired poles [1, L25; 2, Ch. 9]. C(s) = Kc(s + zc)/(s + pc).

1. **Target poles.** We aim for ts = 0.20 s, which leaves margin under the spec: σ = 4/0.2 = 20 and ωd = σ tan(cos⁻¹ 0.69) = 20.97, so sd = −20 + j20.97.
2. **Zero.** zc = 25.15 cancels the motor pole that holds the P locus back. Lecture 15 warns that a pole-zero cancellation hides a mode from the input-output model [1, L15]; here the hidden mode is the stable −25.15 motor pole, so it decays, and it is only approximately cancelled in practice.
3. **Angle condition.** At sd, the plant contributes ∠G = −209.93° and the zero adds +76.20°. For the total to be −180°, the pole must contribute θp = 46.27°, so pc = σ + ωd/tan θp = 40.06.
4. **Magnitude condition.** Kc = 1 / |(sd + zc)/(sd + pc) · G(sd)| = 88.53.

$$
C_{lead}(s) = 88.53\,\frac{s + 25.15}{s + 40.06}
$$

Verification: ts = 0.214 s, OS = 5.5%, PM = 64.4° at 18.9 rad/s, and GM = 30.7 dB. But Kv = 20.8 s⁻¹, which fails spec 3: C(0) = 55.6 is still too low. Figures 6 and 7 compare it with P.

![Figure 6: Unit step and loop gain, P vs. lead](figures/fig06_p_vs_lead.png)

![Figure 7: Root locus with the lead compensator; the closed-loop poles land on the target s_d](figures/fig07_lead_root_locus.png)

### 5.3 Lead-lag compensator

We add a lag section (s + zℓ)/(s + pℓ) with zℓ/pℓ = β, following the lag design steps of Lecture 25 (required Kv sets β, then place the corners well below crossover) [1, L25; 2, Ch. 9]. It multiplies C(0), and so Kv, by β.

1. β ≥ 50/20.8 = 2.40, so we choose β = 3.
2. We put the zero far below crossover, at zℓ = ωgc/100 = 0.19 rad/s. Lecture 25's corner-placement table shows the trade-off: one tenth of crossover costs about 5° of phase, one hundredth about 0.5°, at the price of a slower mode [1, L25]. We chose one hundredth because PM matters more here than the slow tail. The resulting dipole near the origin leaves a small slow tail that stays inside the 2% band, and it costs less than 1° of phase margin.
3. pℓ = 0.19/3 = 0.0633 rad/s.

$$
C_{LL}(s) = 88.53\,\frac{s + 25.15}{s + 40.06}\cdot\frac{s + 0.19}{s + 0.0633}
$$

Result: ts = 0.229 s, OS = 6.2%, Kv = 62.5 s⁻¹, PM = 64.0°, GM = 30.7 dB. The usual lag trade-off applies: the ramp error reaches its final value 1/Kv only after about 10 s (Figure 8).

![Figure 8: Unit-ramp tracking error, lead vs. lead-lag](figures/fig08_ramp_error.png)

## 6. Simulation results and comparison

All simulations are in the project notebook [8], in Python with python-control [7] (`control.matlab`, the same commands as MATLAB used in the class examples [1, L4]: `ss`, `tf`, `feedback`, `step`, `lsim`, `rlocus`, `bode`, `margin`), NumPy, SciPy and SymPy. The linear tests (step, ramp, payload, load torque and encoder noise) use `step` and `lsim` on the closed loop. Saturation is nonlinear, so that test uses `solve_ivp`, Python's equivalent of `ode45`, with a dX/dt function for the plant and controller states.

### 6.1 Baseline vs. compensated (nominal model, 1 rad step)

| Controller | ts (s) | OS (%) | Step ess | Kv (s⁻¹) | PM | GM (dB) | Peak voltage (V) | Meets all specs |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| P (K = 35.0) | 0.329 | 5.2 | 0 | 13.1 | 64.5° | 41.2 | 35 | no (ts, Kv) |
| Lead | 0.214 | 5.5 | 0 | 20.8 | 64.4° | 30.7 | 89 | no (Kv) |
| Lead-lag | 0.229 | 6.2 | 0 | 62.5 | 64.0° | 30.7 | 89 | yes |
| Spec | ≤ 0.25 | ≤ 10 | 0 | ≥ 50 | ≥ 45° | ≥ 10 | – |  |

The lead cuts settling time by 35% compared with P at the same overshoot. The lag then raises Kv by 3× at almost no cost to the transient. Figure 9 shows the step responses and the motor voltage.

![Figure 9: Unit step response and control effort for all three controllers](figures/fig09_step_and_effort.png)

### 6.2 Nonideal condition 1: actuator saturation (±24 V)

| Controller | 0.05 rad step: ts / OS | 1 rad step: ts / OS |
| --- | --- | --- |
| P | 0.329 s / 5.2% | 0.345 s / 4.7% |
| Lead | 0.213 s / 5.5% | 0.183 s / 1.4% |
| Lead-lag | 0.229 s / 6.2% | 0.265 s / 2.5% |

Small moves keep their linear performance: the peak demand for a 0.05 rad step is 89 × 0.05 = 4.4 V, below the limit. A 1 rad step asks for up to 89 V, so the voltage clips at 24 V at the start of the move. At 24 V the link can still reach 9.0 rad/s, so every controller settles in under 0.35 s. Clipping lowers the lead's overshoot. The lag section integrates the error while the voltage is clipped, which stretches the lead-lag's settling time to 0.265 s, just over the spec (Figure 10).

![Figure 10: Small (0.05 rad) and large (1 rad) steps with ±24 V saturation](figures/fig10_saturation.png)

### 6.3 Nonideal condition 2: payload change

A heavier payload raises JL and lowers the resonance (ωres ≈ √(Ks/JL)). The controllers are unchanged.

| JL | ωres (rad/s) | P: ts / OS / GM | Lead: ts / OS / GM | Lead-lag: ts / OS / GM |
| --- | --- | --- | --- | --- |
| 1× | 388 | 0.329 s / 5.2% / 41.2 dB | 0.214 s / 5.5% / 30.7 dB | 0.229 s / 6.2% / 30.7 dB |
| 2× | 274 | 0.328 s / 5.4% / 28.1 dB | 0.212 s / 5.9% / 8.1 dB | 0.234 s / 6.5% / 8.2 dB |
| 4× | 194 | 0.332 s / 5.8% / 9.6 dB | unstable | unstable |

The lead's high-frequency gain (89 V/rad) puts loop gain above 0 dB at the resonance. As the resonance moves down toward crossover, the lead loses margin quickly: at 2× the gain margin is already 8 dB, below the 10 dB spec. P stays stable at 4× (Figure 11).

![Figure 11: Step response with 1×, 2× and 4× link inertia, controllers unchanged](figures/fig11_payload.png)

### 6.4 Nonideal condition 3: load-torque step (1 N·m)

| Controller | C(0) | Peak deflection | Steady deflection (final-value theorem) |
| --- | --- | --- | --- |
| P | 35.0 | 0.95° | 0.356° |
| Lead | 55.6 | 0.95° | 0.224° |
| Lead-lag | 166.7 | 0.95° | 0.075° |

The steady deflection is TL·sGd / (C(0)·sG), so it scales with 1/C(0), and the lead-lag is 5× stiffer than P. The peak is the same for all three: the torque twists the spring directly, giving a peak near 2TL/Ks = 0.95°. The resulting 388 rad/s ringing decays with τ ≈ 2.5 s, because none of the controllers has bandwidth near the resonance (Figure 12).

![Figure 12: 1 N·m load-torque step: resonance ringing (left) and decay to the final value (right)](figures/fig12_load_torque.png)

### 6.5 Nonideal condition 4: encoder noise (σ = 0.002 rad, 1 kHz)

| Controller | Output noise (std) | Motor voltage noise (std) |
| --- | --- | --- |
| P | 1.0×10⁻⁴ rad | 0.07 V |
| Lead | 1.9×10⁻⁴ rad | 0.17 V |
| Lead-lag | 1.9×10⁻⁴ rad | 0.17 V |

Noise barely reaches the link angle. It does reach the motor voltage, and it is about 2.5× larger with the lead because of its high-frequency gain (Figure 13). Both levels are small next to the 24 V supply.

![Figure 13: 0.05 rad step with encoder noise: link angle and motor voltage](figures/fig13_noise.png)

## 7. Practical considerations and limitations

- **Implementation.** Run the compensator digitally at 1 kHz or faster. The fastest controller pole is 40 rad/s, and the resonance is 388 rad/s (62 Hz), so 1 kHz is more than 15 samples per resonance period. Discretize C(s) with Tustin's method [2, Ch. 13]. An analog alternative is the op-amp RC lead and lag networks of Lecture 26 [1, L26].
- **Hardware.** A link encoder of at least 1000 lines (quadrature, about 0.0015 rad per count). A 24 V H-bridge driver with current limiting is essential: the 0.577 Ω armature would draw about 42 A at stall, while the RE 35 is rated for 3.8 A continuous. The flywheel must be balanced and guarded.
- **Saturation and wind-up.** Large moves clip at 24 V, and the lag integrates during clipping. This is the windup mechanism from Lectures 19 and 21 [1, L19, L21], and actuator limits were flagged in Lectures 1 and 14 [1, L1, L14]. Anti-windup (clamp or freeze the lag state while clipped, as in [1, L21]) or a rate-limited reference would keep the lead-lag inside the settling spec for large moves.
- **Payload range.** The lead-lag stays stable at 2× the nominal link inertia, but with only 8 dB of gain margin, and is unstable at 4×. Heavier payloads need a lower Kc or a notch filter at the resonance.
- **Joint resonance.** Output feedback at this bandwidth cannot damp the 388 rad/s mode, so load disturbances ring for about 2.5 s. Physical damping in the joint, a notch filter, or state feedback using the motor encoder (pole placement, Lectures 11–14 [1, L11–L14]) would address it.
- **Noise.** The lead amplifies encoder noise to about 0.17 V rms at the motor, 2.5× more than P. A first-order low-pass filter on the measurement, placed well above crossover (the same high-frequency gain limit Lecture 26 recommends for practical PD [1, L26]), or a finer encoder would reduce it further.
- **Safety.** Software joint limits, an emergency stop, a current limit in the driver, and a cap on step size so the saturation and wind-up cases never reach the hardware.
- **Model limits.** Linear friction and a linear spring were assumed, and backlash, Coulomb friction and encoder quantization were ignored. The link parameters are estimates and should be identified on hardware, and Bm is only an estimate from the no-load current. The flywheel is what keeps the motor pole well below the resonance: without it the lead zero could not cancel the motor pole without amplifying the resonance.

## 8. Conclusions

We recommend the lead-lag compensator, because it is the only design that meets all specifications on the nominal model. The lead zero cancels the 25.15 rad/s motor pole, and the root-locus angle condition puts the lead pole at 40.06 rad/s. Together they move the dominant poles from −12.6 ± j13.2 (P) to −20 ± j21, which cuts settling time from 0.329 s to 0.229 s. The lag raises Kv from 20.8 to 62.5 s⁻¹ and makes the arm 5× stiffer against load torque than P control.

The nonideal tests show the cost. The lead-lag needs anti-windup to stay inside the settling spec on large moves, keeps only 8 dB of gain margin at 2× the nominal payload and is unstable at 4×, and puts about 2.5× more encoder noise on the motor voltage than P. If robustness to payload mattered more than speed, P control would be the safer choice. The flexible-joint resonance limits every output-feedback design, and it is the main motivation for state feedback as future work.

## 9. Individual contributions

- **Matt Bass:** system modeling and state-space derivation, Python notebook, controller design and simulations, report writing.
- **Emilio L. Aleman:** motor parameter selection, hand calculations (Routh-Hurwitz, lead angle and magnitude conditions), nonideal-test analysis, presentation.
- **Both:** choice of system and specifications, checking results, final report and presentation.

## References

1. B. Gaikwad, EE 105 Feedback Control Systems lecture slides, Tufts University, Fall 2026. Cited by lecture: L1 (open- vs. closed-loop control, sensor and actuator dynamics), L2 (Newton's-law modeling, linear constant-coefficient ODEs, linearization, first-order time constant), L3 (transfer function and state space, states as energy-storing variables, G(s) = C(sI − A)⁻¹B), L4 (eigenvalues and poles; EE105L4.m), L8 (transient specifications), L11–L14 (state feedback, pole placement, actuator limits), L15 (block diagrams, pole-zero cancellation), L16–L17 (root locus, angle and magnitude conditions, Bode response), L18 (Routh-Hurwitz, disturbance rejection), L19 (higher-order Routh, steady-state error, system type, windup), L21 (saturation and anti-windup), L23 (controller design using root locus: settling-time and overshoot regions), L25 (lead, lag and lead-lag compensation), L26 (op-amp controller implementation).
2. N. S. Nise, *Control Systems Engineering*, 8th ed. Hoboken, NJ: Wiley, 2019. Ch. 2 (DC motor and gear models), Ch. 4 (time response, %OS and settling time), Ch. 6 (Routh-Hurwitz), Ch. 7 (steady-state error), Ch. 8 (root locus), Ch. 9 (lead, lag and lead-lag design by root locus), Ch. 10 (Bode plots and margins), Ch. 13 (digital control).
3. maxon, "RE 35 Ø35 mm, Graphite Brushes, 90 Watt," catalog page 161, maxon Product Range, Feb. 2025, https://www.maxongroup.com/medias/sys_master/root/9398013263902/Cataloge-Page-EN-161.pdf (copy in `datasheets/maxon-RE35-90W.pdf`; motor parameters).
4. maxon, "Planetary Gearhead GP 42 C Ø42 mm, 3.0–15.0 Nm," catalog page 439, maxon Product Range, Feb. 2025, https://www.maxongroup.com/medias/sys_master/root/9406824972318/GP-42-C.pdf (copy in `datasheets/maxon-GP42C.pdf`; gear ratio and gearhead inertia).
5. M. W. Spong, "Modeling and control of elastic joint robots," *ASME J. Dynamic Systems, Measurement, and Control*, vol. 109, no. 4, pp. 310–318, Dec. 1987, doi:10.1115/1.3143860 (flexible-joint model).
6. EE 105 Project Guidelines and our Project Proposal, Fall 2026.
7. python-control developers, *Python Control Systems Library*, version 0.10.2, https://python-control.org (the `control.matlab` commands used in the notebook).
8. Simulation code: `EE105 Project.ipynb` (submitted with this report).
