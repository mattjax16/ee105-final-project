# Position Control of a Flexible-Joint Robotic Arm

**EE 105 Feedback Control Systems, Fall 2026 · Final Project Report**

**Group:** Matt Bass, Emilio L. Aleman

**Submitted:** December 16, 2026

We model a flexible-joint robotic arm as a 5th-order plant and compare three controllers. A lead-lag compensator, designed by hand with the root locus, is the only one that meets all specifications: 0.229 s settling time, 6.1% overshoot, zero step error, Kv = 62 s⁻¹, PM = 64° and GM = 33 dB. Simulations with actuator saturation, a payload change, a load-torque step and encoder noise show where it needs care in hardware.

## 1. Introduction and significance

Robot arms are lighter and faster when their joints are allowed to flex. Harmonic drives, belts and long shafts all add compliance between the motor and the link. That compliance creates a lightly damped resonance. A controller tuned as if the joint were rigid can excite it, which makes the tip ring or even go unstable. Positioning a flexible link quickly, without overshoot and against load disturbances, is a standard problem in industrial robots, pick-and-place machines and space manipulators.

Our system is a single link moving in a horizontal plane. A DC motor drives it through a 90:1 gearbox and a flexible joint, and an encoder on the link measures its angle.

| Role | Signal |
| --- | --- |
| Reference r(t) | desired link angle (rad) |
| Controlled output y(t) | link angle θL (rad) |
| Manipulated input u(t) | armature voltage Va (V) |
| Disturbances | load torque TL on the link (N·m), encoder noise n (rad) |

Feedback is needed for three reasons. The plant contains an integrator, so open-loop voltage commands drift. Load torques move the link. And the motor alone cannot sense where the link actually is once the joint flexes.

## 2. Mathematical modeling

**Assumptions.** Linear viscous friction on both shafts, a linear torsional spring, a rigid and backlash-free gearbox, no gravity (horizontal plane), and constant parameters. The motor angle θm is measured on the motor shaft, so the gearbox output angle is θm/N. The gearbox multiplies torque by N and divides speed by N.

**Parameters**

| Symbol | Meaning | Value | Units |
| --- | --- | --- | --- |
| Jm | rotor inertia | 0.0002 | kg·m² |
| Bm | motor viscous friction | 0.0032 | N·m·s/rad |
| Kt, Ke | torque / back-EMF constant | 0.086 | N·m/A, V·s/rad |
| Ra | armature resistance | 4.8 | Ω |
| La | armature inductance | 0.0026 | H |
| N | gear ratio | 90 | – |
| Ks | joint stiffness | 120 | N·m/rad |
| JL | link inertia | 0.0008 | kg·m² |
| BL | link viscous friction | 0.0006 | N·m·s/rad |
| Vmax | driver supply limit (assumed) | 24 | V |

The motor and gearbox values are representative of a small 40 W, 24 V geared DC motor and were chosen for this study rather than taken from one catalog part. The link values are estimates. For comparison, a real catalog combination, the maxon RE 35 (90 W, 24 V winding, order no. 323890) with a GP 42 C 91:1 planetary gearhead (order no. 203125) [3, 4], has Kt = 29.2 mN·m/A, Ra = 0.577 Ω, La = 0.191 mH and a rotor plus gearhead inertia of 9.4 × 10⁻⁶ kg·m². Its armature is much faster and its rotor much lighter than our model's, so its electromechanical pole sits near −165 rad/s, close to the joint resonance, and a proportional loop is stable only up to K ≈ 56 V/rad. Using that motor would require a different controller design (Section 7).

**Governing equations.** Newton's second law on each inertia and Kirchhoff's voltage law on the armature:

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

There are five energy-storage states, so the plant is 5th order with no artificial poles.

**Transfer function.** Taking the Laplace transform with zero initial conditions and eliminating Θm(s) and I(s) (done symbolically in SymPy) gives

$$
G(s) = \frac{\Theta_L(s)}{V_a(s)} = \frac{2.756\times10^{8}}{s\,(s^4 + 1862.9\,s^3 + 1.952\times10^{5}\,s^2 + 2.795\times10^{8}\,s + 6.564\times10^{9})}
$$

In factored form, the poles are at 0, −23.79, −0.381 ± j387.4 and −1838 rad/s. G(s) = C(sI−A)⁻¹B, computed numerically, matches the Laplace result to within 10⁻⁴, and eig(A) equals the poles of G(s). The load-torque path Gd(s) = ΘL/TL comes from the same derivation.

**Block diagram.** Unity feedback from the link encoder. The controller C(s) acts on e = r − (θL + n), its output is clipped to ±Vmax, and the load torque enters through Gd(s). Figure 1 shows the loop.

![Figure 1: Closed-loop block diagram](figures/fig01_block_diagram.png)

## 3. System analysis

**Poles and zeros.** G(s) has no finite zeros. The link encoder sits on the far side of the spring from the motor (non-collocated), so the numerator is a constant.

| Pole | ωn (rad/s) | ζ | τ (s) | Origin |
| --- | --- | --- | --- | --- |
| 0 | 0 | – | ∞ | rigid-body position (integrator) |
| −23.79 | 23.79 | 1 | 0.042 | motor electromechanical pole |
| −0.381 ± j387.4 | 387.4 | 0.00098 | 2.63 | joint resonance |
| −1838 | 1838 | 1 | 0.0005 | armature electrical pole |

**Stability and transient response.** The pole at the origin makes the plant marginally stable and type 1. A constant voltage gives a constant link speed of 0.042 (rad/s)/V, so the angle ramps without bound. The resonant pair has ζ ≈ 0.001, so anything that excites 387 rad/s (62 Hz) rings for seconds. Figure 2 shows the poles and Figure 3 the open-loop response.

![Figure 2: Plant pole map, full view and zoom on the integrator, motor pole and resonance](figures/fig02_pole_map.png)

![Figure 3: Open-loop response to a 1 V step: the link angle ramps and the speed rings at the resonance](figures/fig03_open_loop_step.png)

**Routh-Hurwitz.** With C(s) = K, the characteristic equation is D(s) + 2.756×10⁸ K = 0. The first column of the Routh array is

| Row | First-column entry |
| --- | --- |
| s⁵ | 1 |
| s⁴ | 1863 |
| s³ | 4.520×10⁴ |
| s² | 6098K + 8.955×10⁶ |
| s¹ | (−9.023×10⁸K² + 2.625×10¹³K + 5.878×10¹⁶) / (6098K + 8.955×10⁶) |
| s⁰ | 2.756×10⁸K |

All entries are positive for 0 < K < 31,177 V/rad. At K = 31,177 the loop oscillates at 208 rad/s.

**Root locus.** Two branches leave s = 0 and s = −23.79, meet at about −11.9 and break away vertically. The other branches stay near the resonance and the electrical pole until K becomes very large. Because the dominant pair can never move left of about −12, P control cannot settle faster than about 4/12 ≈ 0.33 s.

![Figure 4: Root locus of the proportional loop, with the ζ = 0.69 line](figures/fig04_root_locus.png)

**Bode plot and margins.** The phase crosses −180° at 208 rad/s, where |G| = −89.9 dB. That gives the same gain limit as Routh (K = 31,177). The resonance shows as a peak of about 1/(2ζ) ≈ 54 dB, with a 180° phase drop across it.

![Figure 5: Plant Bode plot, G(jω)](figures/fig05_bode.png)

**Steady-state error.** The plant is type 1, so with unity feedback every stabilizing controller gives zero step error. The ramp error is 1/Kv, with Kv = C(0) · 0.042 s⁻¹. Under a load torque, the steady deflection also depends only on C(0), because the torque enters after the controller.

## 4. Design specifications

Our proposal set tentative specs: ts ≤ 1.0 s, OS ≤ 10%, zero steady-state error, and PM ≥ 45°. With the final model, P control already settles in 0.35 s, so we tightened settling time and added a ramp-error spec. We also added a gain margin, because the payload can change.

| # | Specification | Value | Reason |
| --- | --- | --- | --- |
| 1 | 2% settling time (unit step) | ts ≤ 0.25 s | fast point-to-point moves |
| 2 | Percent overshoot | OS ≤ 10% | link must not swing past the target |
| 3 | Steady-state error | 0 for a step; Kv ≥ 50 s⁻¹ (ramp error ≤ 2%) | accuracy, and stiffness against load |
| 4 | Stability margins | PM ≥ 45°, GM ≥ 10 dB | robustness to model error |

We design for 5% overshoot, which leaves room for the neglected poles. That gives ζ = 0.69:

$$
\zeta = \frac{-\ln(0.05)}{\sqrt{\pi^2 + \ln^2(0.05)}} = 0.690
$$

## 5. Controller design

### 5.1 Baseline: proportional control

We use the same two conditions as the lead design. The angle condition, ∠G(s₀) = −180°, solved along the ζ = 0.69 line, puts the dominant poles at −11.84 ± j12.41. The magnitude condition, K = 1/|G(s₀)|, then gives K = 294 V/rad. That predicts ts = 4/11.84 = 0.338 s, and simulation gives 0.347 s with OS = 5.2%. The margins are large (PM = 64.5°, GM = 40.5 dB), but ts fails, and so does Kv = 294 × 0.042 = 12.3 s⁻¹. A higher K only raises the overshoot, because the locus is vertical at −11.9.

### 5.2 Lead compensator (root-locus design)

We use C(s) = Kc(s + zc)/(s + pc).

1. **Target poles.** We aim for ts = 0.20 s, which leaves margin under the spec: σ = 4/0.2 = 20 and ωd = σ tan(cos⁻¹ 0.69) = 20.97, so sd = −20 + j20.97.
2. **Zero.** zc = 23.79 cancels the motor pole that holds the P locus back.
3. **Angle condition.** At sd, the plant contributes ∠G = −213.73° and the zero adds +79.75°. For the total to be −180°, the pole must contribute θp = 46.01°, so pc = σ + ωd/tan θp = 40.24.
4. **Magnitude condition.** Kc = 1 / |(sd + zc)/(sd + pc) · G(sd)| = 836.1.

$$
C_{lead}(s) = 836.1\,\frac{s + 23.79}{s + 40.24}
$$

Verification: ts = 0.214 s, OS = 5.5%, PM = 64.3° at 18.8 rad/s, and GM = 33.2 dB. But Kv = 20.8 s⁻¹, which fails spec 3: C(0) = 494 is still too low. Figures 6 and 7 compare it with P.

![Figure 6: Unit step and loop gain, P vs. lead](figures/fig06_p_vs_lead.png)

![Figure 7: Root locus with the lead compensator; the closed-loop poles land on the target s_d](figures/fig07_lead_root_locus.png)

### 5.3 Lead-lag compensator

We add a lag section (s + zℓ)/(s + pℓ) with zℓ/pℓ = β. It multiplies C(0), and so Kv, by β.

1. β ≥ 50/20.8 = 2.41, so we choose β = 3.
2. We put the zero far below crossover, at zℓ = ωgc/100 = 0.19 rad/s. The resulting dipole near the origin leaves a small slow tail that stays inside the 2% band, and it costs less than 1° of phase margin.
3. pℓ = 0.19/3 = 0.0633 rad/s.

$$
C_{LL}(s) = 836.1\,\frac{s + 23.79}{s + 40.24}\cdot\frac{s + 0.19}{s + 0.0633}
$$

Result: ts = 0.229 s, OS = 6.1%, Kv = 62.3 s⁻¹, PM = 63.9°, GM = 33.2 dB. The usual lag trade-off applies: the ramp error reaches its final value 1/Kv only after about 10 s (Figure 8).

![Figure 8: Unit-ramp tracking error, lead vs. lead-lag](figures/fig08_ramp_error.png)

## 6. Simulation results and comparison

All simulations are in Python with python-control (`control.matlab`, the same commands as MATLAB: `ss`, `tf`, `feedback`, `step`, `lsim`, `rlocus`, `bode`, `margin`), NumPy, SciPy and SymPy. The linear tests (step, ramp, payload, load torque and encoder noise) use `step` and `lsim` on the closed loop. Saturation is nonlinear, so that test uses `solve_ivp`, Python's equivalent of `ode45`, with a dX/dt function for the plant and controller states.

### 6.1 Baseline vs. compensated (nominal model, 1 rad step)

| Controller | ts (s) | OS (%) | Step ess | Kv (s⁻¹) | PM | GM (dB) | Peak voltage (V) | Meets all specs |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| P (K = 294) | 0.347 | 5.2 | 0 | 12.3 | 64.5° | 40.5 | 294 | no (ts, Kv) |
| Lead | 0.214 | 5.5 | 0 | 20.8 | 64.3° | 33.2 | 836 | no (Kv) |
| Lead-lag | 0.229 | 6.1 | 0 | 62.3 | 63.9° | 33.2 | 836 | yes |
| Spec | ≤ 0.25 | ≤ 10 | 0 | ≥ 50 | ≥ 45° | ≥ 10 | – |  |

The lead cuts settling time by 38% compared with P at the same overshoot. The lag then raises Kv by 3× at almost no cost to the transient. Figure 9 shows the step responses and the motor voltage.

![Figure 9: Unit step response and control effort for all three controllers](figures/fig09_step_and_effort.png)

### 6.2 Nonideal condition 1: actuator saturation (±24 V)

| Controller | 0.05 rad step: ts / OS | 1 rad step: ts / OS |
| --- | --- | --- |
| P | 0.347 s / 5.2% | 1.03 s / 0.6% |
| Lead | 0.213 s / 3.7% | 1.02 s / 0.1% |
| Lead-lag | 0.230 s / 4.4% | > 6 s / 6.5% (wind-up) |

Small moves keep their linear performance. At 24 V the link cannot move faster than 1.01 rad/s, so a 1 rad move takes about 1 s with any controller. During that time the lag section integrates the error and winds up: the lead-lag overshoots by 6.5% and creeps back slowly (Figure 10).

![Figure 10: Small (0.05 rad) and large (1 rad) steps with ±24 V saturation](figures/fig10_saturation.png)

### 6.3 Nonideal condition 2: payload change

A heavier payload raises JL and lowers the resonance (ωres ≈ √(Ks/JL)). The controllers are unchanged.

| JL | ωres (rad/s) | P: ts / OS / GM | Lead: ts / OS / GM | Lead-lag: ts / OS / GM |
| --- | --- | --- | --- | --- |
| 1× | 387 | 0.347 s / 5.2% / 40.5 dB | 0.214 s / 5.5% / 33.2 dB | 0.229 s / 6.1% / 33.2 dB |
| 2× | 274 | 0.350 s / 5.4% / 36.1 dB | 0.212 s / 5.8% / 18.5 dB | 0.234 s / 6.5% / 18.6 dB |
| 4× | 194 | 0.363 s / 5.7% / 16.0 dB | unstable | unstable |

The lead's high-frequency gain (836) puts loop gain above 0 dB at the resonance. As the resonance moves down toward crossover, the lead loses margin quickly. P stays stable at 4× (Figure 11).

![Figure 11: Step response with 1×, 2× and 4× link inertia, controllers unchanged](figures/fig11_payload.png)

### 6.4 Nonideal condition 3: load-torque step (1 N·m)

| Controller | C(0) | Peak deflection | Steady deflection (final-value theorem) |
| --- | --- | --- | --- |
| P | 294 | 0.95° | 0.121° |
| Lead | 494 | 0.95° | 0.072° |
| Lead-lag | 1483 | 0.95° | 0.024° |

The steady deflection is TL·sGd / (C(0)·sG), so it scales with 1/C(0), and the lead-lag is 5× stiffer than P. The peak is the same for all three: the torque twists the spring directly, giving a peak near 2TL/Ks = 0.95°. The resulting 387 rad/s ringing decays with τ ≈ 2 s, because none of the controllers has bandwidth near the resonance (Figure 12).

![Figure 12: 1 N·m load-torque step: resonance ringing (left) and decay to the final value (right)](figures/fig12_load_torque.png)

### 6.5 Nonideal condition 4: encoder noise (σ = 0.002 rad, 1 kHz)

| Controller | Output noise (std) | Motor voltage noise (std) |
| --- | --- | --- |
| P | 9.6×10⁻⁵ rad | 0.55 V |
| Lead | 1.8×10⁻⁴ rad | 1.57 V |
| Lead-lag | 1.8×10⁻⁴ rad | 1.57 V |

Noise barely reaches the link angle. It does reach the motor voltage, and it is about 3× larger with the lead because of its high-frequency gain (Figure 13).

![Figure 13: 0.05 rad step with encoder noise: link angle and motor voltage](figures/fig13_noise.png)

## 7. Practical considerations and limitations

- **Implementation.** Run the compensator digitally at 1 kHz or faster. The fastest controller pole is 40 rad/s, and the resonance is 387 rad/s (62 Hz), so 1 kHz is more than 15 samples per resonance period. Discretize C(s) with Tustin's method.
- **Hardware.** A link encoder of at least 1000 lines (quadrature, about 0.0015 rad per count). A 24 V H-bridge driver with current limiting, since the 4.8 Ω armature draws up to 5 A at stall.
- **Saturation and wind-up.** Large moves are speed-limited by the 24 V supply. The lag section needs anti-windup: freeze its state while the voltage is clipped, or shape the reference with a rate limit.
- **Payload range.** The lead-lag is validated up to 2× the nominal link inertia. Heavier payloads need a lower Kc or a notch filter at the resonance.
- **Joint resonance.** Output feedback at this bandwidth cannot damp the 387 rad/s mode, so load disturbances ring for about 2 s. Physical damping in the joint, a notch filter, or state feedback using the motor encoder would address it.
- **Noise.** The lead amplifies encoder noise to about 1.6 V rms at the motor, which heats the motor and makes audible noise. A first-order low-pass filter on the measurement, placed well above crossover, or a finer encoder would reduce it.
- **Safety.** Software joint limits, an emergency stop, a current limit in the driver, and a cap on step size so the saturation and wind-up cases never reach the hardware.
- **Model limits.** Linear friction and a linear spring were assumed, and backlash, Coulomb friction and encoder quantization were ignored. The link parameters are estimates and should be identified on hardware. The motor parameters are representative rather than from one part; with a real motor such as the maxon RE 35 the motor pole moves up near the joint resonance, so the lead zero could no longer cancel it without amplifying the resonance, and a notch filter or state feedback would be needed.

## 8. Conclusions

We recommend the lead-lag compensator, because it is the only design that meets all specifications on the nominal model. The lead zero cancels the 23.79 rad/s motor pole, and the root-locus angle condition puts the lead pole at 40.24 rad/s. Together they move the dominant poles from −11.8 ± j12.4 (P) to −20 ± j21, which cuts settling time from 0.347 s to 0.229 s. The lag raises Kv from 20.8 to 62.3 s⁻¹ and makes the arm 5× stiffer against load torque than P control.

The nonideal tests show the cost. The lead-lag needs anti-windup for large moves, tolerates about 2× the nominal payload rather than 4×, and puts 3× more encoder noise on the motor voltage than P. If robustness to payload mattered more than speed, P control would be the safer choice. The flexible-joint resonance limits every output-feedback design, and it is the main motivation for state feedback as future work.

## 9. Individual contributions

- **Matt Bass:** system modeling and state-space derivation, Python notebook, controller design and simulations, report writing.
- **Emilio L. Aleman:** motor parameter selection, hand calculations (Routh-Hurwitz, lead angle and magnitude conditions), nonideal-test analysis, presentation.
- **Both:** choice of system and specifications, checking results, final report and presentation.

## References

1. EE 105 Feedback Control Systems lecture notes, Tufts University, Fall 2026 (modeling, state space, transfer functions, root locus, lead and lag design).
2. N. S. Nise, *Control Systems Engineering*, 8th ed. Hoboken, NJ: Wiley, 2019 (lead and lag compensator design by root locus).
3. maxon, "RE 35 Ø35 mm, Graphite Brushes, 90 Watt," catalog page 161, maxon Product Range, Feb. 2025, https://www.maxongroup.com/medias/sys_master/root/9398013263902/Cataloge-Page-EN-161.pdf (copy in `datasheets/maxon-RE35-90W.pdf`; comparison motor).
4. maxon, "Planetary Gearhead GP 42 C Ø42 mm, 3.0–15.0 Nm," catalog page 439, maxon Product Range, Feb. 2025, https://www.maxongroup.com/medias/sys_master/root/9406824972318/GP-42-C.pdf (copy in `datasheets/maxon-GP42C.pdf`; comparison gearhead).
5. M. W. Spong, "Modeling and control of elastic joint robots," *ASME J. Dynamic Systems, Measurement, and Control*, vol. 109, no. 4, pp. 310–318, Dec. 1987, doi:10.1115/1.3143860 (flexible-joint model).
6. EE 105 Project Guidelines and our Project Proposal, Fall 2026.
7. python-control developers, *Python Control Systems Library*, version 0.10.2, https://python-control.org (the `control.matlab` commands used in the notebook).
8. Simulation code: `EE105 Project.ipynb` (submitted with this report).
