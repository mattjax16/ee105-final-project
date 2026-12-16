# EE 105 Final Presentation Script: Flexible-Joint Arm Position Control

Slides: `EE105 presentation.pptx` (18 slides plus 2 backup slides for Q&A, about 13 minutes at a normal speaking pace). Both of us should be able to explain every slide for Q&A.

## Who says what

| Speaker | Slides | Words | Time |
|---|---|---|---|
| Matt | 1, 2, 3, 5, 6, 12, 13, 16, 17, 18 | about 950 | about 6.5 min |
| Emilio | 4, 7, 8, 9, 10, 11, 14, 15 | about 850 | about 6 min |

We switch speakers six times: Matt opens (1 to 3), Emilio covers the parts (4), Matt derives the model (5 to 6), Emilio covers Routh, specs, P and lead (7 to 11), Matt covers lag and the comparison (12 to 13), Emilio covers the nonideal tests (14 to 15), and Matt closes (16 to 18). Each section heading shows who speaks, and an italic handoff line marks each switch. In Q&A, Emilio takes backup slide 19 (Routh) and Matt takes backup slide 20 (lag sizing).

## 1. Title (MATT)

Good afternoon. We're Matt Bass and Emilio Aleman. Our project is position control of a flexible-joint robotic arm. We modeled the arm, designed three controllers by hand, and tested them under four nonideal conditions. The short answer: a lead-lag compensator is the only design that meets all of our specs.

## 2. A flexible joint needs feedback (MATT)

Robot arms are lighter and faster when their joints can flex, for example through harmonic drives or long shafts. That flexibility creates a lightly damped resonance. Our system is a single link driven by a DC motor through a 91 to 1 gearbox and a flexible joint, with an encoder on the link. The input is the motor voltage, the output is the link angle, and the disturbances are load torque and encoder noise. We need feedback because the plant drifts, loads move the link, and the motor can't tell where the link is once the joint twists. This is the closed-loop argument from Lecture 1.

## 3. 5th-order model (MATT)

We wrote Newton's second law for the motor and the link, and Kirchhoff's voltage law for the armature. The key detail is the gearbox: the spring torque is divided by the gear ratio on both sides. Getting that wrong was our biggest early bug. One state per energy-storage element gives a 5th-order state-space model with no artificial poles. We derived the transfer function symbolically and checked that the state-space model and the eigenvalues match it. The motor values come from real datasheets: a maxon RE 35 motor with a 91 to 1 planetary gearhead. We added a small steel flywheel on the motor shaft so the motor pole sits well below the joint resonance. The link values are estimates. Following Lectures 2 through 4, the states are the energy-storing variables, and the eigenvalues of A are the poles.

*Handoff: "Emilio will walk through how we chose the parts."*

## 4. Choosing the parts (EMILIO)

Here's how we picked the hardware. The motor is a maxon RE 35 with the 24 volt winding, because 24 volts is a standard driver supply and the datasheet gives every constant we need: the torque constant, the resistance and the inductance. The 91 to 1 gearhead sets the top link speed: the motor's no-load speed divided by 91 is about 9 radians per second, which is plenty for point-to-point moves. Through the gearbox, the link's inertia looks tiny to the motor, so the motor's own inertia sets the motor pole. That's why we added the flywheel. Using the first-order time constant from Lecture 2, tau is about J times R over Kt times Ke, so the flywheel stretches the motor time constant from about 6 to 40 milliseconds and moves the pole from minus 165 to minus 25, well away from the resonance. The driver has to limit current, because a stalled motor would draw 42 amps, and a 1000-line encoder resolves about 0.0016 radians. Finally, the torque check: at its continuous current the motor gives about 7 newton-meters at the link, under the gearhead's 15 newton-meter rating.

*Handoff: "Matt will show how those parts turn into the transfer function."*

## 5. Deriving G(s) by hand (MATT)

To get the transfer function, we take the Laplace transform of the three equations with zero initial conditions, as in Lecture 3. That turns the differential equations into three algebraic equations in theta-m, theta-L and the current. We solve the armature equation for the current, substitute it into the motor equation, and then eliminate theta-m using the link equation. What's left is G of s. Two things fall out of the algebra. The numerator is just Kt times Ks over N, a constant, so there are no finite zeros, because the encoder sits on the far side of the spring. And the constant terms in the denominator cancel, so there's a factor of s: the integrator comes straight from the physics. We checked the result against C times the inverse of sI minus A times B, and the poles against the eigenvalues of A, as in Lectures 3 and 4.

## 6. Open loop: an integrator and a resonance (MATT)

The plant has an integrator at the origin, so it is type 1 and marginally stable: one volt gives a steady link speed. There is a motor pole at minus 25.2, a joint resonance at 388 radians per second with very little damping, and a fast electrical pole. The resonance is the danger: anything that excites it rings for seconds, so the controller has to keep its gain low there. The pole locations tell us the natural modes, as in Lecture 4.

*Handoff: "Emilio will show why a plain gain can't fix this."*

## 7. Routh-Hurwitz and root locus limit P control (EMILIO)

For the baseline loop with a constant gain K, the Routh array is positive for K between 0 and 4,012, and at that limit the loop oscillates. The gain margin from the Bode plot gives the same number, which was a good cross-check. The root locus shows the real limitation: the dominant poles can't move left of about minus 12.6, so P control can't settle faster than about a third of a second. These are the Routh and root-locus tools from Lectures 16 to 19.

## 8. Specifications (EMILIO)

Our proposal listed tentative specs, including a 1 second settling time. With the final model, P control already settles in 0.33 seconds, so we tightened them: settling time under 0.25 seconds, overshoot under 10 percent, zero step error plus a velocity constant of at least 50, and margins of 45 degrees and 10 dB. We design for 5 percent overshoot to leave room for the poles we neglect. The settling-time and overshoot formulas are the ones from Lectures 8 and 23.

## 9. P baseline (EMILIO)

For the P baseline we used the angle and magnitude conditions on the root locus. Walking out along the zeta equals 0.69 line, the angle of G reaches minus 180 degrees, and the magnitude condition gives K equals 35. That gives good overshoot and margins, but the settling time is 0.329 seconds and Kv is only 13.1. Both specs fail, and raising K only adds overshoot. This is the angle-and-magnitude method from Lecture 23.

## 10. Lead compensator (EMILIO)

The lead is designed on the root locus in four steps. One: pick target poles for the settling time spec. Two: put the lead zero on the motor pole to cancel it, since that pole is holding the P locus back. Three: use the angle condition to place the lead pole. Four: use the magnitude condition to get the gain. In simulation the settling time is 0.214 seconds with good overshoot. But Kv is 20.8, still short of 50. This follows the root-locus design method from Lecture 23 and the lead compensator from Lecture 25.

## 11. Lead angle condition, worked out (EMILIO)

Here's the angle condition worked out at the target point, minus 20 plus j 20.97. Each plant pole contributes an angle from the pole to that point. The integrator gives about 134 degrees and the motor pole 76. The two resonance poles almost cancel each other, and the electrical pole adds less than half a degree. So the plant sits at minus 209.9 degrees, about 30 degrees past minus 180. The lead zero on the motor pole adds back 76.2 degrees, so the lead pole has to take away 46.3. From the geometry, the pole goes at 40.06. Then the magnitude condition gives the gain: 29.02 over 21.59 times 0.0152, which is 88.5. It's the same procedure as the robotic-joint example in Lecture 23.

*Handoff: "Matt will cover the lag stage."*

## 12. Lag adds stiffness (MATT)

So we add a lag. A lag multiplies the DC gain without changing the response near crossover. We need the gain to go up by at least a factor of 2.4, so we pick 3. We put the zero far below crossover, which costs less than one degree of phase margin. Kv goes from 20.8 to 62.5. The trade-off is a slow pole-zero pair near the origin: the ramp error takes about 10 seconds to settle. The lag steps and the corner-placement trade-off come from Lecture 25.

## 13. Only the lead-lag meets every spec (MATT)

Here are all three on the nominal model. The lead cut the settling time by about 35 percent, and the lag tripled Kv at almost no cost to the transient. Only the lead-lag meets every spec: 0.229 seconds, 6.2 percent overshoot, Kv of 62, and good margins. The catch: the linear design asks for 89 volts at the instant of a step, and our driver only gives 24. That leads to the nonideal tests.

*Handoff: "Emilio will show how the designs hold up under nonideal conditions."*

## 14. Saturation and payload change (EMILIO)

With plus or minus 24 volt saturation, small moves keep their linear performance, and a 1 radian move still settles in about a third of a second, because the link can reach 9 radians per second at 24 volts. The lag winds up while the voltage is clipped, which stretches the lead-lag to 0.265 seconds. For the payload test we raised the link inertia and left the controllers unchanged. At twice the inertia everything is still stable, but the lead designs keep only 8 dB of gain margin. At four times, the lead designs go unstable while P stays stable. This is the windup problem from Lecture 21, and clamping the lag state is the anti-windup fix.

## 15. Load torque and encoder noise (EMILIO)

For a 1 newton-meter load step, the steady deflection depends only on the controller's DC gain: the lead-lag is five times stiffer than P. But all three show the same peak, because the torque twists the spring directly and rings the resonance. No output-feedback controller with this bandwidth can damp that. For encoder noise, the link barely moves, but the lead's high-frequency gain turns the noise into more motor voltage than P. The load-torque result comes from the disturbance transfer function in Lecture 18.

*Handoff: "Matt will wrap up with our recommendation."*

## 16. Recommendation (MATT)

We recommend the lead-lag, because it is the only design that meets every spec. In hardware we would run it digitally, with anti-windup on the lag or a rate-limited reference. It stays stable at twice the payload, but with only 8 dB of gain margin; heavier loads need a lower gain or a notch filter. A low-pass filter or a finer encoder would cut the voltage noise. An analog op-amp version, as in Lecture 26, would also work.

## 17. Course tools behind each decision (MATT)

This slide pulls together where each decision came from in the course. The model follows Lectures 2 to 4: one state per energy store, and the poles are the eigenvalues of A. The flywheel comes from the first-order time constant in Lecture 2. Routh-Hurwitz from Lectures 18 and 19 gave the stable gain range. The target poles use the settling-time and overshoot relations from Lectures 8 and 23, and both the P gain and the lead pole come from the angle and magnitude conditions in Lectures 16 and 23. The lag sizing and corner placement follow Lecture 25, the windup fix is from Lecture 21, an analog version would use the op-amp networks from Lecture 26, and state feedback from Lectures 11 to 14 is the natural next step.

## 18. Conclusions and questions (MATT)

To sum up: cancelling the motor pole with the lead zero took the settling time from 0.33 to 0.23 seconds, the lag tripled Kv and made the arm five times stiffer under load, and the joint resonance limits every output-feedback design. State feedback using the motor encoder would be the natural next step. Thank you, we're happy to take questions.

## Backup slides (Q&A only)

### 19. Routh array for P control (EMILIO)

Backup for questions. This is the first column of the Routh array for the proportional loop. Every entry is positive for K between 0 and 4,012. At K equals 4,012 the s-to-the-first row is zero, and the auxiliary polynomial from the s-squared row gives the oscillation frequency, 270 radians per second, which matches the phase crossover on the Bode plot.

### 20. Steady-state error and lag sizing (MATT)

Backup for questions. The plant is type 1, so the step error is zero and the ramp error is 1 over Kv. Kv is the limit of s times C times G, which is C of 0 times 0.375. P gives 13.1 and the lead gives 20.8, so we need the lag to multiply the DC gain by at least 2.4, and we pick 3. For the corners, Lecture 25's trade-off applies: the farther below crossover the lag sits, the less phase it costs, but the slower its tail. At one hundredth of crossover it costs under half a degree.

## Likely questions

- **Why is the plant 5th order?** One state per energy-storage element: motor inertia (angle and speed), link inertia (angle and speed), and the armature inductance (current). Lecture 3's rule: state variables are the energy-storing variables.
- **Why cancel the motor pole with the lead zero?** It is the pole that pins the P locus near −12.6. The method is Lecture 23's: pick desired poles from the settling-time and overshoot regions, then use the angle and magnitude conditions. Cancelling it lets the lead pole set the dominant poles at −20 ± j21.
- **Why tighten the specs from the proposal?** The proposal's 1 s settling time was tentative; with the final parameters P already settles in 0.33 s, so it would not test the compensators.
- **Why not damp the resonance?** Its 388 rad/s is far above our crossover. Damping it needs a notch filter, more physical joint damping, or state feedback.
- **Why does the lead-lag wind up?** The lag integrates the error while the voltage is clipped at 24 V. Anti-windup or a rate-limited reference fixes it. This is the windup from Lectures 19 and 21; clamping the lag state is their anti-windup fix.
- **Where do the parameters come from, and why the flywheel?** The motor and gearhead values come from the maxon RE 35 (24 V) and GP 42 C 91:1 datasheets in the repo; the link values are estimates. The bare motor's pole is at about −165 rad/s, close to the 388 rad/s resonance, which limits P gain to about 56. A 60 mm by 5 mm steel flywheel on the motor shaft (about 111 g) moves that pole to −25 rad/s, so the resonance stays well separated. It is the first-order time constant idea from Lecture 2: the motor's mechanical time constant is about Jm·Ra/(Kt·Ke), so more inertia means a slower pole (Nise Ch. 2).
- **How did you verify the model?** The state-space transfer function matches the symbolic result, the eigenvalues match the poles, and the Bode gain margin matches the Routh limit. Lectures 3 and 4: G(s) = C(sI − A)⁻¹B, and eig(A) gives the poles because both come from det(sI − A) = 0.
- **What tools did you use?** Python with python-control, SymPy for the symbolic transfer function, and `solve_ivp` for the saturation test.