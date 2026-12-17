# EE 105 Final Presentation Script: Flexible-Joint Arm Position Control

Slides: `EE105 presentation.pptx` (20 slides; about 13 minutes for slides 1 to 18, plus about 5 minutes of Q&A).

## Who says what

We alternate every slide so neither of us talks for long.

| Speaker | Slides | Words | Time |
|---|---|---|---|
| Matt | 1, 3, 5, 7, 9, 11, 13, 15, 17 | about 910 | about 6.5 min |
| Emilio | 2, 4, 6, 8, 10, 12, 14, 16, 18 | about 900 | about 6.4 min |

Each section heading shows who speaks. In the Q&A we take turns asking and answering.

## 1. Title (MATT)

Good afternoon. We're Matt Bass and Emilio Aleman. Our project is position control of a flexible-joint robotic arm. We modeled the arm, designed three controllers by hand, and tested them under four nonideal conditions. The short answer: a lead-lag compensator is the only design that meets all of our specs.

## 2. A flexible joint needs feedback (EMILIO)

Robot arms are lighter and faster when their joints can flex, for example through harmonic drives or long shafts. That flexibility creates a lightly damped resonance. Our system is a single link driven by a DC motor through a 91 to 1 gearbox and a flexible joint, with an encoder on the link. The input is the motor voltage, the output is the link angle, and the disturbances are load torque and encoder noise. We need feedback because the plant drifts, loads move the link, and the motor can't tell where the link is once the joint twists. This is the closed-loop argument from Lecture 1.

## 3. 5th-order model (MATT)

We wrote Newton's second law for the motor and the link, and Kirchhoff's voltage law for the armature. The key detail is the gearbox: the spring twist uses the motor angle divided by the gear ratio, and the spring torque reaching the motor is divided by the gear ratio again. Getting that wrong was our biggest early bug. One state per energy-storage element gives a 5th-order state-space model with no artificial poles. We derived the transfer function symbolically and checked that the state-space model and the eigenvalues match it. The motor values come from real datasheets: a maxon RE 35 motor with a 91 to 1 planetary gearhead. We added a small steel flywheel on the motor shaft so the motor pole sits well below the joint resonance. The link values are estimates. Following Lectures 2 through 4, the states are the energy-storing variables, and the eigenvalues of A are the poles.

## 4. Choosing the parts (EMILIO)

Here's how we picked the hardware. The motor is a maxon RE 35 with the 24 volt winding, because 24 volts is a standard driver supply and the datasheet gives every constant we need: the torque constant, the resistance and the inductance. The 91 to 1 gearhead sets the top link speed: the motor's no-load speed divided by 91 is about 9 radians per second, which is plenty for point-to-point moves. Through the gearbox, the link's inertia looks tiny to the motor, so the motor's own inertia sets the motor pole. That's why we added the flywheel. Using the first-order time constant from Lecture 2, tau is about J times R over Kt times Ke, so the flywheel stretches the motor time constant from about 6 to 40 milliseconds and moves the pole from minus 165 to minus 25, well away from the resonance. The driver has to limit current, because a stalled motor would draw 42 amps, and a 1000-line encoder resolves about 0.0016 radians. Finally, the torque check: at its continuous current the motor gives about 7 newton-meters at the link, under the gearhead's 15 newton-meter rating.

## 5. Deriving G(s) by hand (MATT)

To get the transfer function, we take the Laplace transform of the three equations with zero initial conditions, as in Lecture 3. That turns the differential equations into three algebraic equations in theta-m, theta-L and the current. We solve the armature equation for the current, substitute it into the motor equation, and then eliminate theta-m using the link equation. What's left is G of s. Two things fall out of the algebra. The numerator is just Kt times Ks over N, a constant, so there are no finite zeros, because the encoder sits on the far side of the spring. And the constant terms in the denominator cancel, so there's a factor of s: the integrator comes straight from the physics. We checked the result against C times the inverse of sI minus A times B, and the poles against the eigenvalues of A, as in Lectures 3 and 4.

## 6. Open loop: an integrator and a resonance (EMILIO)

The plant has an integrator at the origin, so it is type 1 and marginally stable: one volt gives a steady link speed. There is a motor pole at minus 25.2, a joint resonance at 388 radians per second with very little damping, and a fast electrical pole. The resonance is the danger: anything that excites it rings for seconds, so the controller has to keep its gain low there. The pole locations tell us the natural modes, as in Lecture 4.

## 7. Routh-Hurwitz and root locus limit P control (MATT)

For the baseline loop with a constant gain K, the Routh array is positive for K between 0 and 4,012, and at that limit the loop oscillates. The gain margin from the Bode plot gives the same number, which was a good cross-check. The root locus shows the real limitation: the dominant poles can't move left of about minus 12.6, so P control can't settle faster than about a third of a second. These are the Routh and root-locus tools from Lectures 16 to 19.

## 8. Specifications (EMILIO)

Our proposal listed tentative specs, including a 1 second settling time. With the final model, P control already settles in 0.33 seconds, so we tightened them: settling time under 0.25 seconds, overshoot under 10 percent, zero step error plus a velocity constant of at least 50, and margins of 45 degrees and 10 dB. We design for 5 percent overshoot to leave room for the poles we neglect. The settling-time and overshoot formulas are the ones from Lectures 8 and 23.

## 9. P baseline (MATT)

For the P baseline we used the angle and magnitude conditions on the root locus. Walking out along the zeta equals 0.69 line, the angle of G reaches minus 180 degrees, and the magnitude condition gives K equals 35. That gives good overshoot and margins, but the settling time is 0.329 seconds and Kv is only 13.1. Both specs fail, and raising K only adds overshoot. This is the angle-and-magnitude method from Lecture 23.

## 10. Lead compensator (EMILIO)

The lead is designed on the root locus in four steps. One: pick target poles for the settling time spec. Two: put the lead zero on the motor pole to cancel it, since that pole is holding the P locus back. Three: use the angle condition to place the lead pole. Four: use the magnitude condition to get the gain. In simulation the settling time is 0.214 seconds with good overshoot. But Kv is 20.8, still short of 50. This follows the root-locus design method from Lecture 23 and the lead compensator from Lecture 25.

## 11. Lead angle condition, worked out (MATT)

Here's the angle condition worked out at the target point, minus 20 plus j 20.97. Each plant pole contributes an angle from the pole to that point. The integrator gives about 134 degrees and the motor pole 76. The two resonance poles almost cancel each other, and the electrical pole adds less than half a degree. So the plant sits at minus 209.9 degrees, about 30 degrees past minus 180. The lead zero on the motor pole adds back 76.2 degrees, so the lead pole has to take away 46.3. From the geometry, the pole goes at 40.06. Then the magnitude condition gives the gain: 29.02 over 21.59 times 0.0152, which is 88.5. It's the same procedure as the robotic-joint example in Lecture 23.

## 12. Lag adds stiffness (EMILIO)

So we add a lag. A lag multiplies the DC gain without changing the response near crossover. We need the gain to go up by at least a factor of 2.4, so we pick 3. We put the zero far below crossover, which costs less than one degree of phase margin. Kv goes from 20.8 to 62.5. The trade-off is a slow pole-zero pair near the origin: the ramp error takes about 10 seconds to settle. The lag steps and the corner-placement trade-off come from Lecture 25.

## 13. Only the lead-lag meets every spec (MATT)

Here are all three on the nominal model. The lead cut the settling time by about 35 percent, and the lag tripled Kv at almost no cost to the transient. Only the lead-lag meets every spec: 0.229 seconds, 6.2 percent overshoot, Kv of 62, and good margins. The catch: the linear design asks for 89 volts at the instant of a step, and our driver only gives 24. That leads to the nonideal tests.

## 14. Saturation and payload change (EMILIO)

With plus or minus 24 volt saturation, small moves keep their linear performance, and every controller still settles a 1 radian move in under 0.35 seconds, because the link can reach 9 radians per second at 24 volts. The lag winds up while the voltage is clipped, which stretches the lead-lag to 0.265 seconds. For the payload test we raised the link inertia and left the controllers unchanged. At twice the inertia everything is still stable, but the lead designs keep only 8 dB of gain margin. At four times, the lead designs go unstable while P stays stable. This is the windup problem from Lecture 21, and clamping the lag state is the anti-windup fix.

## 15. Load torque and encoder noise (MATT)

For a 1 newton-meter load step, the steady deflection depends only on the controller's DC gain: the lead-lag is five times stiffer than P. But all three show the same peak, because the torque twists the spring directly and rings the resonance. No output-feedback controller with this bandwidth can damp that. For encoder noise, the link barely moves, but the lead's high-frequency gain turns the noise into more motor voltage than P. The load-torque result comes from the disturbance transfer function in Lecture 18.

## 16. Recommendation (EMILIO)

We recommend the lead-lag, because it is the only design that meets every spec. In hardware we would run it digitally, with anti-windup on the lag or a rate-limited reference. It stays stable at twice the payload, but with only 8 dB of gain margin; heavier loads need a lower gain or a notch filter. A low-pass filter or a finer encoder would cut the voltage noise. An analog op-amp version, as in Lecture 26, would also work.

## 17. Course tools behind each decision (MATT)

This slide pulls together where each decision came from in the course. The model follows Lectures 2 to 4: one state per energy store, and the poles are the eigenvalues of A. The flywheel comes from the first-order time constant in Lecture 2. Routh-Hurwitz from Lectures 18 and 19 gave the stable gain range. The target poles use the settling-time and overshoot relations from Lectures 8 and 23, and both the P gain and the lead pole come from the angle and magnitude conditions in Lectures 16 and 23. The lag sizing and corner placement follow Lecture 25, the windup fix is from Lecture 21, an analog version would use the op-amp networks from Lecture 26, and state feedback from Lectures 11 to 14 is the natural next step.

## 18. Conclusions (EMILIO)

To sum up: cancelling the motor pole with the lead zero took the settling time from 0.33 to 0.23 seconds, the lag tripled Kv and made the arm five times stiffer under load, and the joint resonance limits every output-feedback design. State feedback using the motor encoder would be the natural next step. Before we wrap up, we'll go through the questions we expect someone to ask.

## Q&A on camera (we ask each other)

Since this is a recorded video, we ask each other the likely questions. The asker reads the question and the other person answers. Slides 19 and 20 are shown during questions 4 and 5.

**1. Emilio asks:** Why is the plant 5th order?

**Matt answers:** One state for each place energy is stored: the motor inertia gives the motor angle and speed, the link inertia gives the link angle and speed, and the armature inductance gives the current. That's the rule from Lecture 3, that the state variables are the energy-storing variables, so there are no artificial poles.

**2. Matt asks:** Where do the parameters come from, and why the flywheel?

**Emilio answers:** The motor and gearhead values come from the maxon RE 35 and GP 42 C datasheets, which are in our repo. The link values are estimates. On its own, the motor pole sits at about minus 165, which limits the P gain to about 56 because of the resonance. A 60 by 5 millimeter steel flywheel, about 111 grams, moves that pole to minus 25. That's the first-order time constant from Lecture 2: the time constant is about J times R over Kt times Ke, so more inertia gives a slower pole.

**3. Emilio asks:** How did you check the model?

**Matt answers:** Three ways. The state-space transfer function matches the symbolic one, the eigenvalues of A match the poles of G, and the gain margin from the Bode plot matches the Routh limit. Lectures 3 and 4 explain why: G equals C times the inverse of sI minus A times B, and both the poles and the eigenvalues come from the determinant of sI minus A.

**4. Matt asks:** How do you know P control goes unstable at K equals 4,012? *(show slide 19)*

**Emilio answers:** This is the first column of the Routh array for the proportional loop. Every entry is positive for K between 0 and 4,012. At 4,012 the s-to-the-first row goes to zero, and the auxiliary polynomial from the s-squared row gives an oscillation at 270 radians per second. That matches the phase crossover on the Bode plot.

**5. Emilio asks:** How did you size the lag? *(show slide 20)*

**Matt answers:** The plant is type 1, so the step error is zero and the ramp error is 1 over Kv. Kv is C of 0 times 0.375. P gives 13.1 and the lead gives 20.8, so the lag has to multiply the DC gain by at least 2.4, and we picked 3. For the corners we used the trade-off from Lecture 25: the farther below crossover the lag sits, the less phase it costs, but the slower its tail. At one hundredth of crossover it costs under half a degree.

**6. Matt asks:** Why cancel the motor pole with the lead zero?

**Emilio answers:** Because that pole is what holds the P locus near minus 12.6. Following Lecture 23, we picked target poles from the settling-time and overshoot specs and used the angle and magnitude conditions. Cancelling the motor pole lets the lead pole put the dominant poles at minus 20 plus or minus j 21.

**7. Emilio asks:** Why did you tighten the specs from the proposal?

**Matt answers:** The proposal's 1 second settling time was a placeholder. With the final model, P control already settles in 0.33 seconds, so that spec wouldn't have tested the compensators at all.

**8. Matt asks:** Why not damp the resonance?

**Emilio answers:** It's at 388 radians per second, far above our crossover at about 19. Damping it would take a notch filter, more physical damping in the joint, or state feedback.

**9. Emilio asks:** Why does the lead-lag wind up?

**Matt answers:** While the voltage is clipped at 24 volts, the lag keeps integrating the error. That's the windup from Lectures 19 and 21. Clamping the lag state, or rate-limiting the reference, fixes it.

**10. Matt asks:** What tools did you use?

**Emilio answers:** Python with python-control, which uses the same commands as the MATLAB examples from class, SymPy for the symbolic transfer function, and solve_ivp for the saturation test.

**Matt:** That's our project. Thanks for watching.
