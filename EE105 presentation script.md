# EE 105 Final Presentation Script: Flexible-Joint Arm Position Control

Slides: `EE105 presentation.pptx` (14 slides, the same script is in the speaker notes). Target 10-12 min; this script runs about 10:55 at a normal pace (~130 words per minute).

The speaker split follows the contributions section of the report: Matt takes the model, design overview and results; Emilio takes the hand calculations (Routh, P and lead conditions) and the nonideal tests. Swap slides freely, but both of us should be able to explain every slide for Q&A.

| # | Slide | Speaker | Time | Running |
| --- | --- | --- | --- | --- |
| 1 | Title | Matt | 0:30 | 0:30 |
| 2 | A flexible joint needs feedback | Matt | 1:05 | 1:35 |
| 3 | 5th-order model from Newton and Kirchhoff | Matt | 0:55 | 2:30 |
| 4 | Open loop: an integrator and a ζ = 0.001 resonance | Matt | 0:45 | 3:15 |
| 5 | Routh-Hurwitz and root locus limit P control | Emilio | 0:50 | 4:05 |
| 6 | Specifications, tightened from the proposal | Matt | 0:45 | 4:50 |
| 7 | P baseline: K = 294 from angle and magnitude | Emilio | 0:35 | 5:25 |
| 8 | Lead compensator designed on the root locus | Emilio | 1:00 | 6:25 |
| 9 | Lag adds stiffness: Kv from 20.8 to 62.3 | Matt | 0:45 | 7:10 |
| 10 | Only the lead-lag meets every spec | Matt | 0:40 | 7:50 |
| 11 | Saturation and payload change | Emilio | 0:55 | 8:45 |
| 12 | Load torque and encoder noise | Emilio | 0:50 | 9:35 |
| 13 | Recommendation: lead-lag, with hardware safeguards | Matt | 0:50 | 10:25 |
| 14 | Conclusions and questions | Matt | 0:30 | 10:55 |

## 1. Title (Matt, ~0:30)

Good afternoon. We're Matt Bass and Emilio Aleman, and our project is position control of a flexible-joint robotic arm. We modeled the arm as a 5th-order plant, designed three controllers by hand, and tested them under four nonideal conditions. The short answer: a lead-lag compensator is the only design that meets all of our specs, and the flexible joint sets the limits on everything else.

## 2. A flexible joint needs feedback (Matt, ~1:05)

Robot arms are lighter and faster when their joints are allowed to flex, for example through harmonic drives, belts or long shafts. That compliance creates a lightly damped resonance. Our system is a single link in a horizontal plane, driven by a DC motor through a 90 to 1 gearbox and a flexible joint, with an encoder on the link. The reference is the desired link angle, the output is the actual link angle, the input is the armature voltage, and the disturbances are a load torque on the link and encoder noise. We need feedback because the plant has an integrator, so it drifts; loads move the link; and the motor alone can't tell where the link is once the joint twists. The block diagram shows our loop, including the plus or minus 24 volt driver limit.

## 3. 5th-order model from Newton and Kirchhoff (Matt, ~0:55)

We wrote Newton's second law for the motor shaft and for the link, and Kirchhoff's voltage law for the armature. The key detail is the gearbox: the spring sees the motor angle divided by N, and the spring torque reflected back to the motor is also divided by N. Getting that wrong was our biggest early bug. Taking one state per energy-storage element, motor angle and speed, link angle and speed, and current, gives a 5th-order state-space model with no artificial poles. We derived G of s symbolically in SymPy, checked that C times sI minus A inverse times B matches it, and checked that the eigenvalues of A equal its poles. The motor values come from the datasheet; the link values are estimates.

## 4. Open loop: an integrator and a ζ = 0.001 resonance (Matt, ~0:45)

The plant has four kinds of poles. An integrator at the origin, so it is type 1 and marginally stable: one volt gives a steady link speed of 0.042 radians per second. A motor pole at minus 23.8. The joint resonance at 387 radians per second with a damping ratio of 0.001, which shows up on the Bode plot as a 54 dB peak with a 180 degree phase drop. And a fast electrical pole at minus 1838. The resonance is the danger: anything that excites 62 hertz rings for seconds, so the controller has to keep its gain low there.

## 5. Routh-Hurwitz and root locus limit P control (Emilio, ~0:50)

For the baseline loop, C equals K, I built the Routh array with K kept as a symbol. Every first-column entry is positive for K between 0 and 31,177, and at that limit the loop oscillates at 208 radians per second. The gain margin from the Bode plot gives exactly the same number, which was a good cross-check. The root locus shows the real limitation: the branches from the origin and from the motor pole meet near minus 12 and break away vertically. So whatever K we choose, the dominant poles can't move left of about minus 12, and P control can't settle faster than about a third of a second.

## 6. Specifications, tightened from the proposal (Matt, ~0:45)

Our proposal listed tentative specs, including a 1 second settling time. With the final model, P control already settles in 0.35 seconds, so 1 second wouldn't test anything. We kept the same kinds of specs and tightened them: 2 percent settling time under 0.25 seconds, overshoot under 10 percent, zero step error plus a velocity constant of at least 50 for ramp tracking and stiffness against load, and margins of 45 degrees and 10 dB. We design for 5 percent overshoot to leave room for the poles we neglect, which gives a damping ratio of 0.69.

## 7. P baseline: K = 294 from angle and magnitude (Emilio, ~0:35)

For the P baseline I used the angle and magnitude conditions. Walking out along the zeta equals 0.69 line, the angle of G reaches minus 180 degrees at minus 11.84 plus or minus j 12.41, and the magnitude condition gives K equals 294. That gives 5.2 percent overshoot and large margins, but the settling time is 0.347 seconds and Kv is only 12.3. Both fail, and raising K only adds overshoot.

## 8. Lead compensator designed on the root locus (Emilio, ~1:00)

The lead is designed on the root locus in four steps. One: target poles for a 0.2 second settling time at zeta 0.69, which gives s d equals minus 20 plus j 20.97. Two: put the lead zero on the motor pole at minus 23.79 to cancel it, since that is the pole holding the P locus back. Three: the angle condition. At s d the plant contributes minus 213.7 degrees and the zero adds 79.8, so the pole must supply 46 degrees, which puts it at minus 40.24. Four: the magnitude condition gives K c equals 836.1. The root locus on the right confirms the closed-loop poles land on the target. In simulation the settling time is 0.214 seconds with 5.5 percent overshoot. But Kv is 20.8, still short of 50.

## 9. Lag adds stiffness: Kv from 20.8 to 62.3 (Matt, ~0:45)

So we add a lag. A lag multiplies the DC gain by beta, the ratio of its zero to its pole, without changing the response near crossover. We need beta of at least 50 over 20.8, which is 2.4, so we pick 3. We put the zero far below crossover, at 0.19 radians per second, and the pole at 0.063. That costs less than one degree of phase margin, and Kv goes from 20.8 to 62.3. The trade-off is the slow pole-zero pair near the origin: the ramp error only reaches its final value after about 10 seconds, as the plot shows.

## 10. Only the lead-lag meets every spec (Matt, ~0:40)

Here are all three on the nominal model. The lead cut the settling time by 38 percent at the same overshoot, and the lag tripled Kv at almost no cost to the transient. Only the lead-lag meets every spec: 0.229 seconds, 6.1 percent overshoot, Kv of 62, 64 degrees of phase margin and 33 dB of gain margin. The right-hand plot shows the catch: the linear design asks for 836 volts at the instant of a 1 radian step, and our driver gives 24. That leads to the first nonideal test.

## 11. Saturation and payload change (Emilio, ~0:55)

With plus or minus 24 volt saturation, small 0.05 radian moves keep their linear performance. But at 24 volts the link can't move faster than about 1 radian per second, so a 1 radian move takes about a second with any controller. During that time the lag integrates the error and winds up: the lead-lag overshoots by 6.5 percent and creeps back over several seconds. For the payload test we raised the link inertia and left the controllers unchanged. At twice the inertia everything is still stable and the lead designs still meet the transient specs. At four times, the resonance drops to 194 radians per second, and the lead and lead-lag go unstable while P stays stable.

## 12. Load torque and encoder noise (Emilio, ~0:50)

For a 1 newton-meter load-torque step, the steady deflection depends only on the controller's DC gain: 0.12 degrees for P, 0.07 for lead, and 0.024 for lead-lag, which is five times stiffer than P. But all three show the same 0.95 degree peak, because the torque twists the spring directly and rings the resonance for about 2 seconds. No output-feedback controller with this bandwidth can damp that. For encoder noise of 0.002 radians at 1 kilohertz, the link barely moves, about 10 to the minus 4 radians. The motor voltage is the issue: the lead's high-frequency gain turns the noise into about 1.6 volts r m s, three times more than P.

## 13. Recommendation: lead-lag, with hardware safeguards (Matt, ~0:50)

We recommend the lead-lag, because it is the only design that meets every spec. In hardware we would run it digitally at 1 kilohertz or faster, discretized with Tustin's method. It needs anti-windup on the lag, or a rate-limited reference. It is validated up to twice the payload; heavier loads need a lower gain or a notch filter at the resonance. A low-pass filter or a finer encoder would cut the voltage noise. For hardware we'd use a 24 volt H-bridge with current limiting, since the motor draws up to 5 amps at stall, an encoder of at least 1000 lines, and software joint limits and an emergency stop.

## 14. Conclusions and questions (Matt, ~0:30)

To sum up: cancelling the motor pole with the lead zero took the settling time from 0.35 to 0.23 seconds, the lag tripled Kv and made the arm five times stiffer under load, and the joint resonance limits every output-feedback design, which is where state feedback using the motor encoder would come in as future work. Thank you, we're happy to take questions.

## Likely questions

- **Why is the plant 5th order and not artificial?** One state per energy-storage element: motor inertia (angle and speed), link inertia (angle and speed), and the armature inductance (current). The spring's energy is in the angle difference.
- **Why cancel the motor pole with the lead zero?** It is the pole that pins the P locus near −12. Cancelling it lets the lead pole, placed by the angle condition, set the dominant poles at −20 ± j21. The cancellation is close but not exact in practice, which leaves a small, well-damped residue.
- **Why tighten the specs from the proposal?** The proposal's 1 s settling time was tentative; with the final parameters P already settles in 0.35 s, so it would not test the compensators.
- **Why not damp the resonance?** Its 387 rad/s is far above our ~19 rad/s crossover. Damping it needs a notch filter, more physical joint damping, or state feedback using the motor encoder.
- **Why does the lead-lag wind up?** The lag integrates the error while the voltage is clipped at 24 V. Anti-windup (freeze the lag state when saturated) or a rate-limited reference fixes it.
- **How did you verify the model?** C(sI−A)⁻¹B from the state-space model matches the SymPy Laplace result, eig(A) equals the poles, and the Bode gain margin matches the Routh limit (31,177).
- **What tools did you use?** Python with python-control (`control.matlab`, the same commands as the MATLAB class examples), SymPy for the symbolic transfer function, and `solve_ivp` (Python's ode45) for the saturation test.
