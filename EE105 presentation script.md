# EE 105 Final Presentation Script: Flexible-Joint Arm Position Control

Slides: `EE105 presentation.pptx` (14 slides). The speaker split follows the contributions section of the report: Matt takes the model, design overview and results; Emilio takes the hand calculations and the nonideal tests. Both of us should be able to explain every slide for Q&A.

## 1. Title (Matt)

Good afternoon. We're Matt Bass and Emilio Aleman. Our project is position control of a flexible-joint robotic arm. We modeled the arm, designed three controllers by hand, and tested them under four nonideal conditions. The short answer: a lead-lag compensator is the only design that meets all of our specs.

## 2. A flexible joint needs feedback (Matt)

Robot arms are lighter and faster when their joints can flex, for example through harmonic drives or long shafts. That flexibility creates a lightly damped resonance. Our system is a single link driven by a DC motor through a 90 to 1 gearbox and a flexible joint, with an encoder on the link. The input is the motor voltage, the output is the link angle, and the disturbances are load torque and encoder noise. We need feedback because the plant drifts, loads move the link, and the motor can't tell where the link is once the joint twists.

## 3. 5th-order model (Matt)

We wrote Newton's second law for the motor and the link, and Kirchhoff's voltage law for the armature. The key detail is the gearbox: the spring torque is divided by the gear ratio on both sides. Getting that wrong was our biggest early bug. One state per energy-storage element gives a 5th-order state-space model with no artificial poles. We derived the transfer function symbolically and checked that the state-space model and the eigenvalues match it. The motor values come from the datasheet; the link values are estimates.

## 4. Open loop: an integrator and a resonance (Matt)

The plant has an integrator at the origin, so it is type 1 and marginally stable: one volt gives a steady link speed. There is a motor pole at minus 23.8, a joint resonance at 387 radians per second with very little damping, and a fast electrical pole. The resonance is the danger: anything that excites it rings for seconds, so the controller has to keep its gain low there.

## 5. Routh-Hurwitz and root locus limit P control (Emilio)

For the baseline loop with a constant gain K, the Routh array is positive for K between 0 and 31,177, and at that limit the loop oscillates. The gain margin from the Bode plot gives the same number, which was a good cross-check. The root locus shows the real limitation: the dominant poles can't move left of about minus 12, so P control can't settle faster than about a third of a second.

## 6. Specifications (Matt)

Our proposal listed tentative specs, including a 1 second settling time. With the final model, P control already settles in 0.35 seconds, so we tightened them: settling time under 0.25 seconds, overshoot under 10 percent, zero step error plus a velocity constant of at least 50, and margins of 45 degrees and 10 dB. We design for 5 percent overshoot to leave room for the poles we neglect.

## 7. P baseline (Emilio)

For the P baseline I used the angle and magnitude conditions on the root locus. Walking out along the zeta equals 0.69 line, the angle of G reaches minus 180 degrees, and the magnitude condition gives K equals 294. That gives good overshoot and margins, but the settling time is 0.347 seconds and Kv is only 12.3. Both specs fail, and raising K only adds overshoot.

## 8. Lead compensator (Emilio)

The lead is designed on the root locus in four steps. One: pick target poles for the settling time spec. Two: put the lead zero on the motor pole to cancel it, since that pole is holding the P locus back. Three: use the angle condition to place the lead pole. Four: use the magnitude condition to get the gain. In simulation the settling time is 0.214 seconds with good overshoot. But Kv is 20.8, still short of 50.

## 9. Lag adds stiffness (Matt)

So we add a lag. A lag multiplies the DC gain without changing the response near crossover. We need the gain to go up by at least a factor of 2.4, so we pick 3. We put the zero far below crossover, which costs less than one degree of phase margin. Kv goes from 20.8 to 62.3. The trade-off is a slow pole-zero pair near the origin: the ramp error takes about 10 seconds to settle.

## 10. Only the lead-lag meets every spec (Matt)

Here are all three on the nominal model. The lead cut the settling time by about 38 percent, and the lag tripled Kv at almost no cost to the transient. Only the lead-lag meets every spec: 0.229 seconds, 6.1 percent overshoot, Kv of 62, and good margins. The catch: the linear design asks for 836 volts at the instant of a step, and our driver only gives 24. That leads to the nonideal tests.

## 11. Saturation and payload change (Emilio)

With plus or minus 24 volt saturation, small moves keep their linear performance, but a 1 radian move takes about a second with any controller. During that time the lag winds up: the lead-lag overshoots a bit and creeps back over several seconds. For the payload test we raised the link inertia and left the controllers unchanged. At twice the inertia everything is still stable. At four times, the lead designs go unstable while P stays stable.

## 12. Load torque and encoder noise (Emilio)

For a 1 newton-meter load step, the steady deflection depends only on the controller's DC gain: the lead-lag is five times stiffer than P. But all three show the same peak, because the torque twists the spring directly and rings the resonance. No output-feedback controller with this bandwidth can damp that. For encoder noise, the link barely moves, but the lead's high-frequency gain turns the noise into more motor voltage than P.

## 13. Recommendation (Matt)

We recommend the lead-lag, because it is the only design that meets every spec. In hardware we would run it digitally, with anti-windup on the lag or a rate-limited reference. It is validated up to twice the payload; heavier loads need a lower gain or a notch filter. A low-pass filter or a finer encoder would cut the voltage noise.

## 14. Conclusions and questions (Matt)

To sum up: cancelling the motor pole with the lead zero took the settling time from 0.35 to 0.23 seconds, the lag tripled Kv and made the arm five times stiffer under load, and the joint resonance limits every output-feedback design. State feedback using the motor encoder would be the natural next step. Thank you, we're happy to take questions.

## Likely questions

- **Why is the plant 5th order?** One state per energy-storage element: motor inertia (angle and speed), link inertia (angle and speed), and the armature inductance (current).
- **Why cancel the motor pole with the lead zero?** It is the pole that pins the P locus near −12. Cancelling it lets the lead pole set the dominant poles at −20 ± j21.
- **Why tighten the specs from the proposal?** The proposal's 1 s settling time was tentative; with the final parameters P already settles in 0.35 s, so it would not test the compensators.
- **Why not damp the resonance?** Its 387 rad/s is far above our crossover. Damping it needs a notch filter, more physical joint damping, or state feedback.
- **Why does the lead-lag wind up?** The lag integrates the error while the voltage is clipped at 24 V. Anti-windup or a rate-limited reference fixes it.
- **How did you verify the model?** The state-space transfer function matches the symbolic result, the eigenvalues match the poles, and the Bode gain margin matches the Routh limit.
- **What tools did you use?** Python with python-control, SymPy for the symbolic transfer function, and `solve_ivp` for the saturation test.