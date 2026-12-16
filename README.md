# EE-105 Final Project: Position Control of a Flexible-Joint Robotic Arm

**Course:** EE 105 — Feedback Control Systems (Fall 2026)
**Group:** Matt Bass, Emilio L. Aleman
**Deliverables:** Final technical report + simulation files due **Wed Dec 16, 2026, 12:00 PM ET**; presentation **Thu Dec 17, 2026** (10–12 min + Q&A)

## The Problem

A single-link robotic arm moving in a horizontal plane, driven by a DC motor through a gearbox with a **flexible joint**. The joint flexibility creates a lightly damped resonance, so feedback from a link encoder is required to reach and hold a commanded angle despite payload and load-torque disturbances.

| Role | Signal |
| --- | --- |
| Plant | 5th-order (one state per energy-storage element) |
| States | Motor angle θ_M, motor speed ω_M, current I, link speed ω_L, link angle θ_L |
| Reference | Desired link angle |
| Controlled output | Actual link angle |
| Manipulated input | Motor armature voltage |
| Disturbances | Load torque on the link, encoder noise |

## Objectives

- Move the arm to a commanded angle quickly and accurately without exciting the joint resonance.
- Hold position against load-torque or payload changes.
- Meet the step-command specifications (finalized in the notebook, Section 3):
  - 2% settling time ≤ 0.25 s
  - Overshoot ≤ 10%
  - Zero steady-state error to a step, ramp error ≤ 2% (K_v ≥ 50 s⁻¹)
  - Phase margin ≥ 45°, gain margin ≥ 10 dB
- Design and compare at least two controllers (lead and lead-lag) against a P baseline and recommend the best one.

## Methodology

All analysis and simulation in **Python** with python-control (`control.matlab`, same command names as the MATLAB examples from class), plus NumPy, SciPy, SymPy and Matplotlib.

1. **Model** — Derive the 5th-order transfer function from Kirchhoff's and Newton's laws using maxon RE 35 motor + GP 42 C 91:1 gearhead datasheet values (plus a small steel flywheel on the motor shaft); verify symbolically.
2. **Analyze** — Poles and zeros; baseline proportional loop via Routh-Hurwitz, root locus, Bode plots and stability margins, step response, steady-state error.
3. **Design** — Lead and lead-lag compensators using root locus and Bode methods.
4. **Simulate** — Compare against specifications under motor voltage saturation, payload changes, load-torque step, and encoder noise.
5. **Recommend** — Choose the better controller; discuss practical limits (sensor resolution, motor driver limits, safety).

## Requirements Mapping (from guidelines)

- **Modeling:** physical system description, derived transfer function, labeled feedback block diagram.
- **Analysis:** poles/zeros, stability, transient response, steady-state error, Routh-Hurwitz, root locus, Bode margins.
- **Design:** ≥ 3 quantitative specs; ≥ 2 controller configurations, at least one more advanced than proportional; parameters mathematically justified.
- **Simulation:** baseline vs. controlled responses compared quantitatively; ≥ 2 nonideal conditions (disturbances, parameter variation, noise, saturation).
- **Practical:** implementation, hardware, physical limitations, safety, trade-offs.

## Repository Contents

- `EE105 Project.ipynb` — full model, analysis, controller design and simulations (run top to bottom).
- `EE105 final report flexible-joint arm.md` / `.docx` — final technical report.
- `figures/` — figures used in the report, exported from the notebook.
- `EE105 presentation.pptx` — presentation slides (script in the speaker notes).
- [Google Slides version](https://docs.google.com/presentation/d/121hHdCsoxVHlf89Xy-M3iOJCoEQJb9QV5L-s-lYnNGc/edit) — same deck converted for presenting and editing together.
- `EE105 presentation script.md` — speaker script for each slide.
- `datasheets/` — maxon RE 35 motor ([catalog page](https://www.maxongroup.com/medias/sys_master/root/9398013263902/Cataloge-Page-EN-161.pdf)) and GP 42 C gearhead ([catalog page](https://www.maxongroup.com/medias/sys_master/root/9406824972318/GP-42-C.pdf)) datasheets, the source of the motor and gearhead parameters.
- `EE105 Project Proposal.pdf` — approved project proposal.
- `EE-105 Project Guidelines.pdf` — assignment requirements.

## Running

```
pip install numpy scipy sympy matplotlib control jupyter
jupyter nbconvert --to notebook --execute --inplace "EE105 Project.ipynb"
```

Runs in about 1 minute.