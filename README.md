# Energy-Optimal Trajectory Planning for Multirotor Drones

A model-based design and optimization workflow that minimizes battery energy consumption for a quadrotor flying between two points, while respecting vehicle dynamics, motor limits, and battery state-of-charge (SoC) constraints.

**Challenge:** MathWorks Global Student Challenge 2026 — *Solving Engineered Systems Problems with Gen AI*  
**Official project:** #237, category *Drones / Robotics / Autonomous Vehicles*

---

## 1. Problem Statement

Electric multirotors suffer from short flight time. For delivery, inspection, and Urban Air Mobility missions, energy used per meter directly limits range and payload. A naive strategy — flying straight at a constant high speed — is far from optimal because rotor power grows nonlinearly with speed.

This project answers: **what speed profile and path minimize total battery energy for a given mission, under safety constraints?**

## 2. Solution Approach

### Power model
Rotor power is derived from momentum theory:

```
v_h   = sqrt(m*g / (2*rho*A))          hover induced velocity
D     = 0.5*rho*Cd*A_f*v^2             aerodynamic drag
T     = sqrt((m*g)^2 + D^2)            required thrust
P_ind = T * v_i                        induced power
P_prof= k1*m*g*v_h*(1+k2*v^2)          profile power
P_par = D * v                          parasite power
P_bat = (P_ind+P_prof+P_par)/eta
```

The resulting `P(v)` curve is **U-shaped**: at low speed induced power dominates, at high speed parasite power grows with `v^3`. Consequently `P(v)/v` (energy per meter) has an interior minimum — the *economic cruise speed*.

### Optimization
The path is discretized into `N` segments. Decision variables are the segment speeds `v_i`:

```
min   sum_i  P(v_i) * ds / v_i
s.t.  v_min <= v_i <= v_max
      |v_{i+1}^2 - v_i^2| / (2*ds) <= a_max
      v_1, v_N <= v_takeoff
      sum_i P(v_i)*ds/v_i <= E_bat * (1 - SoC_min)
```

Solved with `fmincon` (SQP). A Catmull-Rom spline keeps the reference path outside a no-fly zone.

### Validation
`validateResults.m` asserts three physical-consistency checks: hover power vs. analytic solution, existence of an interior power minimum, and the economic speed being no lower than the minimum-power speed.

## 3. How MATLAB and Simulink Were Used

| Stage | MathWorks tooling |
|---|---|
| Power model and parameter sweep | MATLAB scripts (`powerModel.m`, `optimalSpeed.m`) |
| Constrained optimization | Optimization Toolbox (`fmincon`) |
| Path generation and geometry checks | MATLAB (Catmull-Rom spline, no-fly-zone assertions) |
| Vehicle / motor / battery representation | Simulink + Simscape Battery + UAV Toolbox (see `models/README.md`) |
| Closed-loop verification and plots | MATLAB (`validateResults.m`) |

The optimization is written so the same objective can be evaluated either analytically in MATLAB or through a Simulink model reference, which is the recommended extension for full model-based design.

## 4. Generative AI Usage

See [`docs/GENAI_USAGE.md`](docs/GENAI_USAGE.md) for the detailed record. Summary:

- **MATLAB Copilot** — drafted the initial power-model function and parameter structure; the author corrected the induced-velocity term against momentum theory and added unit checks.
- **Claude Code** — helped translate battery SoC dynamics into `fmincon` nonlinear constraints, generate the economic-speed search, and produce adversarial edge-case tests.
- **AI-assisted documentation** — this README and the video storyboard were drafted by AI and reviewed line-by-line by the author.

All engineering decisions, model validation, and final results were performed and confirmed by the author.

## 5. Repository Structure

```
gsc2026-demo/
├── README.md
├── src/
│   ├── drone_params.m          # all physical and solver parameters
│   ├── powerModel.m            # rotor power model (unit-testable)
│   ├── optimalSpeed.m          # economic cruise speed search
│   ├── buildPath.m             # Catmull-Rom path with no-fly-zone check
│   ├── optimizeTrajectory.m    # main fmincon script
│   └── validateResults.m       # physical assertions and plots
├── models/README.md            # Simulink model layout
├── docs/
│   ├── GENAI_USAGE.md          # AI usage record (submitted version)
│   ├── METHOD.md               # equations and method
│   └── VIDEO_SCRIPT.md         # 3–5 min video storyboard
├── results/README.md
└── LICENSE
```

## 6. Key Results

With the default parameters (2.5 kg takeoff mass, `Cd = 0.9`, 20 Wh battery, 104 m mission):

| Metric | Baseline (16 m/s straight) | Optimized |
|---|---:|---:|
| Path length | 104.4 m | 123.6 m |
| Energy | 5.52 Wh | 4.30 Wh |
| Flight time | ≈ 6.5 s | ≈ 38 s |

**Energy saving ≈ 22%**, achieved by trading a longer path for a much lower cruise speed. The saving grows with baseline speed (≈ 35% at 18 m/s) and shrinks when the baseline is already near the economic speed.

> Run `src/optimizeTrajectory.m` to reproduce the exact numbers for your own parameters. Results are saved to `results/optimization_result.mat` and figures to `results/summary.png`.

## 7. Limitations and Next Steps

- Aerodynamic coefficients are modeled, not identified from flight data.
- Battery SoC is represented by an energy budget; a dynamic equivalent-circuit model in Simscape Battery is the next step.
- Battery state-of-health (SoH) is not yet a constraint — an advanced extension suggested by the official project brief.
- The trajectory is validated in simulation; hardware-in-the-loop testing is planned.
