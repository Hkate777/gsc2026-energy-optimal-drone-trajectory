# Simulink Model Layout

This directory is intended for the Simulink model (`.slx`). For the challenge submission, the model file should live in the repository and open without missing references.

## Recommended top-level structure

```
EnergyOptimalDrone.slx
├── Plant / Quadcopter Dynamics       # 6-DOF rigid body + four rotors
│   ├── Airframe                      # Simscape Multibody or UAV Toolbox template
│   ├── Rotor [x4]                    # speed -> thrust / moment
│   └── Aerodynamics                  # drag Cd * A * v^2
├── Actuation
│   ├── Motor                         # first-order lag + speed/thrust nonlinearity
│   └── ESC                           # PWM -> rotor speed
├── Battery
│   ├── Cell / Pack                   # Simscape Battery
│   └── SoC Estimator                 # Coulomb counting
├── Controller
│   ├── Attitude PID                  # inner loop
│   └── Speed Command                 # reference speeds from the optimizer
├── Reference
│   └── Waypoints / Spline            # path from buildPath.m
└── Verification
    ├── Trajectory Tracking Error
    └── Energy Integrator             # integral of P_bat dt
```

## Linking to the optimizer

Choose one of two approaches:

1. **Analytic objective (used in this demo)** — `powerModel.m` evaluates power directly in MATLAB. Fast, and convenient for `fmincon` iterations.
2. **Model reference (advanced)** — use `Simulink.SimulationInput` and `sim` inside the optimization loop so the closed-loop model response becomes the objective. More accurate but much slower; fix the random seed and reduce iteration count if you take this route.

State in the README which approach you chose, why, and whether you compared the two for consistency — this is a direct contribution to the "depth of solution" score.

## Reusable MathWorks resources

- UAV Toolbox example: `uavExample`
- Quadcopter model in Simscape Multibody: MATLAB Central File Exchange #63580
- Simscape Battery: Cell / Pack templates
- Simulink Copilot: can help draft subsystem documentation
