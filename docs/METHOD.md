# Method

## 1. Problem

A multirotor flies between two fixed endpoints. The objective is to minimize battery energy consumption subject to vehicle dynamics, motor, and battery state-of-charge (SoC) constraints.

## 2. Power model

Rotor power in forward flight is modeled with momentum theory:

```
v_h    = sqrt(m*g / (2*rho*A))          % hover induced velocity
D      = 0.5*rho*Cd*A_f*v^2             % aerodynamic drag
T      = sqrt((m*g)^2 + D^2)            % required thrust
v_i    = v_h^2 / sqrt(v^2/2 + sqrt((v^2/2)^2 + v_h^4))
P_ind  = T * v_i                        % induced power
P_prof = k1 * m*g*v_h * (1 + k2*v^2)    % profile power
P_par  = D * v                          % parasite power
P_bat  = (P_ind + P_prof + P_par) / eta
```

**Key property:** `P(v)` is U-shaped in speed. Induced power dominates at low speed, while parasite power grows with `v^3` at high speed. Therefore the energy per distance `P(v)/v` has an interior minimum — the *economic cruise speed*.

## 3. Optimization problem

The path is discretized into `N` segments; the decision variable per segment is the cruise speed `v_i`:

```
min   sum_i  P(v_i) * ds / v_i
s.t.  v_min <= v_i <= v_max
      |v_{i+1}^2 - v_i^2| / (2*ds) <= a_max
      v_1, v_N <= v_takeoff
      sum_i P(v_i)*ds/v_i <= E_bat * (1 - SoC_min)
```

Solver: `fmincon` with the SQP algorithm.

## 4. Path

A Catmull-Rom spline passes through hand-picked waypoints that route around a no-fly zone. `buildPath.m` asserts that every sample lies outside the no-fly zone.

## 5. Validation

`validateResults.m` contains three physical-consistency assertions:

1. Hover power deviates from the analytic solution `(m*g)^1.5/sqrt(2*rho*A)/eta` by less than 20%.
2. The power curve has an interior minimum.
3. The economic speed is not below the minimum-power speed.

These assertions are evidence of model credibility and are demonstrated in the README and the project video.
