# Results

The following files are generated after running the scripts:

| File | Source | Description |
|---|---|---|
| `optimization_result.mat` | `src/optimizeTrajectory.m` | Optimal speed sequence, objective value, exit flag, path |
| `summary.png` | `src/validateResults.m` | Four-panel figure: path / power profile / SoC / energy comparison |

## Reproduction

```matlab
addpath('src')
optimizeTrajectory      % optimize and save results
validateResults         % physical assertions and plots
```

## How to read the results

- The optimized path is longer, but the economic speed is much lower, so total energy decreases.
- The farther the baseline speed is from the economic speed, the larger the saving.
- The SoC curve must stay above `socMin`; otherwise the constraint is implemented incorrectly.
- Do not trust results with a `fmincon` exit flag <= 0 — check constraint feasibility and the initial guess first.
