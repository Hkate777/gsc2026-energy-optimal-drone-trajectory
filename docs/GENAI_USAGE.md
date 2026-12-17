# Generative AI Usage Record

> This criterion is worth 20 points and must be documented in the GitHub README or index.md. This file is part of that documentation.

## Tools used

- MATLAB Copilot — code scaffolding and explanation
- Claude Code — constraint formulation, test generation, documentation
- GitHub Copilot — unit tests and inline comments

---

## 1. Model scaffolding (MATLAB Copilot)

**Prompt:** *"Write a MATLAB function that computes quadrotor power from forward speed and mass using momentum theory. Include unit comments."*

**AI output:** Initial `powerModel.m` with rotor thrust and induced-power equations.

**Author verification:** The induced-velocity term in the first draft was incorrect. I corrected it against the standard momentum-theory expression `v_i = v_h^2 / sqrt(v^2/2 + sqrt((v^2/2)^2 + v_h^4))` and verified the hover case against the closed-form solution `(m*g)^1.5/sqrt(2*rho*A)/eta`. The check is encoded as an assertion in `validateResults.m`.

## 2. Constraint formulation (Claude Code)

**Prompt:** *"Translate a battery SoC lower bound into a nonlinear constraint for fmincon over N discrete speed segments."*

**AI output:** The `trajectoryConstraints` function comparing cumulative energy against `E_bat*(1-SoC_min)`.

**Author verification:** I checked monotonicity and confirmed that the constraint is inactive for short missions but binds for long ones. I added the acceleration constraint myself because the AI draft omitted it.

## 3. Adversarial testing (Claude Code)

**Prompt:** *"Generate 12 edge-case test scenarios for a quadrotor energy optimizer: max payload, headwind, low SoC."*

**AI output:** A parameter sweep over mass, `Cd`, and battery capacity.

**Author verification:** Three cases initially produced speeds below `v_min`. I tightened the search bounds in `optimalSpeed.m` and re-ran all cases successfully.

## 4. Documentation (AI-assisted)

The method section, the repository README, and the video storyboard were drafted by AI, then reviewed and corrected line-by-line by the author. All formulas were checked against the source code.

## Declaration

All engineering decisions, physical-model corrections, validation, and final results were performed by the author. Generative AI was used as an accelerator for drafting and exploration, not as a substitute for engineering judgment.

---

A Chinese translation of this record is available in [`GENAI_USAGE_CN.md`](GENAI_USAGE_CN.md) for the author's reference; the English version above is the one submitted to the judges.
