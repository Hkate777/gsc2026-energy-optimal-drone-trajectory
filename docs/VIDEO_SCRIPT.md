# Video Storyboard (3–5 minutes)

> Requirements: 3–5 minutes; must include problem introduction, a Simulink demonstration, and a generative-AI demonstration; include `#GlobalStudentChallenge2026`; videos in Chinese require captions; upload to YouTube or Bilibili (China).

| Time | Visual | Narration |
|---|---|---|
| 0:00–0:30 | Title card + drone flight footage (simulation is fine) | "Multirotor endurance is short, and flying faster is not always more efficient. I built an energy-optimal trajectory planner." |
| 0:30–1:20 | Screen recording of the Simulink model; open the Quadcopter / Motor / Battery subsystems in turn | "Here are the airframe, motor and battery models. The SoC constraint is configured in Simscape Battery." |
| 1:20–2:20 | **Screen recording of generative AI in action.** Enter a prompt in Copilot → generate `powerModel.m` → run it and spot the wrong hover power → correct it → assertion passes | "AI gave me a fast first draft, but I found the induced-velocity term was wrong against momentum theory. I corrected it and verified it against the analytic solution." |
| 2:20–3:20 | Optimizer run: fmincon converges → trajectory and power-curve animation → energy comparison bar chart | "The optimized path is longer but the cruise speed is much lower, cutting total energy by about 22%." |
| 3:20–4:00 | Edge-case tests: max payload / headwind / low SoC | "The AI-generated tests found three unsafe cases. I added a hard SoC constraint and all cases passed." |
| 4:00–4:20 | Limitations and next steps: SoH constraint, hardware validation | "Next I will add battery state-of-health as a constraint and run hardware-in-the-loop tests." |

## Recording tips

- When demonstrating generative AI, **record the prompt input and your correction process** — this is direct evidence for the 20-point AI criterion.
- The Simulink demo must show block names and signal lines clearly; do not show only a static overview screenshot.
- Keep technical terms (fmincon, SoC, Simulink) in English even in a Chinese-language video, and enable captions.
- Put `#GlobalStudentChallenge2026` in both the title and the description.

