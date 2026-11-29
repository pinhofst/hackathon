# An arm that moves its own base

Hebbian x Gemini Robotics hackathon, Singapore, 29 November 2026.

One SO-101 arm is clamped on a laptop stand with four passive casters and no motors. The arm
moves its own base by hooking a fixed bar or peg on the desk and dragging the stand, then does a
task a fixed-base arm could not. Gemini is the agent: it chooses coded skills and their
parameters; Hebbian's RUA station executes them.

**Everything here is simulation so far (MuJoCo + RUA station v0.1.8). Nothing has run on the real arm.**

- Start with [`wheels_sim/README.md`](wheels_sim/README.md): results table, how to run, limits.
- Clips: [`relocate_sim_clip.mp4`](wheels_sim/results/relocate_sim_clip.mp4) (the arm drags its
  stand 92 mm), [`fetch_sim_clip.mp4`](wheels_sim/results/fetch_sim_clip.mp4) (Gemini fetches a
  cube that starts out of reach).
