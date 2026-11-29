# An arm that moves its own base

Hebbian x Gemini Robotics hackathon, Singapore, 29 November 2026.

One SO-101 arm sits on a base with wheels and no motors: first a laptop stand on casters, then a
wheeled storage box. The arm moves its own base, by gripping a table leg, by pushing on pegs, or
with no anchor at all by pressing its fingertips on the bench and dragging. Then it does a task a
fixed-base arm could not. Gemini is the agent: it chooses coded skills and their targets;
Hebbian's RUA station executes them.

**Everything measured here is simulation (MuJoCo + RUA station v0.1.8). The real arm is being tested; its first grip attempts closed on nothing.**

- Start with [`wheels_sim/README.md`](wheels_sim/README.md): what works, what does not, how to run.
- A 1-minute rough cut is in [`video/draft_video.mp4`](video/draft_video.mp4).
- Clips worth a look, in [`wheels_sim/results/`](wheels_sim/results/):
  `bench_gemini_sim_clip.mp4` (Gemini collects three cubes along a bench with no anchor),
  `servo_grip_sim_clip.mp4` (Gemini finds and grips a table leg from camera images),
  `leg_grasp_sim_clip.mp4` (grip a leg, pull and push the box).
