# wheels_sim: an arm that moves its own base

One SO-101 arm on a base with wheels and no motors (a laptop stand on casters, then a wheeled
storage box). The arm moves the base itself, then does tasks a fixed arm cannot reach. Gemini
is the agent: it chooses skills and targets; plain code does the strokes and checks them from
joint load; a second Gemini call judges the result from before and after images.

**Everything below was measured in simulation** (a copy of RUA's `examples/mujoco_sim`, v0.1.8,
with the arm on a passive cart). On the real arm, the first grip attempts closed on nothing;
see "First try on the real arm".

## What works, in the order we would show it

| Capability | Result in simulation | Script | Clip in `results/` |
|---|---|---|---|
| Travel with no anchor: press the fingertips on the bench and drag | Box rolled 407-425 mm in three strokes | `paddle.py` | `paddle_sim_clip.mp4` |
| Collect three cubes along a 1.5 m bench (two out of reach) | Gemini: all three on the lid, 697 mm travelled, 14 requests; scripted: 3 of 3 runs | `box_agent.py`, `test_bench.py` | `bench_gemini_sim_clip.mp4` |
| The model finds its own grasp from camera images, no coordinates | Gripped a table leg on the first attempt, pulled 59 mm, 10 requests | `servo_agent.py` | `servo_grip_sim_clip.mp4` |
| Grip a table leg and pull or push the base | 98 mm for 100 asked, 152 mm for 150, no slip | `grip.py` | `leg_grasp_sim_clip.mp4` |
| Fetch a cube that starts out of reach | Gemini: 2 of 2 on the stand, 2 of 2 on the box (by ground truth) | `fetch_agent.py`, `box_agent.py` | `box_leg_fetch_sim_clip.mp4` |
| Travel sideways on pegs and carry a cube left to right | Gemini: cube 7 mm from the basket, 11 requests | `mobile_agent.py` | `carry_sim_clip.mp4` |
| Hook a bar and pull | 105-117 mm per stroke up to 15 N of caster drag | `inchworm.py` | `relocate_sim_clip.mp4` |

What does not work: picking from the floor (the object is not lifted), pushing sideways on a
tall table leg (the reach bumps it), and the left-to-right carry on the box with wheels along
the table (a pick reported holding when it was not). A light base is shoved by any bump: one
collision rolled the 5 kg box model 148 mm.

Scenes are shell files to source before `./restart_sim.sh`: `bench_env.sh` (bench collection),
`servo_env.sh` (table leg at an unmeasured spot), `box_leg_env.sh`, `box_env.sh`, `demo_env.sh`
(stand with pegs).

## The first study: can it move the base at all?

A 10 kg stand on casters, a fixed desk and a fixed bar. The arm hooks its closed gripper
behind the bar and drags the base toward it (or pushes it away), inchworm style.

### Result

In simulation the arm moves a 10 kg stand 105-117 mm per stroke for caster friction up to
15 N, and RUA trips the motion at 20 N. Load is highest on `wrist_flex`; at 15 N it sits at
the simulator's 79 % effort cap, so about 12 N (74 %) is the highest friction with margin.

One 120 mm pull (or 100 mm push) per row, through the RUA station. "Cart travel" is simulator
ground truth; "joint odometry" is what `relocate` reports from the joint state alone.

| stroke | frictionloss (N) | damping (N s/m) | cart (kg) | commanded (mm) | cart travel (mm) | joint odometry (mm) | peak effort (% rated) | peak lag (rad) | RUA trip |
|---|---|---|---|---|---|---|---|---|---|
| free air (no bar) | 5 | 10 | 10 | 120.0 | 0.0 | 0 (no contact felt) | 31 (shoulder_lift) | 0.048 | no |
| pull | 2 | 10 | 10 | 120.0 | 116.6 | 120.8 | 37 (shoulder_lift) | 0.052 | no |
| pull | 5 | 10 | 10 | 120.0 | 113.8 | 117.9 | 40 (shoulder_lift) | 0.055 | no |
| pull | 8 | 10 | 10 | 120.0 | 111.4 | 115.3 | 55 (wrist_flex) | 0.059 | no |
| pull | 10 | 10 | 10 | 120.0 | 109.7 | 113.5 | 64 (wrist_flex) | 0.067 | no |
| pull | 12 | 10 | 10 | 120.0 | 108.2 | 111.8 | 74 (wrist_flex) | 0.074 | no |
| **pull (highest friction overcome)** | **15** | 10 | 10 | 120.0 | 105.1 | 108.7 | 79 (wrist_flex) | 0.098 | no |
| pull | 20 | 10 | 10 | 120.0 | 1.3 | 3.4 | 79 (wrist_flex) | 0.096 | TRIP: Feedback tracking error on joint 3 (wrist_flex) was 0.100 rad, past th |
| pull | 25 | 10 | 10 | 120.0 | 1.3 | 3.4 | 79 (wrist_flex) | 0.093 | TRIP: Feedback tracking error on joint 3 (wrist_flex) was 0.100 rad, past th |
| pull | 30 | 10 | 10 | 120.0 | 1.3 | 3.2 | 79 (wrist_flex) | 0.096 | TRIP: Feedback tracking error on joint 3 (wrist_flex) was 0.100 rad, past th |
| pull, no damping | 10 | 0 | 10 | 120.0 | 110.0 | 113.8 | 64 (wrist_flex) | 0.066 | no |
| pull, heavy damping | 10 | 60 | 10 | 120.0 | 108.9 | 112.6 | 68 (wrist_flex) | 0.071 | no |
| pull, 20 kg | 10 | 10 | 20 | 120.0 | 110.9 | 114.8 | 73 (wrist_flex) | 0.072 | no |
| push (after 60 mm pull) | 5 | 10 | 10 | 100.0 | -88.4 | 96.1 | 40 (wrist_flex) | 0.055 | no |
| push (after 60 mm pull) | 10 | 10 | 10 | 100.0 | -85.1 | 91.8 | 65 (wrist_flex) | 0.062 | no |
| push (after 60 mm pull) | 15 | 10 | 10 | 100.0 | -82.5 | 88.3 | 79 (wrist_flex) | 0.087 | no |
| push (after 60 mm pull) | 20 | 10 | 10 | 100.0 | not attempted | - | - | - | the 60 mm pull before it tripped |

- Damping (0 to 60 N s/m) and cart mass (10 to 20 kg) barely matter at these speeds; the
  Coulomb friction decides.
- Joint odometry over-reads true travel by 4-8 mm.
- With no bar in reach the wrist load peaks at 5 % and the contact check reports no travel.
- Gemini run (8 N friction): `relocate(100)` took 2 strokes, reported 95.9 mm, true 91.9 mm,
  peak effort 54 %; Gemini confirmed from the result and the wrist image. Two Gemini requests.
  Clip: `results/relocate_sim_clip.mp4`.

## Use case: fetch what a fixed base cannot reach

A 30 mm cube sits on the desk 540 mm ahead of the arm base; reach at desk height ends near
480 mm. `fetch_agent.py` gives Gemini coded skills (`locate_object`, `pick`, `relocate`,
`place_on_tray`) and it chooses the calls and the numbers. One run at 8 N friction, 7 turns:
`pick` reported a 74.7 mm shortfall without moving, Gemini called `relocate(90)` (86.3 mm by
joint odometry, 82.3 mm true), located the cube again, picked it, and placed it 9 mm from the
tray centre. A separate Gemini call (`judge.py`) confirmed the claim from before and after
overview images. Clip: `results/fetch_sim_clip.mp4` (2x speed, model thinking time cut).

- Two runs, both successful: the one above, and one at 12 N friction (`relocate(85)`, 78.2 mm
  by joint odometry, 74.8 mm true, peak effort 73 %, cube 10 mm from the tray centre, judge
  agreed). Two runs is not a success rate.
- `locate_object` returns simulator ground truth. On hardware it needs a pointing model and
  camera calibration, which this branch does not have.
- An earlier run that gave Gemini RUA's raw pose tools moved the base correctly but failed the
  grasp: the fixed finger sits about 5 mm off the tool point and pushed the object aside. That
  detail now lives in `skills.py`.
- The architecture is skill calling, not code-as-policy: Gemini picks skills and parameters,
  Python skills sequence RUA commands, RUA enforces limits at 50 Hz.

## What the simulation does not cover

- `frictionloss` is a guess at caster drag. Published figures for small casters on smooth hard
  floors: rolling resistance 0.015-0.05 of the weight, breakaway 2-4 times that when the
  casters must swivel first. For a 12 kg stand that is about 2-6 N rolling, 10-20 N breakaway.
- The cart is planar: no tipping, no flex in the stand's post, no caster swivel.
- Servos are modelled at 2.94 N m rated torque. If the real arm's servos are the lower-voltage
  STS3215 variant, scale the friction limits down in proportion.
- RUA's surface guard stops the tool 10 mm below the arm's mounting surface, so the bar must
  reach the arm's base height or higher. Straight-down reach at the hook height is 140-285 mm
  from the base, so one anchor gives about 120 mm of travel and the bar starts about 250 mm ahead.

## First try on the real arm

Nothing in this folder has run on hardware. `real_test.py` is the only script meant for the
real station, and it goes one small step at a time. Every step that moves the arm is a dry
run (poses checked with RUA's preview, nothing moves) until `--execute` is added, and a real
station is refused without `--real`.

```sh
export HEBBIAN_STATION_URL=http://<station-host>:8792      # the real station
CLIENT="uv run -q --no-project --python 3.12 --with hebbian-rua[gemini]==0.1.8 python"
$CLIENT real_test.py state --real                           # read-only; check joints and loads look sane
$CLIENT real_test.py ready --real                           # dry run, then again with --execute
# Grip a fixed post straight ahead (centre 300 mm from the arm base, 40 mm wide) and pull 30 mm:
$CLIENT real_test.py grip-pull --real --anchor-mm 300 --width-mm 40
$CLIENT real_test.py grip-pull --real --anchor-mm 300 --width-mm 40 --execute
# Or hook behind a low bar 250 mm ahead (20 mm wide, top above 50 mm) and pull 30 mm:
$CLIENT real_test.py hook-pull --real --anchor-mm 250 --width-mm 20 --execute
```

If the gripper closes on nothing, the numbers were off (the frame origin is inside the base,
about 4 cm behind the pan axis, and the post must be dead ahead). Show it the grasp instead:

```sh
$CLIENT real_test.py limp --real --execute     # motors off: HOLD THE ARM, it will drop
# by hand: put the open gripper around the post where it should grip, and hold it there
$CLIENT real_test.py teach --real              # read-only: saves the pose to taught_grasp.json
$CLIENT real_test.py grip-pull --real --taught taught_grasp.json            # dry run
$CLIENT real_test.py grip-pull --real --taught taught_grasp.json --execute  # 30 mm pull
```

Placement matters more than the skill. On a box with one-way wheels, a grip only works when
the post is dead ahead of the arm along the wheels and square to it: the claw always points
straight out from the arm's pan axis, so a square leg off to one side is met corner-on, and
the pull line no longer matches the wheels. In simulation, with the leg 300 mm ahead and
150 mm to the side, the claw travelled 60 mm and the box did not move, both pulling straight
at the leg and rolling along the wheels while turning about it (`grip-pull --taught`, the
default, and `--toward-post`). The push below still moved the box 26 mm of 37 there.

If the post does not fit the jaws, or the arm meets it corner-on, skip the grasp and push:

```sh
$CLIENT real_test.py push --real --taught taught_grasp.json --width-mm 50 --execute
```

The claw closes, touches the post's near face and extends 30 mm; the base rolls back. In
simulation a 40 mm push moved the box 35.5 mm with no yaw.

With Gemini issuing the strokes (the event's requirement), from the same taught pose:

```sh
TASK="Push the box 60 mm back from the table leg in two pushes of 30 mm, then report."
$CLIENT real_agent.py "$TASK" --taught taught_grasp.json --width-mm 50 --camera <cam> --real            # rehearsal: plans only
$CLIENT real_agent.py "$TASK" --taught taught_grasp.json --width-mm 50 --camera <cam> --real --execute
```

Its tools are `push_off` and `pull_in`, at most three strokes a run. In simulation: two 30 mm
pushes on a leg off to one side read 54.8 mm by joints but moved the box 33.2 mm, because only
the part of the push along the wheels rolls it, so trust the floor tape, not the joints. A
push needs the leg at least about 320 mm from the arm's base; nearer than that it is refused.
Dead ahead, a 40 mm pull moved the box 39.0 mm.

The taught pose carries the distance, the sideways offset, the gripper's angle and the arm's
calibration in one go. In simulation a taught grasp pulled the box 58.9 mm for 60 asked.

What the simulator says to expect, on a model of the wheeled box (guessed size, 5 kg, 2 N to
roll): `grip-pull` moved the box 29.0 mm for 29.8 mm of tool travel with joint loads under
20 %; `hook-pull` on a bar moved it 27.1 mm and reported 31.4 mm. `hook-pull --tall` on a leg
is unreliable: it turned the box 5 degrees. Measure the real travel with a ruler or floor tape;
the script only knows what the joints did.

Before the first `--execute`: wheels roll along the arm's forward axis, the anchor does not
move when pushed by hand, nothing else is within 50 cm of the arm, and someone has a hand on
the power switch. Speeds default to 0.3 rad/s and a pull stops when any joint passes 60 % load.

## Letting the model find the grasp

`servo_agent.py` gives Gemini no coordinates at all: it gets the wrist camera and an outside
camera every turn, and relative tools only (`move_gripper`, `try_grip`, `pull`, `release`).
`try_grip` reports whether the gripper closed on something, so a miss is information. In
simulation, with a table leg 340 mm ahead and 45 mm to the left that it was not told about,
Gemini nudged six times, gripped on the first attempt and pulled 59.4 mm. It took 10 requests
and 270,862 tokens (two images a turn), and the gripper bumped the leg on the way in, pushing
the light box back about 46 mm before the pull. Clip: `results/servo_grip_sim_clip.mp4`.

```sh
$CLIENT servo_agent.py "Grip the table leg and pull the box 60 mm toward it, then release." \
    --camera <wrist camera name> --camera <outside camera name>
```

## Using the skills in another harness

The skills are plain async functions over the RUA Python SDK; they need `hebbian-rua==0.1.8`
and `HEBBIAN_STATION_URL`, not this simulator.

| Skill | Call | File |
|---|---|---|
| Pull or push the base on a low bar | `await relocate(Inchworm(station, lease, bar_distance_meters=...), distance_mm)` | `inchworm.py` |
| Find that bar by touch | `await worm.find_bar()` | `inchworm.py` |
| Grip a post and pull | `grip_pull(station, lease, options)` | `real_test.py` |
| Pick / release a small object | `await carry.pick_at(arm, moving, [x, y, z], width)`, `carry.place_at(...)` | `carry.py` (needs `skills.py`) |
| Travel on pegs, closed loop | `await travel(worm, pegs, arm_in_cart, target, roll_axis=...)` | `base_planner.py` |
| Tool definitions for a model | `RobotToolSpec`s and handlers in `MobileTools` | `mobile_agent.py` |

Things that cost us time, in the order they will bite:

1. **RUA thinks the base is fixed.** Its "world" frame is the arm's base frame. After the base
   moves, every desk-fixed coordinate is off by the distance moved; use the skill's `moved_mm`
   or look again.
2. **"Completed" does not mean "reached".** An unreachable pose is replaced by the closest one.
   Check `preview_pose` first (a few milliseconds, moves nothing) or the move's limited flag.
3. **Leave the rest pose elbow first, then wrist.** The gripper rests on the shoulder; a direct
   move trips the tracking check. `Inchworm._approach` and `real_test.py ready` do this.
4. **Keep joint speeds at or under 0.6 rad/s**, 0.4 while pushing. The pan joint lags and trips
   near 1 rad/s.
5. **Grasp headings are measured from the pan axis**, 39 mm ahead of the frame origin, and the
   approach direction must lie in the arm's vertical plane (it has five joints). `carry.py`
   does this; `skills.py` only handles targets straight ahead.
6. **The tool point is not a finger.** The fixed finger sits 5 mm to one side; a centred
   approach pushes a 30 mm object away. `carry.py` offsets the tool.
7. **Contact comes from joint load**, read from the raw `/state` field `measured_joint_efforts`
   (percent of rated; the SDK's arm state drops it): `wrist_flex` for forward pulls, the mean of
   `shoulder_pan` or `wrist_flex` for sideways pushes. Thresholds were tuned in simulation only.
8. **After a RUA trip the arm stays where it stopped**, often still touching something. Enable
   it again and lift before the next move.
9. **The gripper's force is capped at 10 %.** An opening above 0.04 after closing means it holds
   something; never push a peg with the swinging jaw.
10. **A light base moves when bumped.** One collision rolled the 5 kg box model 148 mm. Re-find
    the anchor by touch when in doubt.
11. **Not ready:** sideways travel on a tall leg, picking from the floor, and
    `real_test.py hook-pull --tall`.

On perception: nothing here locates objects from images. In simulation `look` and
`locate_object` return ground truth; without it, `fetch_agent.py --no-ground-truth` uses a
typed-in position and subtracts the reported travel. The agent gets the wrist camera frame (and
only if `--camera` is passed), which looks down past the fingers; the judge call gets the
overview camera before and after.

## Before the real arm

What the hardening does (all tested in simulation only):

- **Effort guard.** `Inchworm.stroke` checks joint load after every 15 mm step and stops,
  lifts off and says why once any joint passes `effort_limit_percent` (default 60 % of rated);
  `relocate` reports "effort limit" and does not retry. 100 mm stroke: at 12 N it stopped after
  2 steps (wrist_flex 64 %, stand moved 10 mm); at 5 N it completed (40 %).
- **Short first stroke.** `relocate(..., first_stroke_mm=30)` probes with 30 mm and continues
  only if the fingers engaged and stayed under the limit. relocate(100): 5 N reached 97.9 mm
  (true 93.8); 12 N stopped inside the probe (true 7.7 mm).
- **Bar by touch.** `Inchworm.find_bar()` lands the closed gripper at 280 mm and drags inward in
  4 mm steps until wrist_flex load reaches 12 %. Bar at 250 / 220 mm: found 245.8 / 215.8 (it
  reads about 4 mm near), stand moved 0.2-0.3 mm. Bar at 600 mm: "no bar found". Bar at 275 mm:
  fingers land on top, reported, no drag. `test_find_bar.py`.
- **Unfold elbow first.** Swinging the wrist first swept the fingers into a bar 220 mm ahead.
- **No ground truth.** `--no-ground-truth --object-mm X Y Z --tray-mm X Y` on `fetch_agent.py`
  and `test_fetch.py`: the cube's X is reduced by each relocate's `moved_mm`. test_fetch 125:
  8 N estimate 3.8 mm off, cube 10.4 mm from the tray centre; 12 N (limit raised to 76 %)
  3.3 mm off, 19.6 mm. One Gemini run at 8 N: relocate(90), picked, 12.9 mm, judge agreed.

Still simulation-only: the cube's start position (on hardware it must be measured or come from
a pointing model), caster friction, servo torque and effort calibration, the 12 % contact
threshold, the 4-8 mm odometry over-read, and the judge's overview camera.

First real test:
1. Bottle test, arm off: tie a 0.5 L water bottle (about 5 N) to the stand on a string over the
   desk edge. Go only if 1 L or less starts the stand rolling.
2. One 30 mm pull with the effort guard at 60 %: `test_relocate.py 30 --stroke`. Hand on the
   power switch; read the peak efforts before anything longer.

## Run it

```sh
# Station + simulator (restart both for every scene change; v0.1.8 does not take a simulator back)
WHEELS_FRICTIONLOSS=8 ./restart_sim.sh
CLIENT="uv run -q --no-project --python 3.12 --with hebbian-rua[gemini]==0.1.8 python"
$CLIENT run_stroke.py 120            # one 120 mm pull, result as JSON
$CLIENT run_stroke.py 60 -100        # pull 60 mm, then push back 100 mm
python3 sweep.py && python3 table.py # the friction sweep and the table above
# Gemini agents (GEMINI_API_KEY from the environment or the untracked ../.env)
$CLIENT relocate_agent.py "Move the base 100 mm toward the bar" --camera sim_wrist
$CLIENT fetch_agent.py --camera sim_wrist   # the fetch use case, judged at the end
$CLIENT test_fetch.py 125                   # the same motions without a model
# Photo of the real stand to scene geometry (one Gemini call)
eval "$($CLIENT real2sim.py ../photos/stand.jpg)" && ./restart_sim.sh
```

`WHEELS_RECORD_DIR=frames ./restart_sim.sh` saves 1280x720 frames of the clip camera at 25 Hz.
All scene numbers are `WHEELS_*` environment variables; see `cart.py`. The Gemini model name
lives in `gemini_config.py`. `RUA_ROOT` points at the RUA checkout (default `~/rua`).

## Files

| File | What |
|---|---|
| `cart.py`, `scene.py`, `run.py` | cart (x, y, yaw with frictionloss and damping), desk, bar, ground truth, recording |
| `inchworm.py` | one stroke, the contact check from wrist load, `relocate` |
| `relocate_agent.py` | Gemini agent with tools `relocate`, `observe`, `stop`, `finish` |
| `skills.py`, `fetch_agent.py`, `test_fetch.py` | coded pick and place, the fetch agent, a no-model test |
| `judge.py` | separate Gemini call that judges a claim from before and after images |
| `real2sim.py` | Gemini estimates stand geometry from a photo |
| `sweep.py`, `table.py`, `results/` | friction sweep, table, clip |
