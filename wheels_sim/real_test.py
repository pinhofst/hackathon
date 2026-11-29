"""First tests on the REAL arm, one small step at a time.

Nothing here has run on hardware yet. Every step that moves the arm is a dry run unless
--execute is given: it prints the poses it would use, checked with RUA's preview, which
moves nothing. Run the steps in order and stop at the first surprise.

  python real_test.py state                      read-only: mode, joints, loads, tool pose
  python real_test.py ready      [--execute]     enable, unfold from rest, rise to a tucked pose
  python real_test.py grip-pull  --anchor-mm 300 --width-mm 40 [--pull-mm 30] [--execute]
        close the gripper on a fixed post straight ahead and pull the base toward it
  python real_test.py hook-pull  --anchor-mm 250 --width-mm 20 [--tall] [--pull-mm 30] [--execute]
        hook the closed gripper behind a bar (or, with --tall, a leg) and pull

Showing the grasp by hand (best when the post is not dead ahead, or is an odd shape):
  python real_test.py limp --execute             torque off: HOLD THE ARM, it will drop
  (put the open gripper around the post exactly where it should grip, and hold it there)
  python real_test.py teach                      read-only: saves that tool pose to taught_grasp.json
  python real_test.py grip-pull --taught taught_grasp.json [--pull-mm 30] [--execute]
  python real_test.py push --taught taught_grasp.json --width-mm 50 [--pull-mm 30] [--execute]
        no grasp: the closed claw touches the post's near face and extends; the base rolls back

The station is taken from HEBBIAN_STATION_URL (default http://127.0.0.1:8792). Against a real
arm the script also needs --real, so a command meant for the simulator cannot move hardware.
Distances are from the arm base's origin, straight ahead (+X), in millimetres. Heights are
above the surface the arm is mounted on. Keep a hand on the power switch.
"""

import argparse
import asyncio
import json
import math

from hebbian_rua import StationClient

import carry
import skills
import grip
from inchworm import JOINTS, Inchworm, StrokeGeometry, read_cart, read_raw_state, relocate


def say(label: str, value) -> None:
    print(f"{label}: {json.dumps(value) if not isinstance(value, str) else value}", flush=True)


async def station_kind(station) -> tuple[str, bool]:
    state = await station.state()
    robot = getattr(state, "robot", "") or ""
    # Only the station's own name decides this. A leftover simulator file on disk must never
    # make a real station look simulated.
    return robot, "mujoco" in robot


async def loads() -> dict[str, float]:
    arm = await asyncio.to_thread(read_raw_state)
    efforts = arm.get("measured_joint_efforts") or []
    return {name: round(abs(value), 1) for name, value in zip(JOINTS, efforts)}


async def show_state(station) -> None:
    arm = await station.arm("arm").state()
    say("mode", str(arm.mode))
    say("fault", str(arm.fault))
    raw = await asyncio.to_thread(read_raw_state)
    # After a fault or a disable the real station may wait for `hebbian-rua approve-recovery arm`.
    say("recovery_issue", str(raw.get("recovery_issue")))
    say("interlocks", str(raw.get("interlocks")))
    say("joints_degrees", [round(math.degrees(v), 1) for v in arm.measured_joints])
    say("joint_loads_percent", await loads())
    if arm.tool is not None:
        say("tool_mm", [round(v * 1000) for v in arm.tool.position])
    say("gripper_opening", arm.gripper_opening)


async def ready(station, lease, options) -> bool:
    """Enable, unfold from the rest pose (elbow first, then wrist) and rise to a tucked pose."""
    arm, moving = station.arm("arm"), lease.arm("arm")
    worm = Inchworm(station, lease)
    tucked = await worm._hook_joints(worm.geometry.nearest_tool_meters)
    target = [tucked[0], tucked[1] - 0.25, *tucked[2:]]
    say("ready pose joints (degrees)", [round(math.degrees(v), 1) for v in target])
    if not options.execute:
        say("dry run", "nothing moved; add --execute")
        return False
    await worm.ensure_enabled()
    now = list((await arm.state()).measured_joints)
    stages = []
    if now[1] < -1.4:
        stages += [[now[0], max(now[1], -1.74), min(now[2], 1.2), now[3], now[4]],
                   [now[0], max(now[1], -1.74), min(now[2], 1.2), 0.6, now[4]]]
    for joints in (*stages, target):
        moved = await moving.move_to_joints(joints, max_joint_speed=options.speed)
        say("move", {"completed": moved.completed, "detail": moved.detail, "loads_percent": await loads()})
        if not moved.completed:
            return False
    return True


async def teach(station, options) -> None:
    """Read-only: save where the tool is now, as the grasp to repeat."""
    arm = await station.arm("arm").state()
    if arm.tool is None:
        say("teach", "no tool pose available")
        return
    taught = {"position": [round(v, 4) for v in arm.tool.position], "quaternion": [round(v, 5) for v in arm.tool.quaternion]}
    with open(options.taught or "taught_grasp.json", "w") as handle:
        json.dump(taught, handle)
    approach = grip.approach_of(taught["quaternion"])
    say("taught", {"tool_mm": [round(v * 1000) for v in taught["position"]],
                   "jaws_point_along": [round(v, 2) for v in approach],
                   "gripper_opening": arm.gripper_opening, "saved_to": options.taught or "taught_grasp.json"})


async def grip_pull_taught(station, lease, options) -> None:
    arm, moving = station.arm("arm"), lease.arm("arm")
    with open(options.taught) as handle:
        taught = json.load(handle)
    approach = grip.approach_of(taught["quaternion"])
    say("plan", {"grasp_mm": [round(v * 1000) for v in taught["position"]],
                 "pre_grasp_mm": [round(v * 1000) for v in skills._back(taught["position"], approach)],
                 "jaws_point_along": [round(v, 2) for v in approach], "pull_mm": options.pull_mm})
    if not options.execute:
        say("dry run", "nothing moved; add --execute")
        return
    await Inchworm(station, lease).ensure_enabled()
    if options.toward_post:
        report = await grip.grip_relocate(arm, moving, taught["position"][0], options.pull_mm, speed=options.speed,
                                          effort_limit=options.effort_limit, taught=taught)
    else:
        # Default: roll along the wheels and let the gripper turn about the post.
        report = await grip.grip_roll(arm, moving, taught, options.pull_mm, speed=options.speed,
                                      wheel_angle=math.radians(options.wheel_angle_deg), effort_limit=options.effort_limit)
    say("grip-pull", report)


async def push(station, lease, options) -> None:
    """Closed fingertips against the post's near face, then extend: the base rolls back. No grasp."""
    from hebbian_rua.client.contract.station_api import QuaternionOrientation

    arm, moving = station.arm("arm"), lease.arm("arm")
    if options.taught:
        with open(options.taught) as handle:
            taught = json.load(handle)
    else:
        # No grasp shown by hand: plan the pose for a post straight ahead at --anchor-mm (preview only).
        carry.TILTS_DEGREES = (60, 50, 70, 40)
        found, shortfall = await carry._plan(arm, [options.anchor_mm / 1000, 0.0, options.height_mm / 1000], 0.0, skills.RETREAT_METERS)
        if found is None:
            say("push", f"a post {options.anchor_mm:.0f} mm ahead is out of reach by {shortfall:.0f} mm")
            return
        _, tool, orientation, _ = found
        pose = (await arm.preview_pose(tool, orientation)).outcome.pose
        taught = {"position": list(pose.position), "quaternion": list(pose.quaternion)}
        say("planned from measurement", {"post_centre_ahead_mm": options.anchor_mm, "height_mm": options.height_mm})
    approach = grip.approach_of(taught["quaternion"])
    say("plan", {"post_at_tool_mm": [round(v * 1000) for v in taught["position"]], "post_width_mm": options.width_mm,
                 "push_mm": options.pull_mm, "note": "the claw closes first, then touches the near face and extends"})
    if not options.execute:
        say("dry run", "nothing moved; add --execute")
        return
    await Inchworm(station, lease).ensure_enabled()
    report = await grip.push_post(arm, moving, list(taught["position"]), QuaternionOrientation(quaternion=list(taught["quaternion"])),
                                  approach, options.pull_mm, width=options.width_mm / 1000, speed=options.speed,
                                  effort_limit=options.effort_limit)
    say("push", report)


async def grip_pull(station, lease, options) -> None:
    if options.taught:
        await grip_pull_taught(station, lease, options)
        return
    arm, moving = station.arm("arm"), lease.arm("arm")
    width = options.width_mm / 1000
    post = [options.anchor_mm / 1000, 0.0, options.height_mm / 1000]
    carry.TILTS_DEGREES = (60, 50, 70, 40)
    found, shortfall = await carry._plan(arm, post, width, skills.RETREAT_METERS)
    if found is None:
        say("plan", {"reachable": False, "shortfall_mm": round(shortfall, 1)})
        return
    tilt, tool, orientation, approach = found
    say("plan", {"tilt_from_vertical_degrees": tilt,
                 "pre_grasp_mm": [round(v * 1000) for v in skills._back(tool, approach)],
                 "grasp_mm": [round(v * 1000) for v in tool],
                 "pull_to_mm": [round((tool[0] - options.pull_mm / 1000) * 1000), round(tool[1] * 1000), round(tool[2] * 1000)]})
    if not options.execute:
        say("dry run", "nothing moved; add --execute")
        return
    if not await ready(station, lease, options):
        return
    await moving.set_gripper(1.0)
    for position in (skills._back(tool, approach), tool):
        moved = await moving.move_to_pose(position, orientation, max_joint_speed=options.speed)
        say("approach", {"completed": moved.completed, "detail": moved.detail, "loads_percent": await loads()})
        if not moved.completed:
            return
    closed = await moving.set_gripper(0.0)
    opening = (await arm.state()).gripper_opening or 0.0
    say("grip", {"gripper_close": str(closed.outcome), "opening": round(opening, 3), "holding_something": opening > 0.04})
    start = list((await arm.state()).tool.position)
    if opening > 0.04:
        steps = max(1, math.ceil(options.pull_mm / 10))
        for index in range(1, steps + 1):
            target = [start[0] - options.pull_mm / 1000 * index / steps, start[1], start[2]]
            moved = await moving.move_to_pose(target, orientation, max_joint_speed=options.speed)
            now_loads = await loads()
            here = (await arm.state()).tool.position
            say("pull step", {"step": index, "completed": moved.completed, "tool_travel_mm": round((start[0] - here[0]) * 1000, 1),
                              "loads_percent": now_loads, "detail": moved.detail})
            if not moved.completed or max(now_loads.values(), default=0.0) > options.effort_limit:
                say("stopped", "a move did not complete or a joint passed the effort limit")
                break
    say("simulator ground truth", read_cart() and {k: round(read_cart()[k] * 1000, 1) for k in ("x", "y")})
    await moving.set_gripper(1.0)
    here = list((await arm.state()).tool.position)
    await moving.move_to_pose(skills._back(here, approach), orientation, max_joint_speed=options.speed)
    say("done", "gripper open and backed off; measure how far the base moved")


async def hook_pull(station, lease, options) -> None:
    geometry = StrokeGeometry(contact_offset_meters=0.012 + options.width_mm / 2000,
                              hook_height_meters=options.height_mm / 1000,
                              side_entry_meters=0.11 if options.tall else 0.0,
                              drag_joint_speed=min(0.4, options.speed), transit_joint_speed=options.speed)
    worm = Inchworm(station, lease, bar_distance_meters=options.anchor_mm / 1000, geometry=geometry,
                    effort_limit_percent=options.effort_limit)
    say("plan", {"anchor_mm": options.anchor_mm, "available_pull_mm": round(worm.available_mm("pull"), 1),
                 "hook_height_mm": options.height_mm, "side_entry": bool(options.tall)})
    if worm.available_mm("pull") <= 0:
        say("plan", "the anchor is outside the hook window (about 140-285 mm for the tool)")
        return
    if not options.execute:
        say("dry run", "nothing moved; add --execute")
        return
    report = await relocate(worm, options.pull_mm, first_stroke_mm=min(30.0, options.pull_mm))
    say("relocate", {key: value for key, value in report.items() if key != "stroke_details"})


async def main(options) -> None:
    async with StationClient() as station:
        robot, simulated = await station_kind(station)
        say("station", {"robot": robot, "simulated": simulated})
        if not simulated and not options.real:
            say("refused", "this looks like a real arm; add --real when you mean it")
            return
        if options.step == "state":
            await show_state(station)
            return
        if options.step == "teach":
            await teach(station, options)
            return
        if options.step == "limp":
            say("limp", "this turns the motors off; the arm will drop unless someone holds it")
            if options.execute:
                say("disable", str((await station.arm("arm").disable()).outcome))
            else:
                say("dry run", "nothing changed; add --execute")
            return
        async with station.holding_lease(f"real test: {options.step}") as lease:
            step = {"ready": ready, "grip-pull": grip_pull, "hook-pull": hook_pull, "push": push}[options.step]
            await step(station, lease, options)
        await show_state(station)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("step", choices=("state", "limp", "teach", "ready", "push", "grip-pull", "hook-pull"))
    parser.add_argument("--taught", default=None, help="file with a grasp shown by hand (written by teach)")
    parser.add_argument("--wheel-angle-deg", type=float, default=0.0,
                        help="direction the wheels roll, in the arm's frame (0 = the arm faces along them, + is to its left)")
    parser.add_argument("--toward-post", action="store_true",
                        help="taught grip-pull: pull straight toward the post instead of along the wheels (only for a post dead ahead)")
    parser.add_argument("--real", action="store_true", help="allow a station that is not the simulator")
    parser.add_argument("--execute", action="store_true", help="actually move; without it the step is a dry run")
    parser.add_argument("--anchor-mm", type=float, default=300.0, help="anchor centre ahead of the arm base")
    parser.add_argument("--width-mm", type=float, default=40.0, help="anchor width along the pull direction")
    parser.add_argument("--height-mm", type=float, default=None, help="grip or hook height above the mounting surface")
    parser.add_argument("--pull-mm", type=float, default=30.0)
    parser.add_argument("--tall", action="store_true",
                        help="hook-pull: the anchor is too tall to swing over (a leg). Unreliable in "
                             "simulation: it turned a light box 5 degrees; prefer grip-pull on a leg")
    parser.add_argument("--speed", type=float, default=0.3, help="joint speed limit, rad/s")
    parser.add_argument("--effort-limit", type=float, default=60.0, help="stop when a joint passes this load, percent")
    options = parser.parse_args()
    if options.height_mm is None:
        options.height_mm = 60.0 if options.step == "grip-pull" else 50.0
    asyncio.run(main(options))
