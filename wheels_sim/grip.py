"""Move the base by gripping a fixed post: works both ways without letting go.

The gripper closes on a post straight ahead (a table leg), then the tool moves toward or
away from the arm base while the post stays put, so the base rolls the other way. Travel
is checked from joint state: how far the tool moved while the gripper still held the post.
"""

import asyncio
import math

import carry
import skills
from inchworm import JOINTS, read_cart, read_raw_state

STEP_METERS = 0.010
# A closed gripper reads about 0; on a 40 mm post it stops near 0.31.
HOLDING_OPENING = 0.04
GRIP_TILTS_DEGREES = (60, 50, 70, 40)


async def _loads() -> dict[str, float]:
    arm = await asyncio.to_thread(read_raw_state)
    efforts = arm.get("measured_joint_efforts") or []
    return {name: round(abs(value), 1) for name, value in zip(JOINTS, efforts)}


async def _unfold(arm, moving, speed: float) -> str | None:
    """Leave the rest pose elbow first, then wrist; no-op when already unfolded."""
    now = list((await arm.state()).measured_joints)
    if now[1] >= -1.4:
        return None
    for joints in ([now[0], max(now[1], -1.74), min(now[2], 1.2), now[3], now[4]],
                   [now[0], max(now[1], -1.74), min(now[2], 1.2), 0.6, now[4]]):
        moved = await moving.move_to_joints(joints, max_joint_speed=speed)
        if not moved.completed:
            return moved.detail
    return None


async def grip_relocate(arm, moving, post_distance: float, distance_mm: float, *, width: float = 0.04,
                        height: float = 0.06, speed: float = 0.3, effort_limit: float = 60.0,
                        release: bool = True) -> dict:
    """Grip a post post_distance metres straight ahead and move the base by distance_mm.

    Positive pulls the base toward the post, negative pushes it away. Returns moved_mm from
    joint state, the post's new distance, and why it stopped. Nothing moves if the grasp or
    the far end of the stroke is out of reach.
    """
    post = [post_distance, 0.0, height]
    saved, carry.TILTS_DEGREES = carry.TILTS_DEGREES, GRIP_TILTS_DEGREES
    try:
        found, shortfall = await carry._plan(arm, post, width, skills.RETREAT_METERS)
    finally:
        carry.TILTS_DEGREES = saved
    report: dict = {"requested_mm": distance_mm, "moved_mm": 0.0, "post_distance_mm": round(post_distance * 1000, 1),
                    "verified_by": "joint state: tool travel while the gripper still held the post"}
    if found is None:
        return {**report, "reached": False, "stopped_because": f"the post is out of reach by {shortfall:.0f} mm"}
    tilt, tool, orientation, approach = found
    end = [tool[0] - distance_mm / 1000, tool[1], tool[2]]
    if await skills._error_mm(arm, end, orientation) > 3.0:
        return {**report, "reached": False,
                "stopped_because": "the far end of that stroke is out of reach; ask for a shorter move"}
    before = read_cart()
    if (problem := await _unfold(arm, moving, speed)):
        return {**report, "reached": False, "stopped_because": f"could not leave the rest pose: {problem}"}
    await moving.set_gripper(1.0)
    for position in (skills._back(tool, approach), tool):
        moved = await moving.move_to_pose(position, orientation, max_joint_speed=speed)
        if not moved.completed:
            return {**report, "reached": False, "stopped_because": f"approach stopped: {moved.detail}"}
    await moving.set_gripper(0.0)
    if ((await arm.state()).gripper_opening or 0.0) <= HOLDING_OPENING:
        await moving.set_gripper(1.0)
        await moving.move_to_pose(skills._back(tool, approach), orientation, max_joint_speed=speed)
        return {**report, "reached": False, "stopped_because": "the gripper closed on nothing: no post there"}
    start = list((await arm.state()).tool.position)
    steps = max(1, math.ceil(abs(distance_mm) / 1000 / STEP_METERS))
    reason, peak = "reached the requested distance", 0.0
    for index in range(1, steps + 1):
        target = [start[0] - distance_mm / 1000 * index / steps, start[1], start[2]]
        moved = await moving.move_to_pose(target, orientation, max_joint_speed=speed)
        loads = await _loads()
        peak = max(peak, max(loads.values(), default=0.0))
        if not moved.completed:
            reason = f"RUA stopped the move: {moved.detail}"
            break
        if max(loads.values(), default=0.0) > effort_limit:
            worst = max(loads, key=loads.get)
            reason = f"effort limit: {worst} at {loads[worst]:.0f} % of rated"
            break
    state = await arm.state()
    held = (state.gripper_opening or 0.0) > HOLDING_OPENING
    travel = (start[0] - state.tool.position[0]) * 1000 if held else 0.0
    if not held:
        reason = "the post slipped out of the gripper"
    report.update(moved_mm=round(travel, 1), post_distance_mm=round((post_distance - travel / 1000) * 1000, 1),
                  reached=abs(travel - distance_mm) <= 8.0, stopped_because=reason,
                  peak_joint_effort_percent=round(peak, 1), tilt_degrees=tilt, still_gripping=not release and held)
    after = read_cart()
    if before and after:
        report["simulator_ground_truth_mm"] = round((after["x"] - before["x"]) * 1000, 1)
    if release:
        await moving.set_gripper(1.0)
        here = list((await arm.state()).tool.position)
        await moving.move_to_pose(skills._back(here, approach), orientation, max_joint_speed=speed)
    return report
