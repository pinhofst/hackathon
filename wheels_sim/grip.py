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


def approach_of(quaternion: list[float]) -> list[float]:
    """The direction the jaws point along (the tool frame's +Z) for a tool quaternion [x, y, z, w]."""
    x, y, z, w = quaternion
    return [2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)]


async def grip_relocate(arm, moving, post_distance: float, distance_mm: float, *, width: float = 0.04,
                        height: float = 0.06, speed: float = 0.3, effort_limit: float = 60.0,
                        release: bool = True, taught: dict | None = None) -> dict:
    """Grip a post post_distance metres straight ahead and move the base by distance_mm.

    Positive pulls the base toward the post, negative pushes it away. Returns moved_mm from
    joint state, the post's new distance, and why it stopped. Nothing moves if the grasp or
    the far end of the stroke is out of reach.
    """
    report: dict = {"requested_mm": distance_mm, "moved_mm": 0.0, "post_distance_mm": round(post_distance * 1000, 1),
                    "verified_by": "joint state: tool travel while the gripper still held the post"}
    if taught is not None:
        # A grasp shown by hand: use that tool pose exactly, whatever the post's shape or angle.
        from hebbian_rua.client.contract.station_api import QuaternionOrientation

        tool, tilt = list(taught["position"]), None
        orientation = QuaternionOrientation(quaternion=list(taught["quaternion"]))
        approach = approach_of(taught["quaternion"])
        if await skills._error_mm(arm, skills._back(tool, approach), orientation) > 5.0:
            return {**report, "reached": False, "stopped_because": "the taught grasp cannot be approached from behind"}
    else:
        post = [post_distance, 0.0, height]
        saved, carry.TILTS_DEGREES = carry.TILTS_DEGREES, GRIP_TILTS_DEGREES
        try:
            found, shortfall = await carry._plan(arm, post, width, skills.RETREAT_METERS)
        finally:
            carry.TILTS_DEGREES = saved
        if found is None:
            return {**report, "reached": False, "stopped_because": f"the post is out of reach by {shortfall:.0f} mm"}
        tilt, tool, orientation, approach = found
    # Pull along the line from the pan axis through the tool: the arm works in a vertical plane
    # through that axis, so only along it can the gripper keep its direction while it moves.
    heading = math.atan2(tool[1], tool[0] - carry.PAN_AXIS_X)
    along = (math.cos(heading), math.sin(heading))
    end = [tool[0] - along[0] * distance_mm / 1000, tool[1] - along[1] * distance_mm / 1000, tool[2]]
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
        travel_now = distance_mm / 1000 * index / steps
        target = [start[0] - along[0] * travel_now, start[1] - along[1] * travel_now, start[2]]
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
    here = state.tool.position
    travel = ((start[0] - here[0]) * along[0] + (start[1] - here[1]) * along[1]) * 1000 if held else 0.0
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


# How far from the pan axis a pick is comfortable, and how near a gripped post may come.
COMFORT_REACH_METERS = 0.33
NEAREST_POST_METERS = 0.25


def travel_to_reach(target: list[float], post_distance: float) -> float:
    """How far to pull the base (mm, along +X) so target comes within comfortable reach.

    Zero when it already is. Limited by how near the gripped post may come.
    """
    ahead = target[0] - carry.PAN_AXIS_X
    reach_ahead = math.sqrt(max(COMFORT_REACH_METERS ** 2 - target[1] ** 2, 0.0))
    needed = max(0.0, ahead - reach_ahead)
    return round(min(needed, max(0.0, post_distance - NEAREST_POST_METERS)) * 1000, 1)


async def place_clear(arm, moving, tucked: list[float], target: list[float], width: float = 0.03,
                      speed: float = 0.6) -> dict:
    """Release a held object at target, tucking the arm in before it turns.

    With a tall post just ahead, swinging an extended arm across the front hits it; the
    arm first folds to a high tucked pose, turns there, then reaches out to the target.
    """
    found, shortfall = await carry._plan(arm, target, width, skills.PLACE_RETREAT_METERS)
    if found is None:
        return {"reachable": False, "shortfall_mm": round(shortfall, 1), "moved": False}
    tilt, tool, orientation, approach = found
    above = skills._back(tool, approach, skills.PLACE_RETREAT_METERS)
    pan = (await arm.preview_pose(above, orientation)).outcome.pose.joints[0]
    if (problem := await _unfold(arm, moving, speed)):
        return {"reachable": True, "problem": f"could not leave the rest pose: {problem}"}
    now = list((await arm.state()).measured_joints)
    high = [tucked[0], tucked[1] - 0.35, *tucked[2:]]
    for joints in ([now[0], *high[1:]], [pan, *high[1:]]):
        moved = await moving.move_to_joints(joints, max_joint_speed=speed)
        if not moved.completed:
            return {"reachable": True, "released": False, "problem": moved.detail}
    for position, pace in ((above, speed), (tool, 0.4)):
        moved = await moving.move_to_pose(position, orientation, max_joint_speed=pace)
        if not moved.completed:
            return {"reachable": True, "released": False, "problem": moved.detail}
    held = ((await arm.state()).gripper_opening or 0.0) > HOLDING_OPENING
    await moving.set_gripper(1.0)
    await moving.move_to_pose(above, orientation, max_joint_speed=0.4)
    return {"reachable": True, "released": True, "was_holding_at_release": held, "tilt_degrees": tilt}


async def pick_clear(arm, moving, tucked: list[float], target: list[float], width: float = 0.03,
                     speed: float = 0.6) -> dict:
    """Grasp an object at target, tucking the arm in before it turns toward it (see place_clear)."""
    found, shortfall = await carry._plan(arm, target, width, skills.RETREAT_METERS)
    if found is None:
        return {"reachable": False, "shortfall_mm": round(shortfall, 1), "moved": False}
    tilt, tool, orientation, approach = found
    pan = (await arm.preview_pose(skills._back(tool, approach), orientation)).outcome.pose.joints[0]
    if (problem := await _unfold(arm, moving, speed)):
        return {"reachable": True, "problem": f"could not leave the rest pose: {problem}"}
    now = list((await arm.state()).measured_joints)
    high = [tucked[0], tucked[1] - 0.35, *tucked[2:]]
    for joints in ([now[0], *high[1:]], [pan, *high[1:]]):
        moved = await moving.move_to_joints(joints, max_joint_speed=speed)
        if not moved.completed:
            return {"reachable": True, "holding": False, "problem": moved.detail}
    plan = skills.GraspPlan(tilt, tool, orientation, approach, tool, orientation, approach)
    # Open only as wide as the object needs: a fully open jaw dips below the tool at shallow
    # tilts and brushes the surface, which is enough to push a light base away.
    opening = min(1.0, max(0.3, (width * 1000 + 6) / 70))
    return {"reachable": True, **await skills.pick(arm, moving, plan, opening)}


def _post_from_tool(tool: tuple[float, float], width: float) -> tuple[float, float]:
    """Invert carry._pose: where the gripped post's centre is, given the tool point."""
    side = width / 2 + skills.FINGER_CLEARANCE_METERS - skills.FIXED_FINGER_OFFSET_METERS
    heading = math.atan2(tool[1], tool[0] - carry.PAN_AXIS_X)
    return (tool[0] + math.sin(heading) * side, tool[1] - math.cos(heading) * side)


async def grip_slide(arm, moving, post: tuple[float, float], distance_mm: float, *, width: float = 0.04,
                     height: float = 0.06, speed: float = 0.3, effort_limit: float = 60.0) -> dict:
    """Grip a post ahead and roll the base sideways past it: for wheels that run along the arm's Y.

    Positive moves the base to the arm's left. The post stays put, so in the arm's frame it
    moves the other way; the gripper is re-posed around it at every step, turning about the
    post as it goes, because a five-joint arm cannot slide sideways and keep its direction.
    """
    report: dict = {"requested_mm": distance_mm, "moved_mm": 0.0,
                    "verified_by": "joint state: where the gripped post is in the arm frame"}
    saved, carry.TILTS_DEGREES = carry.TILTS_DEGREES, GRIP_TILTS_DEGREES
    try:
        found, shortfall = await carry._plan(arm, [post[0], post[1], height], width, skills.RETREAT_METERS)
    finally:
        carry.TILTS_DEGREES = saved
    if found is None:
        return {**report, "reached": False, "stopped_because": f"the post is out of reach by {shortfall:.0f} mm"}
    tilt, tool, orientation, approach = found

    def pose_at(travel: float):
        return carry._pose([post[0], post[1] - travel, height], width, tilt)

    end_tool, end_orientation, _ = pose_at(distance_mm / 1000)
    if await skills._error_mm(arm, end_tool, end_orientation) > 3.0:
        return {**report, "reached": False,
                "stopped_because": "the far end of that slide is out of reach; ask for a shorter move"}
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
        return {**report, "reached": False, "stopped_because": "the gripper closed on nothing: no post there"}
    steps = max(1, math.ceil(abs(distance_mm) / 1000 / STEP_METERS))
    reason, peak, last_approach, last_orientation = "reached the requested distance", 0.0, approach, orientation
    for index in range(1, steps + 1):
        step_tool, last_orientation, last_approach = pose_at(distance_mm / 1000 * index / steps)
        moved = await moving.move_to_pose(step_tool, last_orientation, max_joint_speed=speed)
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
    post_now = _post_from_tool((state.tool.position[0], state.tool.position[1]), width)
    travel = (post[1] - post_now[1]) * 1000 if held else 0.0
    if not held:
        reason = "the post slipped out of the gripper"
    report.update(moved_mm=round(travel, 1), post_now_mm=[round(post_now[0] * 1000, 1), round(post_now[1] * 1000, 1)],
                  reached=abs(travel - distance_mm) <= 8.0, stopped_because=reason,
                  peak_joint_effort_percent=round(peak, 1), tilt_degrees=tilt)
    after = read_cart()
    if before and after:
        report["simulator_ground_truth_mm"] = {"sideways": round((after["y"] - before["y"]) * 1000, 1),
                                               "fore_aft": round((after["x"] - before["x"]) * 1000, 1),
                                               "yaw_degrees": round(math.degrees(after["yaw"] - before["yaw"]), 2)}
    await moving.set_gripper(1.0)
    here = list((await arm.state()).tool.position)
    await moving.move_to_pose(skills._back(here, last_approach), last_orientation, max_joint_speed=speed)
    return report


# For wheels along the arm's Y: a target is comfortable within this far to either side, and
# the gripped post may sit this far to either side of straight ahead.
COMFORT_SIDE_METERS = 0.20
POST_SIDE_LIMIT_METERS = 0.15


def slide_to_reach(target: list[float], post: tuple[float, float]) -> float:
    """How far to roll the base sideways (mm, + is left) so target comes within comfortable reach."""
    y = target[1]
    needed = y - math.copysign(COMFORT_SIDE_METERS, y) if abs(y) > COMFORT_SIDE_METERS + 0.01 else 0.0
    # After the slide the post is at post_y - needed; keep it inside the grip's window.
    needed = min(max(needed, post[1] - POST_SIDE_LIMIT_METERS), post[1] + POST_SIDE_LIMIT_METERS)
    return round(needed * 1000, 1)


async def push_post(arm, moving, tool_at_post: list[float], orientation, approach: list[float], distance_mm: float, *,
                    width: float = 0.04, speed: float = 0.3, effort_limit: float = 60.0) -> dict:
    """Push the base away from a post with the closed fingertips: no grasp needed.

    tool_at_post is where the tool point would be with the post between the fingers (a taught
    grasp, say). The closed gripper comes to 30 mm short of the post's near face, then advances
    along the arm's own plane; once it touches, the post stays and the base rolls back.
    """
    heading = math.atan2(tool_at_post[1], tool_at_post[0] - carry.PAN_AXIS_X)
    along = (math.cos(heading), math.sin(heading))
    face = [tool_at_post[0] - along[0] * (width / 2 + 0.005), tool_at_post[1] - along[1] * (width / 2 + 0.005), tool_at_post[2]]
    start = [face[0] - along[0] * 0.03, face[1] - along[1] * 0.03, face[2]]
    report: dict = {"requested_mm": distance_mm, "verified_by": "joint state: tool travel past the post's near face"}
    if await skills._error_mm(arm, skills._back(start, approach, 0.03), orientation) > 5.0:
        return {**report, "pushed_mm": 0.0, "stopped_because": "the start of the push is out of reach"}
    before = read_cart()
    if (problem := await _unfold(arm, moving, speed)):
        return {**report, "pushed_mm": 0.0, "stopped_because": f"could not leave the rest pose: {problem}"}
    await moving.set_gripper(0.0)
    for position in (skills._back(start, approach, 0.03), start):
        moved = await moving.move_to_pose(position, orientation, max_joint_speed=speed)
        if not moved.completed:
            return {**report, "pushed_mm": 0.0, "stopped_because": f"approach stopped: {moved.detail}"}
    total = 0.03 + distance_mm / 1000
    steps = max(1, math.ceil(total / STEP_METERS))
    reason, peak = "reached the requested distance", 0.0
    for index in range(1, steps + 1):
        target = [start[0] + along[0] * total * index / steps, start[1] + along[1] * total * index / steps, start[2]]
        moved = await moving.move_to_pose(target, orientation, max_joint_speed=speed)
        loads = await _loads()
        peak = max(peak, max(loads.values(), default=0.0))
        if not moved.completed and "short" not in (moved.detail or ""):
            reason = f"RUA stopped the move: {moved.detail}"
            break
        if max(loads.values(), default=0.0) > effort_limit:
            worst = max(loads, key=loads.get)
            reason = f"effort limit: {worst} at {loads[worst]:.0f} % of rated"
            break
    here = (await arm.state()).tool.position
    past_face = ((here[0] - face[0]) * along[0] + (here[1] - face[1]) * along[1]) * 1000
    report.update(pushed_mm=round(max(0.0, past_face), 1), stopped_because=reason, peak_joint_effort_percent=round(peak, 1))
    after = read_cart()
    if before and after:
        report["simulator_ground_truth_mm"] = {"along_x": round((after["x"] - before["x"]) * 1000, 1),
                                               "along_y": round((after["y"] - before["y"]) * 1000, 1),
                                               "yaw_degrees": round(math.degrees(after["yaw"] - before["yaw"]), 2)}
    await moving.move_to_pose(skills._back(list(here), approach, 0.03), orientation, max_joint_speed=speed)
    return report


def _turn_about_vertical(quaternion: list[float], angle: float) -> list[float]:
    """Rotate a tool quaternion [x, y, z, w] by angle about the vertical axis."""
    x, y, z, w = quaternion
    s_, c_ = math.sin(angle / 2), math.cos(angle / 2)
    return [c_ * x - s_ * y, c_ * y + s_ * x, c_ * z + s_ * w, c_ * w - s_ * z]


async def grip_roll(arm, moving, taught: dict, distance_mm: float, *, wheel_angle: float = 0.0,
                    speed: float = 0.3, effort_limit: float = 60.0) -> dict:
    """Grip a post from a taught pose and roll the base along its wheels, wherever the post is.

    The base can only roll along its wheels (wheel_angle, radians, in the arm's frame; 0 when
    the arm faces along them). The post stays put, so in the arm's frame it moves straight back
    along that line while the gripper turns about it. Pulling straight toward a post that is off
    to one side fights the wheels and the post slides out of the jaws; this does not.
    Positive distance moves the base forward along the wheels.
    """
    from hebbian_rua.client.contract.station_api import QuaternionOrientation

    start, q0 = list(taught["position"]), list(taught["quaternion"])
    wheels = (math.cos(wheel_angle), math.sin(wheel_angle))
    heading0 = math.atan2(start[1], start[0] - carry.PAN_AXIS_X)

    def pose_at(travel: float):
        tool = [start[0] - wheels[0] * travel, start[1] - wheels[1] * travel, start[2]]
        turn = math.atan2(tool[1], tool[0] - carry.PAN_AXIS_X) - heading0
        return tool, QuaternionOrientation(quaternion=_turn_about_vertical(q0, turn))

    report: dict = {"requested_mm": distance_mm, "moved_mm": 0.0,
                    "verified_by": "joint state: tool travel along the wheels while the gripper still held the post"}
    approach = approach_of(q0)
    orientation = QuaternionOrientation(quaternion=q0)
    end_tool, end_orientation = pose_at(distance_mm / 1000)
    if await skills._error_mm(arm, end_tool, end_orientation) > 4.0:
        return {**report, "reached": False, "stopped_because": "the far end of that move is out of reach; ask for a shorter one"}
    before = read_cart()
    if (problem := await _unfold(arm, moving, speed)):
        return {**report, "reached": False, "stopped_because": f"could not leave the rest pose: {problem}"}
    await moving.set_gripper(1.0)
    for position in (skills._back(start, approach), start):
        moved = await moving.move_to_pose(position, orientation, max_joint_speed=speed)
        if not moved.completed:
            return {**report, "reached": False, "stopped_because": f"approach stopped: {moved.detail}"}
    await moving.set_gripper(0.0)
    if ((await arm.state()).gripper_opening or 0.0) <= HOLDING_OPENING:
        await moving.set_gripper(1.0)
        await moving.move_to_pose(skills._back(start, approach), orientation, max_joint_speed=speed)
        return {**report, "reached": False, "stopped_because": "the gripper closed on nothing: no post there"}
    gripped = list((await arm.state()).tool.position)
    steps = max(1, math.ceil(abs(distance_mm) / 1000 / STEP_METERS))
    reason, peak, last_orientation = "reached the requested distance", 0.0, orientation
    for index in range(1, steps + 1):
        tool, last_orientation = pose_at(distance_mm / 1000 * index / steps)
        moved = await moving.move_to_pose(tool, last_orientation, max_joint_speed=speed)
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
    here = state.tool.position
    travel = ((gripped[0] - here[0]) * wheels[0] + (gripped[1] - here[1]) * wheels[1]) * 1000 if held else 0.0
    if not held:
        reason = "the post slipped out of the gripper"
    report.update(moved_mm=round(travel, 1), reached=abs(travel - distance_mm) <= 8.0, stopped_because=reason,
                  peak_joint_effort_percent=round(peak, 1))
    after = read_cart()
    if before and after:
        report["simulator_ground_truth_mm"] = {"along_wheels": round((after["x"] - before["x"]) * 1000, 1),
                                               "across": round((after["y"] - before["y"]) * 1000, 1),
                                               "yaw_degrees": round(math.degrees(after["yaw"] - before["yaw"]), 2)}
    await moving.set_gripper(1.0)
    here = list((await arm.state()).tool.position)
    quaternion = list((await arm.state()).tool.quaternion)
    await moving.move_to_pose(skills._back(here, approach_of(quaternion)), last_orientation, max_joint_speed=speed)
    return report
