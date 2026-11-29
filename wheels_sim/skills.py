"""Coded pick and place skills for a small cube, in the arm's own frame.

Gemini chooses when to call them and with which target; the grasp details live here:
the approach tilt, the fixed finger's offset from the tool point, the done checks.
"""

import math
from dataclasses import dataclass

from hebbian_rua.client.contract.station_api import GraspOrientation, PreviewRefused

# The fixed finger's inner face sits 5 mm to one side of the tool point and does not move.
# Shift the tool sideways so that face clears the block, and let the swinging jaw close on it.
FIXED_FINGER_OFFSET_METERS = 0.005
FINGER_CLEARANCE_METERS = 0.006
# Approach tilts from straight down, tried in order. Far targets need a forward tilt; the
# tray beside the base is reached straight down, so the cube is released turned in the hand
# and settles flat from a couple of centimetres.
GRASP_TILTS_DEGREES = (30, 40, 50, 60)
PLACE_TILTS_DEGREES = (0, 20)
RELEASE_HEIGHT_METERS = 0.04
PLACE_RETREAT_METERS = 0.04
RETREAT_METERS = 0.07
SLOW, TRANSIT = 0.4, 0.6  # joint speeds, rad/s
CARRY_LIFT_RADIANS = 0.5
# A gripper that closed past this opening holds nothing 30 mm wide.
HOLDING_OPENING = 0.04


@dataclass(frozen=True)
class GraspPlan:
    tilt_degrees: float
    grasp: list[float]
    grasp_orientation: GraspOrientation
    grasp_approach: list[float]
    place: list[float]
    place_orientation: GraspOrientation
    place_approach: list[float]


def _pose(target: list[float], width: float, tilt_degrees: float) -> tuple[list[float], GraspOrientation, list[float]]:
    """Tool position, orientation and unit approach for gripping a block centred at target."""
    # The arm works in a vertical plane through its pan axis, so the approach heading must be
    # the heading of the tool point itself, which sits to one side of the block.
    side = width / 2 + FINGER_CLEARANCE_METERS - FIXED_FINGER_OFFSET_METERS
    heading = math.atan2(target[1], target[0])
    for _ in range(4):
        tool = [target[0] - math.sin(heading) * side, target[1] + math.cos(heading) * side, target[2]]
        heading = math.atan2(tool[1], tool[0])
    tilt = math.radians(tilt_degrees)
    approach = [math.sin(tilt) * math.cos(heading), math.sin(tilt) * math.sin(heading), -math.cos(tilt)]
    orientation = GraspOrientation(approach=approach, jaw_yaw_radians=(heading + math.pi / 2) % (2 * math.pi))
    return tool, orientation, approach


def _back(position: list[float], approach: list[float], distance: float = RETREAT_METERS) -> list[float]:
    return [p - distance * a for p, a in zip(position, approach)]


async def _error_mm(arm, position: list[float], orientation: GraspOrientation) -> float:
    """How far the closest reachable pose is from this one, in mm (0 when exact)."""
    preview = await arm.preview_pose(position, orientation)
    if isinstance(preview, PreviewRefused):
        return 999.0
    outcome = preview.outcome
    pose = getattr(outcome, "pose", None)
    if pose is None:
        return 999.0
    if getattr(outcome, "within_tolerance", False):
        return 0.0
    if "collision" in (getattr(outcome, "reason", "") or ""):
        return 999.0
    return pose.position_error_meters * 1000 + math.degrees(pose.orientation_error_radians) * 2


async def plan_grasp(arm, block: list[float], tray: list[float], width: float) -> tuple[GraspPlan | None, float]:
    """A reachable grasp (with its pre-grasp) and tray release; else the grasp shortfall in mm."""
    shortfall, grasp_choice = 999.0, None
    for tilt in GRASP_TILTS_DEGREES:
        grasp, orientation, approach = _pose(block, width, tilt)
        reach = max(await _error_mm(arm, grasp, orientation),
                    await _error_mm(arm, _back(grasp, approach), orientation))
        shortfall = min(shortfall, reach)
        if reach <= 2.0:
            grasp_choice = (tilt, grasp, orientation, approach)
            break
    if grasp_choice is None:
        return None, shortfall
    release = [tray[0], tray[1], tray[2] + RELEASE_HEIGHT_METERS]
    for tilt in PLACE_TILTS_DEGREES:
        place, orientation, approach = _pose(release, width, tilt)
        if max(await _error_mm(arm, place, orientation),
               await _error_mm(arm, _back(place, approach, PLACE_RETREAT_METERS), orientation)) <= 3.0:
            return GraspPlan(*grasp_choice, place, orientation, approach), 0.0
    return None, 0.0


async def _move(moving, position, orientation, speed) -> str | None:
    result = await moving.move_to_pose(position, orientation, max_joint_speed=speed)
    return None if result.completed else (result.detail or str(result.outcome))


async def pick(arm, moving, plan: GraspPlan, opening: float = 1.0) -> dict:
    """Open, come in along the approach, close, back out. Reports whether the gripper holds something."""
    approach = plan.grasp_approach
    await moving.set_gripper(opening)
    for position, speed in ((_back(plan.grasp, approach), TRANSIT), (plan.grasp, SLOW)):
        if (problem := await _move(moving, position, plan.grasp_orientation, speed)):
            return {"holding": False, "problem": problem}
    closed = await moving.set_gripper(0.0)
    if (problem := await _move(moving, _back(plan.grasp, approach), plan.grasp_orientation, SLOW)):
        return {"holding": False, "problem": problem}
    opening = (await arm.state()).gripper_opening or 0.0
    return {"holding": opening > HOLDING_OPENING, "gripper_opening": round(opening, 3),
            "gripper_close": str(closed.outcome), "tilt_degrees": plan.tilt_degrees}


async def place(arm, moving, plan: GraspPlan) -> dict:
    """Raise the cube, swing over to the tray spot, set it down, open, back out."""
    approach = plan.place_approach
    above = _back(plan.place, approach, PLACE_RETREAT_METERS)
    preview = await arm.preview_pose(above, plan.place_orientation)
    pan = preview.outcome.pose.joints[0]
    # Carry high: the bar now sits just ahead of the base and the swing passes over it.
    now = list((await arm.state()).measured_joints)
    raised = [now[0], max(now[1] - CARRY_LIFT_RADIANS, -1.70), *now[2:]]
    for joints in (raised, [pan, *raised[1:]]):
        moved = await moving.move_to_joints(joints, max_joint_speed=TRANSIT)
        if not moved.completed:
            return {"released": False, "problem": moved.detail}
    for position, speed in ((above, TRANSIT), (plan.place, SLOW)):
        if (problem := await _move(moving, position, plan.place_orientation, speed)):
            return {"released": False, "problem": problem}
    still_held = ((await arm.state()).gripper_opening or 0.0) > HOLDING_OPENING
    await moving.set_gripper(1.0)
    problem = await _move(moving, above, plan.place_orientation, SLOW)
    return {"released": True, "was_holding_at_release": still_held, "problem": problem}
