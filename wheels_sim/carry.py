"""Pick a cube at a point and release it at another, for targets anywhere in reach.

Built on skills.py. The approach tilt is searched from straight down (near the base) to
tilted forward (far away), and the arm rises before each transit to clear the pegs.
"""

import math

import skills
from hebbian_rua.client.contract.station_api import GraspOrientation
from skills import FINGER_CLEARANCE_METERS, FIXED_FINGER_OFFSET_METERS, _back, _error_mm

# The arm swings about its pan axis, which sits this far ahead of the arm frame's origin.
# Headings must be measured from it, or targets off to the side come out about 13 mm wrong.
PAN_AXIS_X = 0.0388


def _pose(target: list[float], width: float, tilt_degrees: float):
    """Tool position, orientation and unit approach for gripping a cube centred at target."""
    side = width / 2 + FINGER_CLEARANCE_METERS - FIXED_FINGER_OFFSET_METERS
    heading = math.atan2(target[1], target[0] - PAN_AXIS_X)
    for _ in range(4):
        tool = [target[0] - math.sin(heading) * side, target[1] + math.cos(heading) * side, target[2]]
        heading = math.atan2(tool[1], tool[0] - PAN_AXIS_X)
    tilt = math.radians(tilt_degrees)
    approach = [math.sin(tilt) * math.cos(heading), math.sin(tilt) * math.sin(heading), -math.cos(tilt)]
    orientation = GraspOrientation(approach=approach, jaw_yaw_radians=(heading + math.pi / 2) % (2 * math.pi))
    return tool, orientation, approach

TILTS_DEGREES = (0, 20, 30, 40, 50, 60, 70)
RISE_RADIANS = 0.45


async def _plan(arm, target: list[float], width: float, retreat: float):
    """The gentlest tilt whose pose and retreat pose are reachable, else the shortfall in mm."""
    shortfall = 999.0
    for tilt in TILTS_DEGREES:
        tool, orientation, approach = _pose(target, width, tilt)
        reach = max(await _error_mm(arm, tool, orientation),
                    await _error_mm(arm, _back(tool, approach, retreat), orientation))
        shortfall = min(shortfall, reach)
        if reach <= 3.0:
            return (tilt, tool, orientation, approach), 0.0
    return None, shortfall


async def _rise(arm, moving) -> str | None:
    now = list((await arm.state()).measured_joints)
    raised = [now[0], max(now[1] - RISE_RADIANS, -1.70), *now[2:]]
    moved = await moving.move_to_joints(raised, max_joint_speed=skills.TRANSIT)
    return None if moved.completed else moved.detail


async def pick_at(arm, moving, target: list[float], width: float = 0.03) -> dict:
    found, shortfall = await _plan(arm, target, width, skills.RETREAT_METERS)
    if found is None:
        return {"reachable": False, "shortfall_mm": round(shortfall, 1), "moved": False}
    if (problem := await _rise(arm, moving)):
        return {"reachable": True, "holding": False, "problem": problem}
    tilt, tool, orientation, approach = found
    plan = skills.GraspPlan(tilt, tool, orientation, approach, tool, orientation, approach)
    return {"reachable": True, **await skills.pick(arm, moving, plan)}


async def place_at(arm, moving, target: list[float], width: float = 0.03) -> dict:
    found, shortfall = await _plan(arm, target, width, skills.PLACE_RETREAT_METERS)
    if found is None:
        return {"reachable": False, "shortfall_mm": round(shortfall, 1), "moved": False}
    tilt, tool, orientation, approach = found
    plan = skills.GraspPlan(tilt, tool, orientation, approach, tool, orientation, approach)
    return {"reachable": True, "tilt_degrees": tilt, **await skills.place(arm, moving, plan)}
