"""Grip a table leg and pull, then push, the wheeled box: on the SIMULATED box scene.

Unlike the hook, a grip works in both directions without letting go, but it relies on the
gripper's friction (its force is capped at 10 % of rated in the profile).
python run_leg_grasp.py [PULL_MM] [PUSH_MM]
"""

import asyncio
import json
import math
import sys

from hebbian_rua import StationClient

import carry
import skills
from inchworm import Inchworm, LoadMonitor, read_cart

STEP = 0.015


async def drag(arm, moving, start: list[float], orientation, distance: float, label: str, axis: int = 0) -> dict:
    """Move the gripped tool along one axis of the arm frame (0 = X, 1 = Y); the box moves the other way."""
    before = read_cart()
    steps = max(1, math.ceil(abs(distance) / STEP))
    async with LoadMonitor() as monitor:
        for index in range(1, steps + 1):
            target = list(start)
            target[axis] = start[axis] + distance * index / steps
            pose = orientation
            if callable(orientation):
                # Sideways: the arm works in a plane through its pan axis, so the gripper must
                # turn about the leg as the leg moves across in front of it.
                target, pose = orientation(target)
            moved = await moving.move_to_pose(target, pose, max_joint_speed=0.4)
            if not moved.completed:
                break
    after = read_cart()
    state = await arm.state()
    return {"move": label, "completed": moved.completed, "detail": moved.detail if not moved.completed else None,
            "tool_travel_mm": round((state.tool.position[axis] - start[axis]) * 1000, 1),
            "true_box_x_mm": round((after["x"] - before["x"]) * 1000, 1),
            "true_box_y_mm": round((after["y"] - before["y"]) * 1000, 1),
            "true_yaw_degrees": round(math.degrees(after["yaw"] - before["yaw"]), 2),
            "gripper_opening": round(state.gripper_opening or 0.0, 3),
            "peak_efforts_percent": monitor.peaks()}


async def main(pull_mm: float, push_mm: float, axis: int = 0) -> None:
    settings = read_cart()["settings"]
    width = settings["leg_width_meters"]
    leg = [settings["bar_distance_meters"], 0.0, 0.06]
    async with StationClient() as station:
        async with station.holding_lease("leg grasp") as lease:
            arm, moving = station.arm("arm"), lease.arm("arm")
            worm = Inchworm(station, lease)
            await worm.ensure_enabled()
            now = list((await arm.state()).measured_joints)
            if now[1] < -1.4:  # unfold from rest: elbow first, then the wrist
                for joints in ([now[0], -1.74, 1.2, now[3], now[4]], [now[0], -1.74, 1.2, 0.6, now[4]]):
                    await moving.move_to_joints(joints, max_joint_speed=0.6)
            carry.TILTS_DEGREES = (60, 50, 70, 40)
            found, shortfall = await carry._plan(arm, leg, width, skills.RETREAT_METERS)
            if found is None:
                print(json.dumps({"reachable": False, "shortfall_mm": round(shortfall, 1)}))
                return
            tilt, tool, orientation, approach = found
            await moving.set_gripper(1.0)
            for position, speed in ((skills._back(tool, approach), 0.6), (tool, 0.4)):
                moved = await moving.move_to_pose(position, orientation, max_joint_speed=speed)
                if not moved.completed:
                    print(json.dumps({"approach_failed": moved.detail}))
                    return
            closed = await moving.set_gripper(0.0)
            opening = (await arm.state()).gripper_opening
            print(json.dumps({"gripped": True, "tilt_degrees": tilt, "gripper_close": str(closed.outcome),
                              "gripper_opening": round(opening or 0.0, 3)}), flush=True)
            grip = list((await arm.state()).tool.position)
            here, release_orientation = grip, orientation
            if axis == 1:  # experimental and untested: sideways sweep around the leg
                # Track the leg itself (it starts at `leg`) and re-pose the gripper around it each step.
                def follow(point):
                    tool_at, pose, _ = carry._pose(point, width, tilt)
                    return tool_at, pose
                orientation, grip = follow, list(leg)
            print(json.dumps(await drag(arm, moving, grip, orientation, -pull_mm / 1000, f"first move {pull_mm:.0f} mm", axis)), flush=True)
            if axis == 1:
                here = [leg[0], leg[1] - pull_mm / 1000, leg[2]]
            else:
                here = list((await arm.state()).tool.position)
            print(json.dumps(await drag(arm, moving, here, orientation, push_mm / 1000, f"back the other way {push_mm:.0f} mm", axis)), flush=True)
            await moving.set_gripper(1.0)
            here = list((await arm.state()).tool.position)
            await moving.move_to_pose(skills._back(here, approach), release_orientation, max_joint_speed=0.4)
    cart = read_cart()
    print("GROUND TRUTH box x mm", round(cart["x"] * 1000, 1), "y", round(cart["y"] * 1000, 1), "yaw deg", round(math.degrees(cart["yaw"]), 2))


if __name__ == "__main__":
    # python run_leg_grasp.py FIRST_MM BACK_MM [x|y]: y sweeps the tool sideways (wheels along the table)
    asyncio.run(main(float(sys.argv[1]) if len(sys.argv) > 1 else 100.0,
                     float(sys.argv[2]) if len(sys.argv) > 2 else 100.0,
                     1 if sys.argv[3:4] == ["y"] else 0))
