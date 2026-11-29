"""Two arms on one base: the left arm holds a cube while the right arm paddles the base along the desk.

SIMULATION ONLY (restart_two_arms.sh, bimanual profile). The skills work in one arm's own frame;
OffsetArm shifts every pose by that arm's base position, so they run unchanged on either arm.
"""

import asyncio
import json
import math
import os
import urllib.request

from hebbian_rua import StationClient

import carry
import grip
from inchworm import STATE_URL, Inchworm, read_cart
from paddle import paddle

HOLDER, PADDLER = os.environ.get("HOLDER", "left"), os.environ.get("PADDLER", "right")
TARGET_TRAVEL = float(os.environ.get("TRAVEL", "0.25"))   # base travel along +Y, metres
PLACE_Y = float(os.environ.get("PLACE_Y", "0.15"))        # placement in the holder's frame after travel
CUBE_Z = 0.058


class _Shifted:
    """A read-only view of an object whose .position (and .tool.position) is shifted by -offset."""

    def __init__(self, inner, offset):
        self._inner, self._offset = inner, offset

    def __getattr__(self, name):
        value = getattr(self._inner, name)
        if name == "position":
            return [v - o for v, o in zip(value, self._offset)]
        if name == "tool":
            return _Shifted(value, self._offset)
        return value


class OffsetArm:
    """An arm (or its leased mover) seen in its own base frame instead of the shared world frame."""

    def __init__(self, inner, offset):
        self._inner, self._offset = inner, list(offset)

    def _world(self, position):
        return [p + o for p, o in zip(position, self._offset)]

    async def preview_pose(self, position, *args, **kwargs):
        return await self._inner.preview_pose(self._world(position), *args, **kwargs)

    async def move_to_pose(self, position, *args, **kwargs):
        return await self._inner.move_to_pose(self._world(position), *args, **kwargs)

    async def state(self):
        return _Shifted(await self._inner.state(), self._offset)

    def __getattr__(self, name):
        return getattr(self._inner, name)


def cube(arm: str) -> list[float]:
    return read_cart()["objects_by_arm"][arm][0]


def edge_x() -> float:
    cart = read_cart()
    return cart["settings"]["desk_edge_meters"] - cart["x"]


def mm(values) -> list[float]:
    return [round(v * 1000, 1) for v in values]


async def main() -> None:
    async with StationClient() as station:
        with urllib.request.urlopen(STATE_URL, timeout=2) as reply:
            arms = json.load(reply)["arms"]
        bases = {arm["arm"]: list(arm["base_pose"]["position_meters"]) for arm in arms}
        print("arms and base poses:", bases, flush=True)
        async with station.holding_lease("two arm test") as lease:
            worms = {}
            for name in (HOLDER, PADDLER):
                worm = Inchworm(station, lease, name)
                worm.arm, worm.moving = OffsetArm(worm.arm, bases[name]), OffsetArm(worm.moving, bases[name])
                await worm.ensure_enabled()
                worms[name] = worm
            # Step 1: leave the rest pose and make one small move each.
            tucked = {}
            for name, worm in worms.items():
                problem = await grip._unfold(worm.arm, worm.moving, 0.6)
                tucked[name] = await worm._hook_joints(worm.geometry.nearest_tool_meters)
                moved = await worm.moving.move_to_joints(tucked[name], max_joint_speed=0.6)
                tool = (await worm.arm.state()).tool.position
                print(f"{name}: unfold problem={problem}, tucked move completed={moved.completed}, "
                      f"tool in own frame mm={mm(tool)}", flush=True)
            holder, paddler = worms[HOLDER], worms[PADDLER]
            # Could the holder reach the final placement from the start? (Same spot in today's frame.)
            start_cart = read_cart()
            place_start_frame = [0.30, TARGET_TRAVEL + PLACE_Y, CUBE_Z]
            found, shortfall = await carry._plan(holder.arm, place_start_frame, 0.03, 0.04)
            print("placement spot seen from the start:", mm(place_start_frame), "reachable:", found is not None,
                  "shortfall mm:", shortfall, flush=True)
            # Step 2: pick and lift clear.
            target = cube(HOLDER)
            picked = await grip.pick_clear(holder.arm, holder.moving, tucked[HOLDER], target)
            print("pick:", json.dumps(picked), flush=True)
            now = list((await holder.arm.state()).measured_joints)
            carry_joints = [tucked[HOLDER][0], tucked[HOLDER][1] - 0.35, *tucked[HOLDER][2:]]
            lifted = await holder.moving.move_to_joints(carry_joints, max_joint_speed=0.5)
            held_cube = cube(HOLDER)
            print("lifted:", lifted.completed, "cube in holder frame mm:", mm(held_cube),
                  "gripper:", round((await holder.arm.state()).gripper_opening or 0, 3), flush=True)
            # Step 3: paddle the base along +Y with the other arm while the holder keeps the cube.
            log = []
            for _ in range(8):
                travelled = read_cart()["y"] - start_cart["y"]
                if travelled >= TARGET_TRAVEL:
                    break
                length = 0.20
                result = await paddle(paddler, (edge_x() + 0.04, length / 2), (0.0, -length), press=0.008)
                c = cube(HOLDER)
                entry = {k: result.get(k) for k in ("tripped", "detail", "tool_travel_mm", "true_base_travel_mm", "true_yaw_degrees")}
                entry["cube_in_holder_mm"] = mm(c)
                log.append(entry)
                print("stroke:", json.dumps(entry), flush=True)
                if result.get("tripped") and len([e for e in log if e["tripped"]]) >= 2:
                    break
            end = read_cart()
            print("BASE TRAVEL mm: x", round((end["x"] - start_cart["x"]) * 1000, 1), "y",
                  round((end["y"] - start_cart["y"]) * 1000, 1), "yaw deg",
                  round(math.degrees(end["yaw"] - start_cart["yaw"]), 2), flush=True)
            print("cube still in hand (holder frame mm):", mm(cube(HOLDER)), "gripper:",
                  round((await holder.arm.state()).gripper_opening or 0, 3), flush=True)
            # Step 4: place at PLACE_Y in today's holder frame.
            spot = [0.30, PLACE_Y, CUBE_Z]
            placed = await grip.place_clear(holder.arm, holder.moving, tucked[HOLDER], spot)
            print("place:", json.dumps(placed), flush=True)
            await holder.moving.move_to_joints(carry_joints, max_joint_speed=0.5)
            await asyncio.sleep(1.0)
    final = read_cart()
    start_world = [0.15 + 0.0, 0.19057, 0.755]
    print("FINAL cube world mm:", mm(final["objects_world"][0]), "holder frame mm:", mm(final["objects_by_arm"][HOLDER][0]),
          "moved along desk mm:", round((final["objects_world"][0][1] - start_world[1]) * 1000, 1),
          "base x,y mm:", round(final["x"] * 1000, 1), round(final["y"] * 1000, 1), "yaw deg", round(math.degrees(final["yaw"]), 2))


if __name__ == "__main__":
    asyncio.run(main())
