"""Collect three cubes from a desk below the stand top by paddling; the top overhangs the desk (desk_over_env.sh).

The desk is below the arm's mounting surface, so strokes press at the desk height and the cubes
are picked below Z=0. The cubes are collected in order (in reach, along, then deep), so the
stand's top only passes over the desk after the cubes in its path are already on the stand.
"""

import asyncio
import json

from hebbian_rua import StationClient

import grip
from inchworm import Inchworm, read_cart
from paddle import paddle_out, paddle_to_reach


def cubes() -> list[list[float]]:
    return read_cart()["objects_in_arm_frame"]


def edge_x() -> float:
    cart = read_cart()
    return cart["settings"]["desk_edge_meters"] - cart["x"]


async def main() -> None:
    deepest = 0.0
    settings = read_cart()["settings"]
    tray = [settings["tray_x_meters"], settings["tray_y_meters"], 0.05]
    desk_z = settings["desk_rise_meters"]
    start_x = read_cart()["x"]
    deepest = 0.0
    async with StationClient() as station:
        async with station.holding_lease("desk over test") as lease:
            arm, moving = station.arm("arm"), lease.arm("arm")
            worm = Inchworm(station, lease)
            await worm.ensure_enabled()
            tucked = await worm._hook_joints(worm.geometry.nearest_tool_meters)
            for index in range(len(cubes())):
                travel = await paddle_to_reach(worm, lambda: cubes()[index], edge_x=edge_x, surface_z=desk_z)
                deepest = max(deepest, read_cart()["x"] - start_x)
                print(f"cube {index}: travel", json.dumps({k: v for k, v in travel.items() if k != "log"}), flush=True)
                print(f"cube {index}: pick", json.dumps(await grip.pick_clear(arm, moving, tucked, cubes()[index])), flush=True)
                print(f"cube {index}: place", json.dumps(await grip.place_clear(arm, moving, tucked, tray)), flush=True)
            cart = read_cart()
            print("before backing out: base x mm", round(cart["x"] * 1000, 1), "y", round(cart["y"] * 1000, 1), flush=True)
            print("deepest travel into the desk mm", round(deepest * 1000, 1), flush=True)
            out = await paddle_out(worm, max(cart["x"] - start_x, 0.0), edge_x=edge_x, surface_z=desk_z,
                                   min_start_x=0.13, max_strokes=7)
            print("back out", json.dumps(out), flush=True)
            await asyncio.sleep(1.0)
    cart = read_cart()
    print("FINAL cubes (on the stand is z about 0.015 or 0.045):", cart["objects_in_arm_frame"])
    print("deepest into desk mm", round(deepest * 1000, 1))
    print("base x mm", round(cart["x"] * 1000, 1), "y", round(cart["y"] * 1000, 1), "yaw deg", round(cart["yaw"] * 57.3, 2))


if __name__ == "__main__":
    asyncio.run(main())
