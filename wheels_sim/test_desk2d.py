"""Collect three cubes spread along and into a desk by paddling in two directions; no model (desk2d_env.sh)."""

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
    settings = read_cart()["settings"]
    tray = [settings["tray_x_meters"], settings["tray_y_meters"], 0.05]
    async with StationClient() as station:
        async with station.holding_lease("desk 2d test") as lease:
            arm, moving = station.arm("arm"), lease.arm("arm")
            worm = Inchworm(station, lease)
            await worm.ensure_enabled()
            tucked = await worm._hook_joints(worm.geometry.nearest_tool_meters)
            for index in range(len(cubes())):
                travel = await paddle_to_reach(worm, lambda: cubes()[index], edge_x=edge_x)
                print(f"cube {index}: travel", json.dumps({k: v for k, v in travel.items() if k != "log"}), flush=True)
                print(f"cube {index}: pick", json.dumps(await grip.pick_clear(arm, moving, tucked, cubes()[index])), flush=True)
                print(f"cube {index}: place", json.dumps(await grip.place_clear(arm, moving, tucked, tray)), flush=True)
            cart = read_cart()
            print("before backing out: base x mm", round(cart["x"] * 1000, 1), "y", round(cart["y"] * 1000, 1), flush=True)
            print("back out", json.dumps(await paddle_out(worm, max(cart["x"], 0.0), edge_x=edge_x)), flush=True)
            await asyncio.sleep(1.0)
    cart = read_cart()
    print("FINAL cubes (on the stand is z about 0.015):", cart["objects_in_arm_frame"])
    print("base x mm", round(cart["x"] * 1000, 1), "y", round(cart["y"] * 1000, 1), "yaw deg", round(cart["yaw"] * 57.3, 2))


if __name__ == "__main__":
    asyncio.run(main())
