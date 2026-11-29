"""The box-and-leg fetch without a model, on the SIMULATED station (box_leg_env.sh)."""

import asyncio
import json

from hebbian_rua import StationClient

import carry
import grip
from inchworm import Inchworm, read_cart


async def main() -> None:
    settings = read_cart()["settings"]
    post = settings["bar_distance_meters"]
    async with StationClient() as station:
        async with station.holding_lease("box leg test") as lease:
            arm, moving = station.arm("arm"), lease.arm("arm")
            worm = Inchworm(station, lease)
            await worm.ensure_enabled()
            cube = read_cart()["object_in_arm_frame"]
            distance = grip.travel_to_reach(cube, post)
            print("cube", cube, "travel needed mm", distance, flush=True)
            report = await grip.grip_relocate(arm, moving, post, distance, width=settings["leg_width_meters"])
            print("approach", json.dumps(report), flush=True)
            cube = read_cart()["object_in_arm_frame"]
            tucked = await worm._hook_joints(worm.geometry.nearest_tool_meters)
            print("cube now", cube, "pick", json.dumps(await grip.pick_clear(arm, moving, tucked, cube)), flush=True)
            tray = [settings["tray_x_meters"], settings["tray_y_meters"], 0.04]
            print("place", json.dumps(await grip.place_clear(arm, moving, tucked, tray)), flush=True)
            await asyncio.sleep(1.0)
    cart = read_cart()
    print("FINAL cube", cart["object_in_arm_frame"], "tray", [settings["tray_x_meters"], settings["tray_y_meters"]],
          "box x mm", round(cart["x"] * 1000, 1), "y", round(cart["y"] * 1000, 1), "yaw deg", round(cart["yaw"] * 57.3, 2))


if __name__ == "__main__":
    asyncio.run(main())
