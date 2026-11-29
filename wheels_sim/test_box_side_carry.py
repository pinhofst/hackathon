"""Left-to-right carry on the box with wheels along the table, without a model (box_side_carry_env.sh)."""

import asyncio
import json

from hebbian_rua import StationClient

import grip
from inchworm import Inchworm, read_cart


async def main() -> None:
    settings = read_cart()["settings"]
    post, width = (settings["bar_distance_meters"], 0.0), settings["leg_width_meters"]
    tray = [settings["tray_x_meters"], settings["tray_y_meters"], 0.04]
    async with StationClient() as station:
        async with station.holding_lease("box side carry test") as lease:
            arm, moving = station.arm("arm"), lease.arm("arm")
            worm = Inchworm(station, lease)
            await worm.ensure_enabled()
            tucked = await worm._hook_joints(worm.geometry.nearest_tool_meters)

            async def slide_for(point, label):
                nonlocal post
                distance = grip.slide_to_reach(point, post)
                report = await grip.grip_slide(arm, moving, post, distance, width=width)
                print(label, json.dumps(report), flush=True)
                if "post_now_mm" in report:
                    post = tuple(value / 1000 for value in report["post_now_mm"])

            await slide_for(read_cart()["object_in_arm_frame"], "slide to the cube")
            cube = read_cart()["object_in_arm_frame"]
            print("cube", cube, "pick", json.dumps(await grip.pick_clear(arm, moving, tucked, cube)), flush=True)
            print("to lid", json.dumps(await grip.place_clear(arm, moving, tucked, tray)), flush=True)
            basket = read_cart()["basket_in_arm_frame"]
            await slide_for(basket, "slide to the basket")
            cube = read_cart()["object_in_arm_frame"]
            print("cube on lid", cube, "pick", json.dumps(await grip.pick_clear(arm, moving, tucked, cube)), flush=True)
            basket = read_cart()["basket_in_arm_frame"]
            print("basket", basket, "place", json.dumps(await grip.place_clear(arm, moving, tucked, [basket[0], basket[1], basket[2] + 0.03])), flush=True)
            await asyncio.sleep(1.0)
    cart = read_cart()
    print("FINAL cube", cart["object_in_arm_frame"], "basket", cart["basket_in_arm_frame"],
          "box x mm", round(cart["x"] * 1000, 1), "y", round(cart["y"] * 1000, 1), "yaw deg", round(cart["yaw"] * 57.3, 2))


if __name__ == "__main__":
    asyncio.run(main())
