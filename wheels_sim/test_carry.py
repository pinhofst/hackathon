"""Left-to-right carry without a model, on the SIMULATED station.

Travel left to the cube, put it on the stand\'s tray, travel right, put it in the basket.
python test_carry.py LEFT_MM RIGHT_MM   (stand positions along the desk, e.g. 250 -250)
"""

import asyncio
import json
import sys

from hebbian_rua import StationClient

import carry
from base_planner import travel
from inchworm import Inchworm, read_cart


async def main(left: float, right: float) -> None:
    settings = read_cart()["settings"]
    arm_in_cart = (settings["arm_offset_meters"], 0.0)
    pegs = [(arm_in_cart[0] + settings["peg_x_meters"], settings["peg_y_meters"] + i * settings["peg_spacing_meters"])
            for i in range(settings["peg_count"])]
    tray = [settings["tray_x_meters"], settings["tray_y_meters"], 0.0]
    async with StationClient() as station:
        async with station.holding_lease("carry test") as lease:
            arm, moving = station.arm("arm"), lease.arm("arm")
            worm = Inchworm(station, lease)
            await worm.ensure_enabled()

            def brief(report):
                return {k: v for k, v in report.items() if k != "log"}

            first = await travel(worm, pegs, arm_in_cart, (0.0, left / 1000))
            print("travel left", brief(first), flush=True)
            position = tuple(v / 1000 for v in first["estimated_position_mm"])
            cube = read_cart()["object_in_arm_frame"]
            print("cube", cube, "pick", json.dumps(await carry.pick_at(arm, moving, cube)), flush=True)
            print("to tray", json.dumps(await carry.place_at(arm, moving, [tray[0], tray[1], 0.04])), flush=True)
            second = await travel(worm, pegs, arm_in_cart, (0.0, right / 1000), start=position)
            print("travel right", brief(second), flush=True)
            cube = read_cart()["object_in_arm_frame"]
            print("cube on tray", cube, "pick", json.dumps(await carry.pick_at(arm, moving, cube)), flush=True)
            basket = read_cart()["basket_in_arm_frame"]
            print("basket", basket, "place", json.dumps(await carry.place_at(arm, moving, [basket[0], basket[1], basket[2] + 0.03])), flush=True)
            await asyncio.sleep(1.0)
            cart = read_cart()
            print("FINAL cube", cart["object_in_arm_frame"], "basket", cart["basket_in_arm_frame"],
                  "cart", round(cart["x"] * 1000, 1), round(cart["y"] * 1000, 1), "yaw", round(cart["yaw"] * 57.3, 2))


if __name__ == "__main__":
    asyncio.run(main(float(sys.argv[1]), float(sys.argv[2])))
