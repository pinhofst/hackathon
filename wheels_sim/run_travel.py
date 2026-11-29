"""Sideways travel by tacking on pegs, on the SIMULATED station.

python run_travel.py TARGET_X_MM TARGET_Y_MM   (target for the stand's caster centre, in its starting frame)
Peg layout and the arm's mounting offset are read from the simulator's settings.
"""

import asyncio
import json
import math
import sys

from hebbian_rua import StationClient

from base_planner import travel
from inchworm import Inchworm, read_cart


async def main(target_mm: tuple[float, float]) -> None:
    settings = read_cart()["settings"]
    arm_in_cart = (settings["arm_offset_meters"], 0.0)
    pegs = [(arm_in_cart[0] + settings["peg_x_meters"],
             settings["peg_y_meters"] + index * settings["peg_spacing_meters"])
            for index in range(settings["peg_count"])]
    async with StationClient() as station:
        async with station.holding_lease("sideways travel") as lease:
            worm = Inchworm(station, lease)
            options = {}
            if settings.get("anchor") == "leg":
                # Tall, wide anchors: push with the finger's flat side, which needs less room.
                options = {"modes": ("side", "side-flipped"), "peg_half_width": settings["leg_width_meters"] / 2,
                           "probe": False}  # the fore-aft probe is tuned for 20 mm pegs
            if settings.get("roll_axis"):
                options["roll_axis"] = settings["roll_axis"]
            report = await travel(worm, pegs, arm_in_cart, (target_mm[0] / 1000, target_mm[1] / 1000), **options)
    cart = read_cart()
    report["simulator_ground_truth"] = {"x_mm": round(cart["x"] * 1000, 1), "y_mm": round(cart["y"] * 1000, 1),
                                        "yaw_degrees": round(math.degrees(cart["yaw"]), 2)}
    print(json.dumps(report, indent=1))


if __name__ == "__main__":
    asyncio.run(main((float(sys.argv[1]), float(sys.argv[2]))))
