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
            report = await travel(worm, pegs, arm_in_cart, (target_mm[0] / 1000, target_mm[1] / 1000))
    cart = read_cart()
    report["simulator_ground_truth"] = {"x_mm": round(cart["x"] * 1000, 1), "y_mm": round(cart["y"] * 1000, 1),
                                        "yaw_degrees": round(math.degrees(cart["yaw"]), 2)}
    print(json.dumps(report, indent=1))


if __name__ == "__main__":
    asyncio.run(main((float(sys.argv[1]), float(sys.argv[2]))))
