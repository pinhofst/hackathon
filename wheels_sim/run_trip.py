"""Several travel legs in a row with one position estimate, on the SIMULATED station.

python run_trip.py Y1_MM Y2_MM ...   (stand targets along the desk, in its starting frame)
Prints each leg's report and the ground-truth error after it.
"""

import asyncio
import json
import math
import sys

from hebbian_rua import StationClient

from base_planner import travel
from inchworm import Inchworm, read_cart


async def main(targets_mm: list[float]) -> None:
    settings = read_cart()["settings"]
    arm_in_cart = (settings["arm_offset_meters"], 0.0)
    pegs = [(arm_in_cart[0] + settings["peg_x_meters"],
             settings["peg_y_meters"] + index * settings["peg_spacing_meters"])
            for index in range(settings["peg_count"])]
    position = (0.0, 0.0)
    async with StationClient() as station:
        async with station.holding_lease("trip") as lease:
            worm = Inchworm(station, lease)
            for target_mm in targets_mm:
                report = await travel(worm, pegs, arm_in_cart, (0.0, target_mm / 1000), start=position)
                position = tuple(v / 1000 for v in report["estimated_position_mm"])
                cart = read_cart()
                truth = (cart["x"] * 1000, cart["y"] * 1000)
                for entry in report["log"]:
                    print(" ", json.dumps(entry), flush=True)
                print(json.dumps({k: v for k, v in report.items() if k != "log"}), flush=True)
                print(f"LEG target {target_mm:.0f}: estimate {report['estimated_position_mm']} truth "
                      f"[{truth[0]:.1f}, {truth[1]:.1f}] yaw {math.degrees(cart['yaw']):.2f} "
                      f"error_y {truth[1] - target_mm:.1f} mm, estimate error "
                      f"[{report['estimated_position_mm'][0] - truth[0]:.1f}, "
                      f"{report['estimated_position_mm'][1] - truth[1]:.1f}]", flush=True)


if __name__ == "__main__":
    asyncio.run(main([float(v) for v in sys.argv[1:]]))
