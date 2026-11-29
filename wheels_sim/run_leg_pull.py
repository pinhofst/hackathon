"""Pull the wheeled box toward a table leg, on the SIMULATED box scene (box_floor_env.sh).

python run_leg_pull.py [DISTANCE_MM]
"""

import asyncio
import json
import sys

from hebbian_rua import StationClient

from inchworm import Inchworm, StrokeGeometry, read_cart, relocate


async def main(distance_mm: float) -> None:
    settings = read_cart()["settings"]
    geometry = StrokeGeometry(contact_offset_meters=0.012 + settings["leg_width_meters"] / 2,
                              side_entry_meters=0.11)
    async with StationClient() as station:
        async with station.holding_lease("leg pull") as lease:
            worm = Inchworm(station, lease, bar_distance_meters=settings["bar_distance_meters"], geometry=geometry)
            report = await relocate(worm, distance_mm)
            print(json.dumps({k: v for k, v in report.items() if k != "stroke_details"}))


if __name__ == "__main__":
    asyncio.run(main(float(sys.argv[1]) if len(sys.argv) > 1 else 90.0))
