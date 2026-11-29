"""Experimental sideways stroke on the SIMULATED station: python run_sideways.py DISTANCE_MM PEG_X_MM PEG_Y_MM"""

import asyncio
import json
import sys

from hebbian_rua import StationClient

from inchworm import Inchworm, sideways_stroke


async def main(distance: float, peg_x: float, peg_y: float) -> None:
    async with StationClient() as station:
        async with station.holding_lease("sideways stroke") as lease:
            worm = Inchworm(station, lease)
            print(json.dumps(await sideways_stroke(worm, distance, (peg_x / 1000, peg_y / 1000))))


if __name__ == "__main__":
    asyncio.run(main(*(float(value) for value in sys.argv[1:4])))
