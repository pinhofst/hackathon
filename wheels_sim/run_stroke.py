"""Run inchworm strokes on the SIMULATED station and print each result as JSON.

Usage: python run_stroke.py [--bar-mm 250] 120 -60   (positive pulls toward the bar)
"""

import asyncio
import json
import sys

from hebbian_rua import StationClient

from inchworm import Inchworm, as_dict


async def main(distances: list[float], bar_mm: float) -> None:
    async with StationClient() as station:
        async with station.holding_lease("inchworm stroke") as lease:
            worm = Inchworm(station, lease, bar_distance_meters=bar_mm / 1000)
            for distance in distances:
                print(json.dumps(as_dict(await worm.stroke(distance))), flush=True)


if __name__ == "__main__":
    arguments = sys.argv[1:]
    bar = 250.0
    if arguments[:1] == ["--bar-mm"]:
        bar, arguments = float(arguments[1]), arguments[2:]
    if arguments[:1] == ["--"]:
        arguments = arguments[1:]
    asyncio.run(main([float(value) for value in arguments] or [120.0], bar))
