"""find_bar on the SIMULATED station, then (optionally) one pull stroke from the found bar.

Usage: python test_find_bar.py [--bar-mm 250] [--then-pull 30]
"""

import argparse
import asyncio
import json

from hebbian_rua import StationClient

from inchworm import Inchworm, read_cart


async def main(options: argparse.Namespace) -> None:
    async with StationClient() as station:
        async with station.holding_lease("find bar test") as lease:
            worm = Inchworm(station, lease, bar_distance_meters=options.bar_mm / 1000)
            cart = read_cart() or {}
            print("ground truth bar setting mm:",
                  round(cart.get("settings", {}).get("bar_distance_meters", 0) * 1000, 1), flush=True)
            print(json.dumps(await worm.find_bar()), flush=True)
            if options.then_pull:
                stroke = await worm.stroke(options.then_pull)
                print("pull", json.dumps({k: getattr(stroke, k) for k in (
                    "engaged", "effort_limited", "odometry_mm", "true_travel_mm", "detail")}))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bar-mm", type=float, default=250.0)
    parser.add_argument("--then-pull", type=float, default=0.0)
    asyncio.run(main(parser.parse_args()))
