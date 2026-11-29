"""relocate (or one stroke) with the effort guard, on the SIMULATED station; prints a summary.

Usage: python test_relocate.py 100 [--stroke] [--first-mm 30|0] [--limit 60] [--bar-mm 250]
  --stroke runs a single Inchworm.stroke instead of relocate; --first-mm 0 disables the probe.
"""

import argparse
import asyncio
import json

from hebbian_rua import StationClient

from inchworm import Inchworm, as_dict, relocate


async def main(options: argparse.Namespace) -> None:
    async with StationClient() as station:
        async with station.holding_lease("relocate test") as lease:
            worm = Inchworm(station, lease, bar_distance_meters=options.bar_mm / 1000,
                            effort_limit_percent=options.limit)
            if options.stroke:
                result = as_dict(await worm.stroke(options.distance))
                keys = ("requested_mm", "steps_completed", "engaged", "effort_limited", "tripped",
                        "detail", "odometry_mm", "true_travel_mm", "peak_efforts_percent")
                print(json.dumps({key: result[key] for key in keys}), flush=True)
                return
            report = await relocate(worm, options.distance, first_stroke_mm=options.first_mm or None)
            details = report.pop("stroke_details")
            print(json.dumps(report), flush=True)
            for stroke in details:
                print("  stroke", json.dumps({key: stroke[key] for key in (
                    "requested_mm", "steps_completed", "engaged", "effort_limited", "tripped",
                    "odometry_mm", "true_travel_mm")}),
                    "peak", max(stroke["peak_efforts_percent"].items(), key=lambda kv: kv[1]))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("distance", type=float)
    parser.add_argument("--stroke", action="store_true")
    parser.add_argument("--first-mm", type=float, default=30.0)
    parser.add_argument("--limit", type=float, default=60.0)
    parser.add_argument("--bar-mm", type=float, default=250.0)
    asyncio.run(main(parser.parse_args()))
