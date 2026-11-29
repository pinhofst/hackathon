"""Fetch without a model, on the SIMULATED station: relocate, pick, place, print ground truth.

Usage: python test_fetch.py [125] [--no-ground-truth --object-mm 540 0 55 --tray-mm 0 -170]
       [--effort-limit 60]
With --no-ground-truth (or no cart_state.json) the cube position is the given one minus the
distance relocate reports; ground truth, when present, is read only to score the result.
"""

import argparse
import asyncio
import json
import math

from hebbian_rua import StationClient

import estimate
import skills
from inchworm import Inchworm, read_cart, relocate


def truth(key: str = "object_in_arm_frame"):
    cart = read_cart()
    return cart and cart.get(key)


async def main(options: argparse.Namespace) -> None:
    where = estimate.from_arguments(options)
    async with StationClient() as station:
        async with station.holding_lease("fetch test") as lease:
            arm, moving = station.arm("arm"), lease.arm("arm")
            worm = Inchworm(station, lease, effort_limit_percent=options.effort_limit)
            await worm.ensure_enabled()
            print("mode:", "dead reckoning" if where.dead_reckoning else "ground truth")
            tray, width = where.tray_m(), where.width_m()
            plan, shortfall = await skills.plan_grasp(arm, where.object_m(), tray, width)
            print("before relocate: plan", plan and plan.tilt_degrees, "shortfall mm", round(shortfall, 1))
            report = await relocate(worm, options.distance)
            where.after_relocate(report["moved_mm"])
            print("relocate", {k: v for k, v in report.items() if k != "stroke_details"})
            block = where.object_m()
            print("after relocate: block estimate", [round(v * 1000, 1) for v in block],
                  "ground truth", truth())
            plan, shortfall = await skills.plan_grasp(arm, block, tray, width)
            print("plan tilt", plan and plan.tilt_degrees, "shortfall", round(shortfall, 1))
            if plan is None:
                return
            print("pick", json.dumps(await skills.pick(arm, moving, plan)))
            print("block now", truth())
            print("place", json.dumps(await skills.place(arm, moving, plan)))
            await asyncio.sleep(1.0)
            final = truth()
            print("block finally", final, "tray", tray)
            if final:
                # Scoring only: distance in the desk plane from the tray centre, ground truth.
                settings = read_cart()["settings"]
                off = math.hypot(final[0] - settings["tray_x_meters"], final[1] - settings["tray_y_meters"])
                print(f"SCORE: cube {off * 1000:.1f} mm from the tray centre, z {final[2] * 1000:.1f} mm")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("distance", type=float, nargs="?", default=125.0)
    parser.add_argument("--effort-limit", type=float, default=60.0)
    estimate.add_arguments(parser)
    asyncio.run(main(parser.parse_args()))
