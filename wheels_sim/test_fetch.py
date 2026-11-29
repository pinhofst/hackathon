"""Fetch without a model, on the SIMULATED station: relocate, pick, place, print ground truth."""

import asyncio
import json
import sys

from hebbian_rua import StationClient

import skills
from inchworm import Inchworm, read_cart, relocate


async def main(distance_mm: float) -> None:
    async with StationClient() as station:
        async with station.holding_lease("fetch test") as lease:
            arm, moving = station.arm("arm"), lease.arm("arm")
            worm = Inchworm(station, lease)
            await worm.ensure_enabled()
            cart = read_cart()
            tray = [cart["settings"]["tray_x_meters"], cart["settings"]["tray_y_meters"], 0.0]
            plan, shortfall = await skills.plan_grasp(arm, cart["object_in_arm_frame"], tray, 0.03)
            print("before relocate: plan", plan and plan.tilt_degrees, "shortfall mm", round(shortfall, 1))
            report = await relocate(worm, distance_mm)
            print("relocate", {k: v for k, v in report.items() if k != "stroke_details"})
            block = read_cart()["object_in_arm_frame"]
            plan, shortfall = await skills.plan_grasp(arm, block, tray, 0.03)
            print("after relocate: block", block, "plan tilt", plan and plan.tilt_degrees, "shortfall", round(shortfall, 1))
            if plan is None:
                return
            print("pick", json.dumps(await skills.pick(arm, moving, plan)))
            print("block now", read_cart()["object_in_arm_frame"])
            print("place", json.dumps(await skills.place(arm, moving, plan)))
            await asyncio.sleep(1.0)
            print("block finally", read_cart()["object_in_arm_frame"], "tray", tray)


if __name__ == "__main__":
    asyncio.run(main(float(sys.argv[1]) if len(sys.argv) > 1 else 125.0))
