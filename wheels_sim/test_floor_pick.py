"""Pick something off the floor and put it on the lid, on the SIMULATED box scene, without a model.

The object stands on the floor out of reach; the arm hooks a table leg, pulls the box in,
picks the object near its top and sets it on the lid.
python test_floor_pick.py [PULL_MM]
"""

import asyncio
import json
import sys

from hebbian_rua import StationClient

import carry
from inchworm import Inchworm, StrokeGeometry, read_cart, relocate


async def main(pull_mm: float) -> None:
    settings = read_cart()["settings"]
    leg_half = settings["leg_width_meters"] / 2
    height, width = settings["object_height_meters"], settings["object_width_meters"]
    geometry = StrokeGeometry(contact_offset_meters=0.012 + leg_half, side_entry_meters=0.11)

    def grasp_point() -> list[float]:
        cube = read_cart()["object_in_arm_frame"]
        return [cube[0], cube[1], cube[2] + height / 2 - 0.025]  # 25 mm below the top

    async with StationClient() as station:
        async with station.holding_lease("floor pick test") as lease:
            arm, moving = station.arm("arm"), lease.arm("arm")
            worm = Inchworm(station, lease, bar_distance_meters=settings["bar_distance_meters"], geometry=geometry)
            await worm.ensure_enabled()
            found, shortfall = await carry._plan(arm, grasp_point(), width, 0.07)
            print("before the pull: grasp point", [round(v, 3) for v in grasp_point()],
                  "reachable" if found else f"out of reach by {shortfall:.0f} mm", flush=True)
            report = await relocate(worm, pull_mm)
            print("relocate", {k: v for k, v in report.items() if k != "stroke_details"}, flush=True)
            target = grasp_point()
            print("grasp point now", [round(v, 3) for v in target], flush=True)
            if not report["reached"]:
                return
            print("pick", json.dumps(await carry.pick_at(arm, moving, target, width)), flush=True)
            print("object now", read_cart()["object_in_arm_frame"], flush=True)
            # Release with the object's base a few millimetres above the lid.
            release = [settings["tray_x_meters"], settings["tray_y_meters"], height - 0.025 + 0.006]
            print("place", json.dumps(await carry.place_at(arm, moving, release, width)), flush=True)
            await asyncio.sleep(1.5)
            cart = read_cart()
            print("FINAL object", cart["object_in_arm_frame"], "(lid is z = 0; upright centre would be z =",
                  round(height / 2, 3), ") cart x mm", round(cart["x"] * 1000, 1), "yaw deg", round(cart["yaw"] * 57.3, 2))


if __name__ == "__main__":
    asyncio.run(main(float(sys.argv[1]) if len(sys.argv) > 1 else 120.0))
