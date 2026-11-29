"""Sideways grip-and-slide on the SIMULATED box scene with wheels along the table.

python run_grip_slide.py POST_X_MM POST_Y_MM MOVE_MM [MOVE_MM ...]   (positive = base to the left)
"""

import asyncio
import json
import sys

from hebbian_rua import StationClient

from grip import grip_slide
from inchworm import Inchworm, read_cart


async def main(post_mm: tuple[float, float], moves: list[float]) -> None:
    width = (read_cart() or {}).get("settings", {}).get("leg_width_meters", 0.04)
    async with StationClient() as station:
        async with station.holding_lease("grip slide") as lease:
            arm, moving = station.arm("arm"), lease.arm("arm")
            await Inchworm(station, lease).ensure_enabled()
            post = (post_mm[0] / 1000, post_mm[1] / 1000)
            for move in moves:
                report = await grip_slide(arm, moving, post, move, width=width)
                print(json.dumps(report), flush=True)
                if "post_now_mm" in report:
                    post = (report["post_now_mm"][0] / 1000, report["post_now_mm"][1] / 1000)
    cart = read_cart()
    print("GROUND TRUTH box x mm", round(cart["x"] * 1000, 1), "y", round(cart["y"] * 1000, 1), "yaw deg", round(cart["yaw"] * 57.3, 2))


if __name__ == "__main__":
    asyncio.run(main((float(sys.argv[1]), float(sys.argv[2])), [float(v) for v in sys.argv[3:]]))
