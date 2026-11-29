"""Grip-based moves on the SIMULATED box scene: python run_grip.py POST_MM MOVE_MM [MOVE_MM ...]"""

import asyncio
import json
import sys

from hebbian_rua import StationClient

from grip import grip_relocate
from inchworm import Inchworm, read_cart


async def main(post_mm: float, moves: list[float]) -> None:
    width = (read_cart() or {}).get("settings", {}).get("leg_width_meters", 0.04)
    async with StationClient() as station:
        async with station.holding_lease("grip relocate") as lease:
            arm, moving = station.arm("arm"), lease.arm("arm")
            await Inchworm(station, lease).ensure_enabled()
            post = post_mm / 1000
            for move in moves:
                report = await grip_relocate(arm, moving, post, move, width=width)
                print(json.dumps(report), flush=True)
                post = report["post_distance_mm"] / 1000
    cart = read_cart()
    print("GROUND TRUTH box x mm", round(cart["x"] * 1000, 1), "y", round(cart["y"] * 1000, 1), "yaw deg", round(cart["yaw"] * 57.3, 2))


if __name__ == "__main__":
    asyncio.run(main(float(sys.argv[1]), [float(v) for v in sys.argv[2:]]))
