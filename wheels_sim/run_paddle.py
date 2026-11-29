"""Paddle strokes on the SIMULATED station.

python run_paddle.py START_X START_Y STROKE_X STROKE_Y [PRESS_MM] [REPEATS]   (all mm, arm frame)
"""

import asyncio
import json
import sys

from hebbian_rua import StationClient

from inchworm import Inchworm, read_cart
from paddle import paddle


async def main(values: list[float]) -> None:
    start, stroke = (values[0] / 1000, values[1] / 1000), (values[2] / 1000, values[3] / 1000)
    press = (values[4] if len(values) > 4 else 12.0) / 1000
    repeats = int(values[5]) if len(values) > 5 else 1
    async with StationClient() as station:
        async with station.holding_lease("paddle") as lease:
            worm = Inchworm(station, lease)
            for _ in range(repeats):
                print(json.dumps(await paddle(worm, start, stroke, press=press)), flush=True)
    cart = read_cart()
    print("GROUND TRUTH base x mm", round(cart["x"] * 1000, 1), "y", round(cart["y"] * 1000, 1), "yaw deg", round(cart["yaw"] * 57.3, 2))


if __name__ == "__main__":
    asyncio.run(main([float(v) for v in sys.argv[1:]]))
