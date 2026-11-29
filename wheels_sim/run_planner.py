"""Planner strokes on the SIMULATED station.

python run_planner.py PEG_X_MM PEG_Y_MM ARM_IN_CART_X_MM  rotate DEGREES | translate DX_MM DY_MM  [...]
"""

import asyncio
import json
import math
import sys

from hebbian_rua import StationClient

from base_planner import push_peg
from inchworm import Inchworm


async def main(arguments: list[str]) -> None:
    peg = (float(arguments[0]) / 1000, float(arguments[1]) / 1000)
    arm_in_cart = (float(arguments[2]) / 1000, 0.0)
    rest = arguments[3:]
    async with StationClient() as station:
        async with station.holding_lease("planner stroke") as lease:
            worm = Inchworm(station, lease)
            while rest:
                if rest[0] == "rotate":
                    kwargs, rest = {"rotate": math.radians(float(rest[1]))}, rest[2:]
                else:
                    kwargs, rest = {"translate": (float(rest[1]) / 1000, float(rest[2]) / 1000)}, rest[3:]
                print(json.dumps(await push_peg(worm, peg, arm_in_cart, **kwargs)), flush=True)


if __name__ == "__main__":
    asyncio.run(main(sys.argv[1:]))
