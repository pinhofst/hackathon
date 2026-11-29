"""Touch a peg's near face to measure its X, on the SIMULATED station.

python run_probe.py PEG_Y_MM [GUESS_X_MM]   (peg in the arm frame; prints the trace and the truth)
"""

import asyncio
import json
import sys

from hebbian_rua import StationClient

from base_planner import probe_peg_x
from inchworm import Inchworm, read_cart


async def main(y: float, x: float) -> None:
    async with StationClient() as station:
        async with station.holding_lease("probe") as lease:
            worm = Inchworm(station, lease)
            before = read_cart()
            report = await probe_peg_x(worm, (x / 1000, y / 1000), verbose=True)
            after = read_cart()
    s = after["settings"]
    print(json.dumps(report))
    print("truth: peg x in arm frame about", round((s["peg_x_meters"] - after["x"]) * 1000, 1),
          "stand moved x", round((after["x"] - before["x"]) * 1000, 1), "y", round((after["y"] - before["y"]) * 1000, 1))


if __name__ == "__main__":
    asyncio.run(main(float(sys.argv[1]), float(sys.argv[2]) if len(sys.argv) > 2 else 240.0))
