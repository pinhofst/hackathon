"""Compare the planner's friction prediction with five simulated runs (no station needed)."""

import math

import base_planner as bp


def lateral(peg, length, n=40):
    return [(peg[0], peg[1] - length * i / n) for i in range(n + 1)]


CASES = [
    ("sideways, pull line 0.09 m ahead", (-0.15, 0), lateral((0.24, 0.10), 0.191), (-6.1, 186.3, 1.91)),
    ("sideways, pull line 0.24 m ahead", (0.0, 0), lateral((0.24, 0.10), 0.191), (-19.0, 92.9, 21.08)),
    ("sideways, pull line 0.39 m ahead", (0.15, 0), lateral((0.24, 0.10), 0.192), (-12.6, 71.7, 16.72)),
    ("sideways, pull line through centre", (-0.24, 0), lateral((0.24, 0.07), 0.171), (-1.7, 170.7, -0.29)),
    ("rotate 15 deg about centre", (0.0, 0),
     bp.peg_path((0.235, 0.04), (0.0, 0.0), rotate=math.radians(15), steps=40), (-4.6, 29.7, 6.34)),
]

print(f"{'case':36s} {'simulated (x mm, y mm, yaw deg)':32s} {'predicted, per-axis':24s} predicted, isotropic")
for label, arm, path, simulated in CASES:
    one, two = bp.predict(path, arm, norm="l1"), bp.predict(path, arm, norm="l2")
    print(f"{label:36s} {str(simulated):32s} {str((one['x_mm'], one['y_mm'], one['yaw_degrees'])):24s} "
          f"{(two['x_mm'], two['y_mm'], two['yaw_degrees'])}")
