"""Print the SIMULATED arm's tool position, joints and efforts, and the cart ground truth."""

import json

from inchworm import read_cart, read_raw_state

arm = read_raw_state()
print(json.dumps({key: arm.get(key) for key in ("mode", "measured_joints", "measured_joint_efforts")}))
print("tool", json.dumps((arm.get("tool") or {}).get("position")))
print("cart", json.dumps({k: v for k, v in (read_cart() or {}).items() if k != "settings"}))
