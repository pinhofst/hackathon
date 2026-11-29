"""Locking pair gait, SIMULATION ONLY: python test_pair.py [CYCLES] [STROKE_MM]

Scene: box_floor_env.sh with WHEELS_PARTNER=1, WHEELS_CASTERS unset (lumped brakes),
WHEELS_OBJECT_DISTANCE=0, WHEELS_BAR_DISTANCE=0.36. Base A carries the arm; base B (no arm, no
motors) carries a post 360 mm ahead of it. Nothing is fixed. The arm grips B's post once and
keeps it. Each cycle: (a) brake B, free A, pull: A rolls toward B; (b) brake A, free B, push:
B rolls away from A. The post comes back to the same place in the arm's frame, so it stays
inside the reach window (tool 260 to 360 mm ahead) however many cycles run.
"""

import asyncio
import json
import math
import os
import sys
import time

from hebbian_rua import StationClient

import carry
import grip
import skills
from inchworm import SOCKETS, Inchworm, read_cart


def set_brakes(a: bool, b: bool, timeout: float = 5.0) -> None:
    """Ask the simulator to lock or free each base, and wait until it reports it has."""
    path, scratch = SOCKETS / "brakes.json", SOCKETS / "brakes.json.tmp"
    scratch.write_text(json.dumps({"a": a, "b": b}))
    os.replace(scratch, path)
    end = time.time() + timeout
    while time.time() < end:
        if (read_cart() or {}).get("brakes") == {"a": a, "b": b}:
            return
        time.sleep(0.05)
    raise RuntimeError("the simulator did not apply the brakes; is WHEELS_PARTNER=1 set?")


def truth() -> tuple[float, float]:
    cart = read_cart()
    return cart["x"] * 1000, cart["partner_x"] * 1000


class Holder:
    """Grip the post once, then move the tool along the arm's plane while holding it."""

    def __init__(self, arm, moving, speed: float = 0.3, effort_limit: float = 60.0) -> None:
        self.arm, self.moving, self.speed, self.effort_limit = arm, moving, speed, effort_limit

    async def grip(self, post_distance: float, width: float = 0.04, height: float = 0.06) -> str | None:
        saved, carry.TILTS_DEGREES = carry.TILTS_DEGREES, grip.GRIP_TILTS_DEGREES
        try:
            found, shortfall = await carry._plan(self.arm, [post_distance, 0.0, height], width, skills.RETREAT_METERS)
        finally:
            carry.TILTS_DEGREES = saved
        if found is None:
            return f"the post is out of reach by {shortfall:.0f} mm"
        _, tool, self.orientation, self.approach = found
        heading = math.atan2(tool[1], tool[0] - carry.PAN_AXIS_X)
        self.along = (math.cos(heading), math.sin(heading))
        if (problem := await grip._unfold(self.arm, self.moving, self.speed)):
            return problem
        await self.moving.set_gripper(1.0)
        for position in (skills._back(tool, self.approach), tool):
            moved = await self.moving.move_to_pose(position, self.orientation, max_joint_speed=self.speed)
            if not moved.completed:
                return f"approach stopped: {moved.detail}"
        await self.moving.set_gripper(0.0)
        if ((await self.arm.state()).gripper_opening or 0.0) <= grip.HOLDING_OPENING:
            return "the gripper closed on nothing"
        self.target = list(tool)
        return None

    async def stroke(self, distance_mm: float) -> dict:
        """Move the tool distance_mm toward the arm base (negative: away), still holding."""
        start = list((await self.arm.state()).tool.position)
        origin = list(self.target)
        steps = max(1, math.ceil(abs(distance_mm) / 1000 / grip.STEP_METERS))
        reason, peak = "reached", 0.0
        for index in range(1, steps + 1):
            travel = distance_mm / 1000 * index / steps
            target = [origin[0] - self.along[0] * travel, origin[1] - self.along[1] * travel, origin[2]]
            moved = await self.moving.move_to_pose(target, self.orientation, max_joint_speed=self.speed)
            self.target = target
            loads = await grip._loads()
            peak = max(peak, max(loads.values(), default=0.0))
            if not moved.completed:
                reason = f"RUA stopped the move: {moved.detail}"
                break
            if max(loads.values(), default=0.0) > self.effort_limit:
                reason = f"effort limit: {max(loads, key=loads.get)}"
                break
        state = await self.arm.state()
        here = state.tool.position
        joint_mm = ((start[0] - here[0]) * self.along[0] + (start[1] - here[1]) * self.along[1]) * 1000
        return {"joint_mm": round(joint_mm, 1), "peak_load_percent": round(peak, 1), "stopped_because": reason,
                "holding": (state.gripper_opening or 0.0) > grip.HOLDING_OPENING}

    async def release(self) -> None:
        await self.moving.set_gripper(1.0)
        here = list((await self.arm.state()).tool.position)
        await self.moving.move_to_pose(skills._back(here, self.approach), self.orientation, max_joint_speed=self.speed)


async def gait(holder: Holder, cycles: int, stroke_mm: float = 100.0, release: bool = True) -> dict:
    """Grip B's post (if not already holding) and run the locking-pair gait; ground truth in the result."""
    cart = read_cart() or {}
    if "partner_x" not in cart:
        raise RuntimeError("no partner in this scene: start the simulator with WHEELS_PARTNER=1")
    a0, b0 = truth()
    print(f"START ground truth: A x {a0:.1f} mm, B x {b0:.1f} mm", flush=True)
    peak_all, slips, halves = 0.0, [], []
    if not getattr(holder, "holding", False):
        set_brakes(a=True, b=True)  # nothing rolls while the gripper closes
        if (problem := await holder.grip(cart["settings"].get("bar_distance_meters", 0.36))):
            raise RuntimeError(f"grip failed: {problem}")
        holder.holding = True
    for cycle in range(1, cycles + 1):
        for half, (lock_a, lock_b, move, mover) in enumerate(
                ((False, True, stroke_mm, "A"), (True, False, -stroke_mm, "B"))):
            set_brakes(a=lock_a, b=lock_b)
            a_before, b_before = truth()
            result = await holder.stroke(move)
            set_brakes(a=True, b=True)
            a_after, b_after = truth()
            da, db = a_after - a_before, b_after - b_before
            true = da if mover == "A" else db
            anchor = db if mover == "A" else da
            slip = abs(result["joint_mm"]) - abs(true)
            slips.append(slip)
            peak_all = max(peak_all, result["peak_load_percent"])
            label = f"{cycle}{'ab'[half]}"
            print(f"HALF {label} ({'pull, B braked' if mover == 'A' else 'push, A braked'}): "
                  f"A x {a_after - a0:.1f} mm (d {da:+.1f}), B x {b_after - b0:.1f} mm (d {db:+.1f}); "
                  f"joint {result['joint_mm']:+.1f} mm, true {mover} {true:+.1f} mm, slip {slip:+.1f} mm, "
                  f"anchor crept {anchor:+.1f} mm, peak load {result['peak_load_percent']} %, "
                  f"{result['stopped_because']}, holding={result['holding']}", flush=True)
            halves.append({"half": label, "a_mm": round(a_after - a0, 1), "b_mm": round(b_after - b0, 1),
                           "joint_mm": result["joint_mm"], "slip_mm": round(slip, 1),
                           "peak_load_percent": result["peak_load_percent"]})
            if not result["holding"] or result["stopped_because"] != "reached":
                holder.holding = result["holding"]
                return {"completed": False, "stopped_because": result["stopped_because"], "halves": halves}
    if release:
        await holder.release()
        holder.holding = False
    a1, b1 = truth()
    print(f"TOTAL ground truth: A advanced {a1 - a0:.1f} mm, B advanced {b1 - b0:.1f} mm in {cycles} cycles; "
          f"peak joint load {peak_all} %; slip per half-cycle {min(slips):+.1f} to {max(slips):+.1f} mm", flush=True)
    return {"completed": True, "a_advanced_mm": round(a1 - a0, 1), "b_advanced_mm": round(b1 - b0, 1),
            "peak_load_percent": peak_all, "halves": halves,
            "verified_by": "simulator ground truth (cart_state.json); joint_mm is tool travel from joint state"}


async def main(cycles: int, stroke_mm: float) -> None:
    async with StationClient() as station:
        async with station.holding_lease("locking pair") as lease:
            await Inchworm(station, lease).ensure_enabled()
            result = await gait(Holder(station.arm("arm"), lease.arm("arm")), cycles, stroke_mm)
    if not result["completed"]:
        raise SystemExit(f"STOPPED: {result['stopped_because']}")


if __name__ == "__main__":
    asyncio.run(main(int(sys.argv[1]) if len(sys.argv) > 1 else 3, float(sys.argv[2]) if len(sys.argv) > 2 else 100.0))
