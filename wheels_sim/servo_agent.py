"""Gemini finds and grips a post by looking, with no coordinates given.

The model sees the wrist camera and an outside camera every turn and has relative moves
only: nudge the open gripper, try to grip (the gripper reports whether it closed on
something), pull or push the base while holding, release. Where the post is, and how to
correct a miss, is the model's job; the pull itself stays in code (along the arm's plane,
with a load limit).

Usage (simulated station running, e.g. the box scene with a table leg):
  python servo_agent.py "Grip the orange table leg and pull the box 60 mm toward it." \\
      --camera sim_wrist --camera sim_overview
"""

import argparse
import asyncio
import json
import math

from hebbian_rua import RobotToolResult, RobotToolSpec
from hebbian_rua.client.contract.station_api import GraspOrientation

import carry
import grip
import skills
from gemini_config import MODEL
from inchworm import read_cart
from relocate_agent import FINISH, RelocateTools, run

NO_ARGUMENTS = {"type": "object", "properties": {}, "additionalProperties": False}
MOVE = RobotToolSpec(
    name="move_gripper",
    description=(
        "Nudge the gripper relative to where it is now, in millimetres: forward (away from the arm's "
        "base), left, up. At most 60 mm per call on each axis. The gripper keeps pointing forward and "
        "down with its jaws closing sideways. Returns the new tool position, or says the move is out of reach."
    ),
    parameters_schema={
        "type": "object",
        "properties": {name: {"type": "number", "minimum": -60, "maximum": 60} for name in ("forward_mm", "left_mm", "up_mm")},
        "required": ["forward_mm", "left_mm", "up_mm"],
        "additionalProperties": False,
    },
)
GRIP = RobotToolSpec(
    name="try_grip",
    description=("Close the gripper and report whether it closed on something. If it closed on nothing it "
                 "opens again, so adjust with move_gripper and retry."),
    parameters_schema=NO_ARGUMENTS,
)
PULL = RobotToolSpec(
    name="pull",
    description=("While gripping a fixed object: move the base toward it by distance_mm (negative pushes it "
                 "away). Reports how far the tool travelled while still holding, and the peak joint load."),
    parameters_schema={
        "type": "object",
        "properties": {"distance_mm": {"type": "number", "minimum": -150, "maximum": 150}},
        "required": ["distance_mm"],
        "additionalProperties": False,
    },
)
RELEASE = RobotToolSpec(name="release", description="Open the gripper and back away from what it held.",
                        parameters_schema=NO_ARGUMENTS)
INSTRUCTIONS = (
    "You control an SO-101 arm on a wheeled base with no motors. Nobody has measured where things are: "
    "use the camera images, which arrive with every observation. The wrist camera sits on the gripper and "
    "looks along the fingers, so an object straight ahead of the open jaws appears between the two fingers "
    "in that image; the other camera shows the scene from outside. To grip a post, nudge the open gripper "
    "with move_gripper until the post is between the fingers near their tips, then call try_grip. If it "
    "reports that it closed on nothing, look again, decide which way you were off, and correct with a small "
    "move. Prefer moves of 20 to 40 mm and look at the result each time. Once try_grip reports holding, use "
    "pull to move the base, then release. Call one tool per turn. When the task is done, or after eight "
    "failed grip attempts, call finish alone with a one-sentence report."
)
TILT_DEGREES = 60.0
START = [0.24, 0.0, 0.07]


class ServoTools(RelocateTools):
    tool_point: list[float] | None = None
    holding: bool = False
    grips: int = 0

    @property
    def tools(self) -> list[RobotToolSpec]:
        kept = [tool for tool in super().tools if tool.name in {"observe", "stop"}]
        return [*kept, MOVE, GRIP, PULL, RELEASE, FINISH]

    def _pose(self, point: list[float]):
        heading = math.atan2(point[1], point[0] - carry.PAN_AXIS_X)
        tilt = math.radians(TILT_DEGREES)
        approach = [math.sin(tilt) * math.cos(heading), math.sin(tilt) * math.sin(heading), -math.cos(tilt)]
        return GraspOrientation(approach=approach, jaw_yaw_radians=(heading + math.pi / 2) % (2 * math.pi)), approach, heading

    async def _ready(self) -> None:
        """Unfold and bring the open gripper to a start pose in front of the arm."""
        if self.tool_point is not None:
            return
        arm, moving = self.station.arm(self.arm), self.lease.arm(self.arm)
        await grip._unfold(arm, moving, 0.6)
        await moving.set_gripper(1.0)
        orientation, _, _ = self._pose(START)
        await moving.move_to_pose(START, orientation, max_joint_speed=0.5)
        self.tool_point = list(START)

    async def execute(self, calls, wrap=None, *, expected_revision=None, expected_revisions=None):
        await self._ready()
        handlers = {"move_gripper": self._move, "try_grip": self._grip, "pull": self._pull, "release": self._release}
        results: list[RobotToolResult] = []
        for call in calls:
            if call.name in handlers:
                try:
                    report, failed = await handlers[call.name](call.arguments or {})
                except (KeyError, TypeError, ValueError, RuntimeError) as error:
                    report, failed = {"error": str(error)}, True
                results.append(RobotToolResult(call, json.dumps(report), is_error=failed, data=report))
            else:
                results.extend(await super().execute([call], wrap))
        return results

    async def _move(self, arguments) -> tuple[dict, bool]:
        if self.holding:
            return {"error": "the gripper is holding something; use pull or release"}, True
        arm, moving = self.station.arm(self.arm), self.lease.arm(self.arm)
        step = [max(-60.0, min(60.0, float(arguments[name]))) / 1000 for name in ("forward_mm", "left_mm", "up_mm")]
        target = [self.tool_point[0] + step[0], self.tool_point[1] + step[1], self.tool_point[2] + step[2]]
        orientation, _, _ = self._pose(target)
        short = await skills._error_mm(arm, target, orientation)
        if short > 4.0:
            return {"moved": False, "reason": f"that point is out of reach by about {short:.0f} mm"}, True
        moved = await moving.move_to_pose(target, orientation, max_joint_speed=0.3)
        self.tool_point = list((await arm.state()).tool.position)
        return {"moved": moved.completed, "tool_mm": [round(v * 1000) for v in self.tool_point],
                "detail": None if moved.completed else moved.detail}, not moved.completed

    async def _grip(self, _arguments) -> tuple[dict, bool]:
        arm, moving = self.station.arm(self.arm), self.lease.arm(self.arm)
        self.grips += 1
        await moving.set_gripper(0.0)
        opening = (await arm.state()).gripper_opening or 0.0
        self.holding = opening > grip.HOLDING_OPENING
        if not self.holding:
            await moving.set_gripper(1.0)
        return {"holding": self.holding, "gripper_opening": round(opening, 3), "attempt": self.grips,
                "note": "holding something" if self.holding else "closed on nothing and reopened"}, not self.holding

    async def _pull(self, arguments) -> tuple[dict, bool]:
        if not self.holding:
            return {"error": "nothing is gripped; use try_grip first"}, True
        arm, moving = self.station.arm(self.arm), self.lease.arm(self.arm)
        distance = float(arguments["distance_mm"]) / 1000
        start = list((await arm.state()).tool.position)
        orientation, _, heading = self._pose(start)
        along = (math.cos(heading), math.sin(heading))
        before = read_cart()
        steps = max(1, math.ceil(abs(distance) / grip.STEP_METERS))
        peak, reason = 0.0, "reached the requested distance"
        for index in range(1, steps + 1):
            travel = distance * index / steps
            target = [start[0] - along[0] * travel, start[1] - along[1] * travel, start[2]]
            moved = await moving.move_to_pose(target, orientation, max_joint_speed=0.3)
            loads = await grip._loads()
            peak = max(peak, max(loads.values(), default=0.0))
            if not moved.completed:
                reason = f"RUA stopped the move: {moved.detail}"
                break
            if peak > 60.0:
                reason = "effort limit: a joint passed 60 % of rated load"
                break
        state = await arm.state()
        self.holding = (state.gripper_opening or 0.0) > grip.HOLDING_OPENING
        here = state.tool.position
        travelled = ((start[0] - here[0]) * along[0] + (start[1] - here[1]) * along[1]) * 1000
        self.tool_point = list(here)
        report = {"tool_travel_mm": round(travelled, 1), "still_holding": self.holding, "stopped_because": reason,
                  "peak_joint_effort_percent": round(peak, 1)}
        after = read_cart()
        if before and after:
            report["simulator_ground_truth_mm"] = round(math.hypot(after["x"] - before["x"], after["y"] - before["y"]) * 1000, 1)
        return report, not self.holding

    async def _release(self, _arguments) -> tuple[dict, bool]:
        arm, moving = self.station.arm(self.arm), self.lease.arm(self.arm)
        await moving.set_gripper(1.0)
        here = list((await arm.state()).tool.position)
        orientation, approach, _ = self._pose(here)
        await moving.move_to_pose(skills._back(here, approach, 0.05), orientation, max_joint_speed=0.3)
        self.holding = False
        self.tool_point = list((await arm.state()).tool.position)
        return {"released": True}, False


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("task", nargs="?", default="Grip the orange table leg and pull the box 60 mm toward it, then release.")
    parser.add_argument("--model", default=MODEL)
    parser.add_argument("--camera", action="append", default=[])
    parser.add_argument("--max-turns", type=int, default=20)
    options = parser.parse_args()
    asyncio.run(run(options.task, options.model, options.camera, 250.0, options.max_turns, ServoTools, INSTRUCTIONS))
