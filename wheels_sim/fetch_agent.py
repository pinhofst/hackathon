"""Use case: Gemini fetches a cube that a fixed-base arm cannot reach.

The cube sits on the desk beyond the arm's reach. Gemini chooses among coded skills:
locate_object, pick, relocate(distance_mm), place_on_tray. It has to notice the shortfall
pick reports, pull the base in by a distance it chooses, pick again and deliver. When it
finishes, a separate Gemini call judges the claim from before and after overview images.

Usage (simulated station running):
  python fetch_agent.py [--model NAME] [--camera sim_wrist] [--max-turns 12] [--no-judge]
      [--no-ground-truth --object-mm 540 0 55 --tray-mm 0 -170]
With --no-ground-truth (or no cart_state.json) locate_object reports the given cube position
minus the distance relocate reported (dead reckoning), as it would have to on hardware.
"""

import argparse
import asyncio
import json

from hebbian_rua import RobotToolCall, RobotToolResult, RobotToolSpec

import estimate
import skills
from gemini_config import MODEL
from judge import judge
from relocate_agent import FINISH, RELOCATE, RelocateTools, run

NO_ARGUMENTS = {"type": "object", "properties": {}, "additionalProperties": False}
LOCATE = RobotToolSpec(
    name="locate_object",
    description=(
        "Where the green cube is right now, in the arm's frame in millimetres, with its size and "
        "the tray spot on the stand. Call it again after relocate: the base moved, so the cube's "
        "coordinates changed."
    ),
    parameters_schema=NO_ARGUMENTS,
)
PICK = RobotToolSpec(
    name="pick",
    description=(
        "Grasp the cube centred at the given point (arm frame, millimetres) and lift it. If the "
        "point is out of reach nothing moves and the result gives shortfall_mm: how much nearer "
        "the cube must be. Otherwise it reports whether the gripper is holding something."
    ),
    parameters_schema={
        "type": "object",
        "properties": {name: {"type": "number"} for name in ("x_mm", "y_mm", "z_mm")},
        "required": ["x_mm", "y_mm", "z_mm"],
        "additionalProperties": False,
    },
)
PLACE = RobotToolSpec(
    name="place_on_tray",
    description="Carry the held cube to the tray spot on the stand and release it there.",
    parameters_schema=NO_ARGUMENTS,
)
TASK = "Bring the green cube from the desk to the tray spot on the stand."
CLAIM = "The green cube moved from the desk onto the blue circle on the surface the robot arm is mounted on."
OVERVIEW = "sim_overview"
INSTRUCTIONS = (
    "You control an SO-101 arm clamped to a laptop stand on casters, in front of a desk. "
    "Coordinates are in the arm's own frame: +X forward toward the desk, +Y left, +Z up. The "
    "stand has no motors. relocate(distance_mm) hooks the gripper on a fixed bar on the desk and "
    "drags the stand: positive moves it toward the desk, at most about 130 mm in total, and it "
    "needs an empty gripper. After relocate everything on the desk is nearer in the arm's frame "
    "by the distance moved, so call locate_object again before using coordinates. pick tells you "
    "the shortfall when a point is out of reach; move a little more than the shortfall, since "
    "relocate tends to stop a few millimetres short. Call one tool per turn. When the cube is on "
    "the tray, or you cannot proceed, call finish alone with a one-sentence report."
)


class FetchTools(RelocateTools):
    plan: skills.GraspPlan | None = None
    before_jpeg: bytes | None = None
    use_judge: bool = True
    where: estimate.ObjectEstimate = estimate.ObjectEstimate()

    @property
    def tools(self) -> list[RobotToolSpec]:
        kept = [tool for tool in super().tools if tool.name in {"observe", "stop"}]
        return [*kept, LOCATE, PICK, RELOCATE, PLACE, FINISH]

    async def execute(self, calls, wrap=None, *, expected_revision=None, expected_revisions=None):
        if self.use_judge and self.before_jpeg is None:
            self.before_jpeg = (await self.station.camera_jpeg(OVERVIEW)).jpeg
        results: list[RobotToolResult] = []
        for call in calls:
            if call.name == "locate_object":
                results.append(self._locate(call))
            elif call.name == "pick":
                results.append(await self._pick(call))
            elif call.name == "place_on_tray":
                results.append(await self._place(call))
            else:
                results.extend(await super().execute([call], wrap))
                if call.name == "finish" and self.use_judge:
                    after = (await self.station.camera_jpeg(OVERVIEW)).jpeg
                    verdict = await judge(self.before_jpeg, after, CLAIM)
                    print("JUDGE:", json.dumps(verdict), flush=True)
        return results

    async def _relocate(self, call: RobotToolCall) -> RobotToolResult:
        result = await super()._relocate(call)
        if isinstance(result.data, dict) and "moved_mm" in result.data:
            self.where.after_relocate(result.data["moved_mm"])
        return result

    def _locate(self, call: RobotToolCall) -> RobotToolResult:
        try:
            cube = self.where.object_m()
        except (KeyError, TypeError):
            text = "No object position is available"
            return RobotToolResult(call, text, is_error=True, data=text)
        report = {
            "cube_centre_mm": [round(value * 1000) for value in cube],
            "cube_edge_mm": round(self.where.width_m() * 1000),
            "tray_spot_mm": [round(value * 1000) for value in self.where.tray_m()],
            "source": self.where.source(),
        }
        return RobotToolResult(call, json.dumps(report), is_error=False, data=report)

    async def _pick(self, call: RobotToolCall) -> RobotToolResult:
        try:
            point = [float(call.arguments[name]) / 1000 for name in ("x_mm", "y_mm", "z_mm")]
        except (KeyError, TypeError, ValueError) as error:
            return RobotToolResult(call, f"bad arguments: {error}", is_error=True, data=str(error))
        tray, width = self.where.tray_m(), self.where.width_m()
        arm, moving = self.station.arm(self.arm), self.lease.arm(self.arm)
        plan, shortfall = await skills.plan_grasp(arm, point, tray, width)
        if plan is None:
            report = {"reachable": False, "shortfall_mm": round(shortfall, 1), "moved": False}
            return RobotToolResult(call, json.dumps(report), is_error=True, data=report)
        report = {"reachable": True, **await skills.pick(arm, moving, plan)}
        self.plan = plan if report.get("holding") else None
        return RobotToolResult(call, json.dumps(report), is_error=not report.get("holding"), data=report)

    async def _place(self, call: RobotToolCall) -> RobotToolResult:
        if self.plan is None:
            text = "Nothing is held: pick the cube first"
            return RobotToolResult(call, text, is_error=True, data=text)
        arm, moving = self.station.arm(self.arm), self.lease.arm(self.arm)
        report = await skills.place(arm, moving, self.plan)
        if report.get("released"):
            self.plan = None
        return RobotToolResult(call, json.dumps(report), is_error=not report.get("released"), data=report)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("task", nargs="?", default=TASK)
    parser.add_argument("--model", default=MODEL)
    parser.add_argument("--camera", action="append", default=[])
    parser.add_argument("--bar-mm", type=float, default=250.0)
    parser.add_argument("--max-turns", type=int, default=12)
    parser.add_argument("--no-judge", action="store_true")
    estimate.add_arguments(parser)
    options = parser.parse_args()
    FetchTools.where = estimate.from_arguments(options)
    FetchTools.use_judge = not options.no_judge
    asyncio.run(run(options.task, options.model, options.camera, options.bar_mm,
                    options.max_turns, FetchTools, INSTRUCTIONS))
