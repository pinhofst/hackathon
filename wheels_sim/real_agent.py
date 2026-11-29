"""Gemini moves the wheeled box by touching a fixed table leg: push_off and pull_in.

Both strokes start from a grasp pose a person showed by hand (real_test.py limp, then teach).
Safety follows real_test.py: a station that is not the simulator is refused unless --real is
given, and without --execute every tool returns its plan and "dry run, nothing moved", so the
whole agent loop can be rehearsed on the real arm without motion.

  python real_agent.py "Push the box 60 mm back from the table leg in two pushes of 30 mm, then report." \\
      --taught taught_grasp.json [--width-mm 50] [--camera NAME ...] [--max-turns 8] \\
      [--real] [--execute] [--effort-limit 60] [--speed 0.3]
"""

import argparse
import asyncio
import json
import math

from hebbian_rua import RobotToolCall, RobotToolResult, RobotToolSpec, StationClient
from hebbian_rua.client.contract.station_api import QuaternionOrientation

import carry
import grip
import skills
from gemini_config import MODEL
from inchworm import Inchworm, read_cart
from real_test import station_kind
from relocate_agent import FINISH, RelocateTools, Usage, ask, load_key

MAX_STROKES = 3
SHORT_FRACTION = 0.3
DISTANCE = {
    "type": "object",
    "properties": {"distance_mm": {"type": "number", "minimum": 10, "maximum": 80}},
    "required": ["distance_mm"],
    "additionalProperties": False,
}
PUSH = RobotToolSpec(
    name="push_off",
    description=(
        "Push the box away from the table leg by distance_mm (10 to 80). No grasp: the claw closes, "
        "touches the leg's near face and extends, so the box rolls back. Works even when the leg is "
        "off to one side. The result reports travel measured from the arm's joints (pushed_mm), the "
        "peak joint load in percent of rated, and why the stroke stopped. Call it alone."
    ),
    parameters_schema=DISTANCE,
)
PULL = RobotToolSpec(
    name="pull_in",
    description=(
        "Pull the box toward the table leg by distance_mm (10 to 80): the open claw goes around the "
        "leg, closes on it and draws back, then lets go. Only works when the leg is dead ahead of the "
        "arm and square to the claw (a flat face); otherwise the leg slips out. The result reports "
        "travel measured from the arm's joints (moved_mm), the peak joint load in percent of rated, "
        "and why the stroke stopped. Call it alone."
    ),
    parameters_schema=DISTANCE,
)
INSTRUCTIONS = (
    "You control an SO-101 arm clamped on a wheeled storage box. The box has no motors; it moves only "
    "when the arm pushes against or pulls on a fixed table leg, using push_off (box rolls away from the "
    "leg) or pull_in (box rolls toward it; only when the leg is dead ahead and square to the claw). "
    "Call one tool per turn. At most 3 strokes per run. If a stroke result says STOP (effort limit, a "
    "stop by the safety layer, under 30 % of the requested travel, or the leg slipped), do not retry: "
    "call finish and report it. A result saying 'dry run, nothing moved' is a rehearsal: treat the plan "
    "as the outcome and do not repeat the call. When done, call finish alone with one sentence stating "
    "the travel measured by the joints and the peak joint load per stroke, and that the actual travel "
    "must be confirmed with a ruler or the camera."
)


class RealTools(RelocateTools):
    taught: dict | None = None
    width_mm: float = 50.0
    live: bool = False  # True only with --execute
    effort_limit: float = 60.0
    speed: float = 0.3
    strokes: int = 0
    stroke_cameras: list[str] = []

    @property
    def tools(self) -> list[RobotToolSpec]:
        kept = [tool for tool in RelocateTools.tools.fget(self) if tool.name in {"observe", "stop"}]
        return [*kept, PUSH, PULL, FINISH]

    async def execute(self, calls, wrap=None, *, expected_revision=None, expected_revisions=None):
        results: list[RobotToolResult] = []
        for call in calls:
            if call.name in {"push_off", "pull_in"}:
                results.append(await self._stroke(call))
            else:
                results.extend(await super().execute([call], wrap))
        return results

    def _along(self) -> tuple[float, float]:
        tool = self.taught["position"]
        heading = math.atan2(tool[1], tool[0] - carry.PAN_AXIS_X)
        return math.cos(heading), math.sin(heading)

    async def _check_reach(self, kind: str, distance: float) -> str | None:
        """Preview only: is every pose of this stroke reachable from the current taught point?"""
        arm = self.station.arm(self.arm)
        tool = list(self.taught["position"])
        orientation = QuaternionOrientation(quaternion=list(self.taught["quaternion"]))
        approach = grip.approach_of(self.taught["quaternion"])
        along = self._along()

        def shifted(point, metres):
            return [point[0] + along[0] * metres, point[1] + along[1] * metres, point[2]]

        if kind == "push_off":
            face = shifted(tool, -(self.width_mm / 2000 + 0.005))
            start = shifted(face, -0.03)
            checks = [(skills._back(start, approach, 0.03), 5.0, "the start of the push"),
                      (shifted(face, distance / 1000), 5.0, "the end of the push")]
        else:
            checks = [(skills._back(tool, approach), 5.0, "the approach to the grasp"),
                      (tool, 5.0, "the grasp"),
                      (shifted(tool, -distance / 1000), 3.0, "the end of the pull")]
        for point, tolerance, label in checks:
            error = await skills._error_mm(arm, point, orientation)
            if error > tolerance:
                return f"{label} is out of reach (off by {error:.0f} mm); nothing moved"
        return None

    async def _stroke(self, call: RobotToolCall) -> RobotToolResult:
        kind = call.name
        try:
            distance = float((call.arguments or {})["distance_mm"])
        except (KeyError, TypeError, ValueError) as error:
            return self._result(call, {"error": f"distance_mm missing or not a number: {error}"}, True)
        if not 10 <= distance <= 80:
            return self._result(call, {"error": "distance_mm must be within 10..80; nothing moved"}, True)
        if self.strokes >= MAX_STROKES:
            return self._result(call, {"error": f"already {MAX_STROKES} strokes this run; nothing moved. Call finish."}, True)
        tool = self.taught["position"]
        plan = {"stroke": kind, "requested_mm": distance, "leg_at_tool_mm": [round(v * 1000) for v in tool],
                "direction_xy": [round(v, 3) for v in self._along()]}
        if (problem := await self._check_reach(kind, distance)):
            return self._result(call, {**plan, "error": problem}, True)
        if not self.live:
            return self._result(call, {**plan, "result": "dry run, nothing moved"}, False)
        self.strokes += 1
        await self.worm.ensure_enabled()
        arm, moving = self.station.arm(self.arm), self.lease.arm(self.arm)
        before = read_cart()
        if kind == "push_off":
            report = await grip.push_post(
                arm, moving, list(tool), QuaternionOrientation(quaternion=list(self.taught["quaternion"])),
                grip.approach_of(self.taught["quaternion"]), distance, width=self.width_mm / 1000,
                speed=self.speed, effort_limit=self.effort_limit)
            travel = float(report.get("pushed_mm", 0.0))
            sign = 1.0
        else:
            report = await grip.grip_relocate(arm, moving, tool[0], distance, speed=self.speed,
                                              effort_limit=self.effort_limit, taught=self.taught)
            travel = float(report.get("moved_mm", 0.0))
            sign = -1.0
        after = read_cart()
        report.pop("simulator_ground_truth_mm", None)  # the model must not lean on simulator-only truth
        if before and after:
            print(f"  [simulator ground truth] box x moved {(after['x'] - before['x']) * 1000:+.1f} mm, "
                  f"y {(after['y'] - before['y']) * 1000:+.1f} mm", flush=True)
        # The leg is fixed: after a push it is further along the stroke line, after a pull nearer.
        along = self._along()
        if travel > 0:
            self.taught = {**self.taught, "position": [tool[0] + sign * along[0] * travel / 1000,
                                                       tool[1] + sign * along[1] * travel / 1000, tool[2]]}
        reason = str(report.get("stopped_because", ""))
        stop = None
        if reason.startswith("effort limit"):
            stop = f"STOP: {reason}. Do not retry; finish and report."
        elif reason.startswith("RUA stopped") or "approach stopped" in reason:
            stop = f"STOP: RUA stopped the move ({reason}). Do not retry; finish and report."
        elif travel < SHORT_FRACTION * distance:
            stop = (f"STOP: only {travel:.1f} mm of {distance:.0f} mm requested (under 30 %): {reason}. "
                    "Do not retry; finish and report.")
        out = {**plan, **report, "joint_measured_travel_mm": round(travel, 1),
               "leg_now_at_tool_mm": [round(v * 1000) for v in self.taught["position"]],
               "strokes_used": self.strokes, "strokes_left": MAX_STROKES - self.strokes,
               "note": "travel is from joint state; confirm with a ruler or the camera"}
        if stop:
            out["status"] = stop
        return await self._with_cameras(call, out, stop is not None)

    async def _with_cameras(self, call, out: dict, failed: bool) -> RobotToolResult:
        cameras: dict[str, bytes] = {}
        for name in self.stroke_cameras:
            try:
                cameras[name] = (await self.station.camera_jpeg(name)).jpeg
            except Exception as error:  # the joint-state report stands without the image
                out[f"camera_{name}"] = f"unavailable: {error}"
        self.reports.append(out)
        return RobotToolResult(call, json.dumps(out), is_error=failed, data=out, cameras=cameras)

    def _result(self, call, out: dict, failed: bool) -> RobotToolResult:
        return RobotToolResult(call, json.dumps(out), is_error=failed, data=out)


async def main(options) -> None:
    from google import genai
    from hebbian_rua.client.llm.gemini import GeminiInteractionRobotTools

    load_key()
    async with StationClient() as station:
        if options.taught:
            with open(options.taught) as handle:
                taught = json.load(handle)
        else:
            # No grasp shown by hand: a rough estimate of the leg's distance straight ahead is enough,
            # because the push starts short of the leg and stops on joint load. Preview only.
            carry.TILTS_DEGREES = (60, 50, 70, 40)
            reach = options.anchor_mm / 1000 - carry.PAN_AXIS_X
            bearing = math.radians(options.bearing_deg)
            found, shortfall = await carry._plan(station.arm("arm"), [carry.PAN_AXIS_X + reach * math.cos(bearing), reach * math.sin(bearing),
                                                                      options.height_mm / 1000], 0.0, skills.RETREAT_METERS)
            if found is None:
                print(f"refused: a leg {options.anchor_mm:.0f} mm ahead is out of reach by {shortfall:.0f} mm")
                return
            pose = (await station.arm("arm").preview_pose(found[1], found[2])).outcome.pose
            taught = {"position": list(pose.position), "quaternion": list(pose.quaternion)}
            print("leg estimate (tool mm):", [round(v * 1000) for v in taught["position"]], flush=True)
        robot_name, simulated = await station_kind(station)
        print("station:", json.dumps({"robot": robot_name, "simulated": simulated}), flush=True)
        if not simulated and not options.real:
            print("refused: this looks like a real arm; add --real when you mean it")
            return
        print("mode:", "EXECUTE (the arm will move)" if options.execute else "dry run, nothing will move", flush=True)
        async with station.holding_lease(options.task, required_cameras=options.camera) as lease:
            robot = RealTools(station, lease, "arm", options.camera)
            robot.worm = Inchworm(station, lease)
            robot.reports = []
            robot.stroke_cameras = list(options.camera)
            robot.taught, robot.width_mm = taught, options.width_mm
            robot.live, robot.effort_limit, robot.speed = options.execute, options.effort_limit, options.speed
            if options.execute:
                await robot.worm.ensure_enabled()
            adapter = GeminiInteractionRobotTools(robot)
            pending = [{"type": "user_input", "content": [{"type": "text", "text": options.task}]}]
            continuation: dict[str, str] = {}
            instructions = INSTRUCTIONS + " Robot context: " + json.dumps(await robot.context())
            usage = Usage()
            async with genai.Client().aio as client:
                for turn_number in range(1, options.max_turns + 1):
                    # A dry run leaves the arm as it is (possibly disabled), so it must not wait for it to hold.
                    observation = await adapter.observe(wait_for_recovery=options.execute)
                    pending.append(observation.message)
                    response = await ask(client, model=options.model, stream=False, system_instruction=instructions,
                                         tools=adapter.tools, store=True, input=pending, **continuation)
                    usage.add(response)
                    turn = await adapter.execute(response, expected_revisions=observation.revisions)
                    for result in turn.results:
                        print(f"[turn {turn_number}] {result.call.name}"
                              f"({json.dumps(result.call.arguments)}) -> {result.text[:700]}", flush=True)
                    continuation = {"previous_interaction_id": response.id}
                    pending = turn.messages
                    if robot.finish_reason is not None:
                        print("FINISHED:", robot.finish_reason)
                        break
                    if not turn.results:
                        print("MODEL:", response.output_text or "")
                        break
                    if any(result.halt for result in turn.results):
                        print("Stopped after a hard fault.")
                        break
                else:
                    print(f"Stopped after {options.max_turns} turns without finish.")
            print(usage.line(), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("task")
    parser.add_argument("--taught", default=None, help="grasp pose file written by real_test.py teach (optional)")
    parser.add_argument("--anchor-mm", type=float, default=320.0, help="without --taught: rough distance of the leg straight ahead")
    parser.add_argument("--height-mm", type=float, default=50.0, help="without --taught: push height above the mounting surface")
    parser.add_argument("--bearing-deg", type=float, default=0.0, help="without --taught: direction of the leg, degrees to the arm's left (0 = straight ahead)")
    parser.add_argument("--width-mm", type=float, default=50.0, help="leg width along the push direction")
    parser.add_argument("--camera", action="append", default=[], help="camera whose JPEG goes with each stroke result")
    parser.add_argument("--max-turns", type=int, default=8)
    parser.add_argument("--model", default=MODEL)
    parser.add_argument("--real", action="store_true", help="allow a station that is not the simulator")
    parser.add_argument("--execute", action="store_true", help="actually move; without it every stroke is a dry run")
    parser.add_argument("--effort-limit", type=float, default=60.0, help="stop when a joint passes this load, percent")
    parser.add_argument("--speed", type=float, default=0.3, help="joint speed limit, rad/s")
    asyncio.run(main(parser.parse_args()))
