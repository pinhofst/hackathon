"""Gemini moves a cube along the desk with two arms on one wheeled base: one holds, one paddles.

SIMULATION ONLY (restart_two_arms.sh, bimanual profile). Usage:
  python two_arms_agent.py "Move the green cube ..." [--model NAME] [--max-turns 10]

Desk coordinates (mm) are fixed to the desk: the left arm's base frame where the base started.
The cube's position comes from simulator ground truth, standing in for a camera.
"""

import argparse
import asyncio
import json
import math
import urllib.request
from collections.abc import Mapping, Sequence

from hebbian_rua import RobotToolCall, RobotToolResult, RobotTools, RobotToolSpec, StationClient

import carry
import grip
from gemini_config import MODEL
from inchworm import STATE_URL, Inchworm, read_cart
from paddle import paddle
from relocate_agent import FINISH, Usage, ask, load_key
from test_two_arms import CUBE_Z, OffsetArm, edge_x

ARMS = {"type": "string", "enum": ["left", "right"]}
TARGET_DESK_MM = (300.0, 500.0)


def _spec(name: str, description: str, properties: dict) -> RobotToolSpec:
    return RobotToolSpec(name=name, description=description, parameters_schema={
        "type": "object", "properties": properties, "required": list(properties), "additionalProperties": False})


LOOK = _spec("look", "Report where the cube is (desk mm), which arm holds it, how far the base has travelled, "
             "where each arm's base is on the desk, and the target spot. Call alone.", {})
PICK = _spec("pick", "That arm grasps the cube and lifts it clear of the desk. Refused, with the shortfall, "
             "when the cube is out of that arm's reach. Call alone.", {"arm": ARMS})
TRAVEL = _spec("travel", "The named arm presses its closed fingers on the desk and drags, rolling the whole base "
               "along the desk (+ is toward larger desk y) by about distance_mm; the other arm keeps holding. "
               "Refused if the paddling arm is the one holding the cube. Call alone.",
               {"distance_mm": {"type": "number", "minimum": -600, "maximum": 600}, "paddling_arm": ARMS})
PLACE = _spec("place", "The holding arm sets the cube down at desk point (x_mm, y_mm) and lets go. Refused, with "
              "the shortfall, when the point is out of that arm's reach. Call alone.",
              {"arm": ARMS, "x_mm": {"type": "number"}, "y_mm": {"type": "number"}})
INSTRUCTIONS = (
    "You control two SO-101 arms, left and right, clamped side by side on one wheeled base at a desk; the base "
    "has no motors. An arm can reach only about 400 mm from its own base. Positions are desk coordinates in mm "
    "(x away from the base, y along the desk), fixed to the desk. Use one tool per turn, check each result, "
    "and call finish with a one-sentence verdict when done or stuck."
)


class TwoArmTools(RobotTools):
    worms: dict = {}
    tucked: dict = {}
    bases: dict = {}
    holder: str | None = None
    finish_reason: str | None = None
    start: dict = {}
    odometry_mm: float = 0.0
    strokes: int = 0

    @property
    def tools(self) -> list[RobotToolSpec]:
        return [LOOK, PICK, TRAVEL, PLACE, FINISH]

    def _arm_base_desk(self, arm: str) -> list[float]:
        """Where an arm's base is now, in desk mm (ground truth base position; yaw ignored)."""
        cart = read_cart()
        left = self.bases["left"]
        return [1000 * (cart["x"] - self.start["x"] + self.bases[arm][0] - left[0]),
                1000 * (cart["y"] - self.start["y"] + self.bases[arm][1] - left[1])]

    def _cube_desk(self) -> list[float]:
        world = read_cart()["objects_world"][0]
        origin = self.start["left_world"]
        return [round(1000 * (world[i] - origin[i]), 1) for i in range(3)]

    def _cube_in(self, arm: str) -> list[float]:
        return read_cart()["objects_by_arm"][arm][0]

    async def _holding(self) -> bool:
        if self.holder is None:
            return False
        opening = (await self.worms[self.holder].arm.state()).gripper_opening or 0.0
        return opening > grip.HOLDING_OPENING

    async def execute(self, calls: Sequence[RobotToolCall], wrap=None, *, expected_revision: int | None = None,
                      expected_revisions: Mapping[str, int] | None = None) -> list[RobotToolResult]:
        results = []
        for call in calls:
            args = call.arguments or {}
            try:
                if call.name == "finish":
                    self.finish_reason = str(args.get("reason", ""))
                    results.append(RobotToolResult(call, self.finish_reason, is_error=False, data={"finished": True}))
                    continue
                handler = {"look": self._look, "pick": self._pick, "travel": self._travel, "place": self._place}.get(call.name)
                if handler is None:
                    raise ValueError(f"{call.name} is not available; use look, pick, travel, place or finish")
                report = await handler(**args)
            except (KeyError, TypeError, ValueError, RuntimeError) as error:
                results.append(RobotToolResult(call, str(error), is_error=True, data=str(error)))
                continue
            refused = bool(report.get("refused"))
            results.append(RobotToolResult(call, json.dumps(report), is_error=refused, data=report))
        return results

    async def _look(self) -> dict:
        cube = self._cube_desk()
        on_desk = cube[2] < 70
        return {"cube_desk_mm": cube[:2], "cube_bottom_above_desk_mm": round(cube[2] - 55, 1),
                "cube_source": "simulator ground truth (stands in for a camera)",
                "held_by": self.holder if await self._holding() else None, "cube_on_desk": on_desk,
                "target_spot_desk_mm": list(TARGET_DESK_MM),
                "cube_to_target_mm": round(math.hypot(cube[0] - TARGET_DESK_MM[0], cube[1] - TARGET_DESK_MM[1]), 1),
                "arm_bases_desk_mm": {arm: [round(v, 1) for v in self._arm_base_desk(arm)] for arm in ("left", "right")},
                "base_travel_by_joint_odometry_mm": round(self.odometry_mm, 1), "paddle_strokes": self.strokes}

    async def _pick(self, arm: str) -> dict:
        if await self._holding():
            return {"refused": True, "why": f"{self.holder} already holds the cube"}
        worm = self.worms[arm]
        result = await grip.pick_clear(worm.arm, worm.moving, self.tucked[arm], self._cube_in(arm))
        if not result.get("reachable"):
            return {"refused": True, "why": "cube out of this arm's reach", "shortfall_mm": result.get("shortfall_mm")}
        if result.get("holding"):
            self.holder = arm
            lifted = await worm.moving.move_to_joints(self._carry(arm), max_joint_speed=0.5)
            result["lifted_clear"] = lifted.completed
        return result

    def _carry(self, arm: str) -> list[float]:
        tucked = self.tucked[arm]
        return [tucked[0], tucked[1] - 0.35, *tucked[2:]]

    async def _travel(self, distance_mm: float, paddling_arm: str) -> dict:
        if paddling_arm == self.holder and await self._holding():
            return {"refused": True, "why": f"{paddling_arm} is holding the cube; paddle with the other arm"}
        worm, sign, done, log = self.worms[paddling_arm], (1.0 if distance_mm > 0 else -1.0), 0.0, []
        while abs(distance_mm) - done > 20 and len(log) < 4:
            length = min(0.20, (abs(distance_mm) - done) / 1000 / 0.9)
            # Fingers drag opposite to the way the base should roll.
            result = await paddle(worm, (edge_x() + 0.04, sign * length / 2), (0.0, -sign * length), press=0.008)
            tool = result.get("tool_travel_mm") or [0.0, 0.0]
            done += abs(tool[1])
            log.append({"tripped": result.get("tripped"), "tool_travel_mm": tool})
            if result.get("tripped"):
                break
        self.odometry_mm += sign * done
        self.strokes += len(log)
        return {"strokes": len(log), "tool_drag_mm_by_joint_state": round(done, 1),
                "note": "the base moves less than the drag when the fingers slip; use look to check",
                "still_holding": await self._holding(), "log": log}

    async def _place(self, arm: str, x_mm: float, y_mm: float) -> dict:
        if arm != self.holder or not await self._holding():
            return {"refused": True, "why": f"{arm} is not holding the cube"}
        base = self._arm_base_desk(arm)
        spot = [(x_mm - base[0]) / 1000, (y_mm - base[1]) / 1000, CUBE_Z]
        worm = self.worms[arm]
        result = await grip.place_clear(worm.arm, worm.moving, self.tucked[arm], spot)
        if not result.get("reachable"):
            return {"refused": True, "why": "point out of this arm's reach", "shortfall_mm": result.get("shortfall_mm")}
        if result.get("released"):
            self.holder = None
            await worm.moving.move_to_joints(self._carry(arm), max_joint_speed=0.5)
        return {**result, "cube_now_desk_mm": self._cube_desk()[:2]}


async def run(task: str, model: str, max_turns: int) -> None:
    from google import genai
    from hebbian_rua.client.llm.gemini import GeminiInteractionRobotTools

    load_key()
    with urllib.request.urlopen(STATE_URL, timeout=2) as reply:
        bases = {a["arm"]: list(a["base_pose"]["position_meters"]) for a in json.load(reply)["arms"]}
    async with StationClient() as station:
        async with station.holding_lease(task) as lease:
            robot = TwoArmTools(station, lease, "left", [])
            robot.bases, robot.worms, robot.tucked = bases, {}, {}
            for name in ("left", "right"):
                worm = Inchworm(station, lease, name)
                worm.arm, worm.moving = OffsetArm(worm.arm, bases[name]), OffsetArm(worm.moving, bases[name])
                await worm.ensure_enabled()
                await grip._unfold(worm.arm, worm.moving, 0.6)
                robot.tucked[name] = await worm._hook_joints(worm.geometry.nearest_tool_meters)
                await worm.moving.move_to_joints(robot.tucked[name], max_joint_speed=0.6)
                robot.worms[name] = worm
            cart = read_cart()
            # The left arm base in world coordinates: the cube's world minus its position in the left frame.
            world, local = cart["objects_world"][0], cart["objects_by_arm"]["left"][0]
            robot.start = {"x": cart["x"], "y": cart["y"],
                           "left_world": [w - l for w, l in zip(world, local)]}
            start_cube = robot._cube_desk()
            adapter = GeminiInteractionRobotTools(robot)
            pending = [{"type": "user_input", "content": [{"type": "text", "text": task}]}]
            continuation: dict[str, str] = {}
            usage = Usage()
            async with genai.Client().aio as client:
                for turn_number in range(1, max_turns + 1):
                    observation = await adapter.observe(wait_for_recovery=True)
                    pending.append(observation.message)
                    response = await ask(client, model=model, stream=False, system_instruction=INSTRUCTIONS,
                                         tools=adapter.tools, store=True, input=pending, **continuation)
                    usage.add(response)
                    turn = await adapter.execute(response, expected_revisions=observation.revisions)
                    for result in turn.results:
                        print(f"[turn {turn_number}] {result.call.name}({json.dumps(result.call.arguments)}) -> "
                              f"{result.text[:500]}", flush=True)
                    continuation = {"previous_interaction_id": response.id}
                    pending = turn.messages
                    if robot.finish_reason is not None:
                        print("FINISHED:", robot.finish_reason)
                        break
                    if not turn.results:
                        print("MODEL:", response.output_text or "")
                        break
                else:
                    print(f"Stopped after {max_turns} turns without finish.")
            print(usage.line(), flush=True)
            end = read_cart()
            cube = robot._cube_desk()
            print("GROUND TRUTH: base travel mm x", round(1000 * (end["x"] - robot.start["x"]), 1), "y",
                  round(1000 * (end["y"] - robot.start["y"]), 1), "| cube start desk mm", start_cube[:2],
                  "end", cube, "| target", list(TARGET_DESK_MM), "| miss mm",
                  round(math.hypot(cube[0] - TARGET_DESK_MM[0], cube[1] - TARGET_DESK_MM[1]), 1), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("task")
    parser.add_argument("--model", default=MODEL)
    parser.add_argument("--max-turns", type=int, default=10)
    options = parser.parse_args()
    asyncio.run(run(options.task, options.model, options.max_turns))
