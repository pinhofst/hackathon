"""Gemini drives the arm's wheeled base with one tool: relocate(distance_mm).

Usage (simulated station running, GEMINI_API_KEY in the environment or the repo's .env):
  python relocate_agent.py "Move the base 100 mm toward the bar" [--model NAME]
      [--camera sim_wrist] [--bar-mm 250] [--max-turns 8]

The model sees arm state (and camera frames when given), calls relocate, reads the
joint-state check in the result and the wrist image, and finishes with a verdict.
"""

import argparse
import asyncio
import json
import os
from collections.abc import Mapping, Sequence
from pathlib import Path

from hebbian_rua import RobotToolCall, RobotToolResult, RobotTools, RobotToolSpec, StationClient

from gemini_config import MODEL
from inchworm import Inchworm, relocate

RELOCATE = RobotToolSpec(
    name="relocate",
    description=(
        "Move the arm's wheeled base along its forward axis by hooking the closed gripper on "
        "the fixed bar in front of the arm and dragging the base, inchworm style, repeating "
        "strokes as needed. distance_mm > 0 pulls the base toward the bar, < 0 pushes it away. "
        "One anchor allows roughly 100 mm of travel each way. The result reports moved_mm, "
        "verified from joint state (tool travel while the wrist load showed contact), peak "
        "joint effort in percent of rated load, and why it stopped. Call it alone."
    ),
    parameters_schema={
        "type": "object",
        "properties": {"distance_mm": {"type": "number", "minimum": -150, "maximum": 150}},
        "required": ["distance_mm"],
        "additionalProperties": False,
    },
)
FINISH = RobotToolSpec(
    name="finish",
    description="End the run and report the outcome. Call alone.",
    parameters_schema={
        "type": "object",
        "properties": {"reason": {"type": "string"}},
        "required": ["reason"],
        "additionalProperties": False,
    },
)
INSTRUCTIONS = (
    "You control an SO-101 arm clamped to a laptop stand on casters. The stand has no motors: "
    "the only way to move it is the relocate tool, which hooks the gripper on a fixed bar and "
    "drags the base. The station assumes a fixed base, so after the base moves, fixed objects "
    "appear shifted in arm coordinates; trust relocate's moved_mm and the camera. After "
    "relocate, check its result (reached, moved_mm, stopped_because, peak effort) and, when a "
    "wrist image is provided, whether the bar looks nearer or farther as expected. If it stopped "
    "short for a recoverable reason, you may call relocate once more for the remainder. Do not "
    "retry after a trip or high effort; report it. Then call finish with a one-sentence verdict."
)


class RelocateTools(RobotTools):
    worm: Inchworm | None = None
    finish_reason: str | None = None
    wrist_camera: str | None = None
    reports: list[dict] = []

    def configured(self) -> "RelocateTools":
        """The tool view this agent runs with; subclasses narrow or widen RUA's own tools."""
        return self

    @property
    def tools(self) -> list[RobotToolSpec]:
        kept = [tool for tool in super().tools if tool.name in {"observe", "stop"}]
        return [*kept, RELOCATE, FINISH]

    async def execute(
        self,
        calls: Sequence[RobotToolCall],
        wrap=None,
        *,
        expected_revision: int | None = None,
        expected_revisions: Mapping[str, int] | None = None,
    ) -> list[RobotToolResult]:
        results: list[RobotToolResult] = []
        for call in calls:
            if call.name == "relocate":
                results.append(await self._relocate(call))
            elif call.name == "finish":
                reason = str((call.arguments or {}).get("reason", ""))
                self.finish_reason = reason
                results.append(RobotToolResult(call, reason, is_error=False, data={"finished": True}))
            elif call.name in {"observe", "stop"}:
                results.extend(await super().execute([call], wrap))
            else:
                text = f"{call.name} is not available here; use relocate, observe, stop or finish"
                results.append(RobotToolResult(call, text, is_error=True, data=text))
        return results

    async def _relocate(self, call: RobotToolCall) -> RobotToolResult:
        assert self.worm is not None
        try:
            distance = float(call.arguments["distance_mm"])  # type: ignore[index]
            if not -150 <= distance <= 150:
                raise ValueError("distance_mm must be within -150..150")
            report = await relocate(self.worm, distance)
        except (KeyError, TypeError, ValueError, RuntimeError) as error:
            return RobotToolResult(call, str(error), is_error=True, data=str(error))
        self.reports.append(report)
        brief = {key: value for key, value in report.items() if key != "stroke_details"}
        cameras: dict[str, bytes] = {}
        if self.wrist_camera is not None:
            try:
                cameras[self.wrist_camera] = (await self.station.camera_jpeg(self.wrist_camera)).jpeg
            except Exception as error:  # the joint-state check stands without the image
                brief["wrist_camera"] = f"unavailable: {error}"
        return RobotToolResult(call, json.dumps(brief), is_error=not report["reached"],
                               data=report, cameras=cameras)


class Usage:
    """Token totals for one agent run, read from each Gemini response."""

    def __init__(self) -> None:
        self.requests = self.input = self.output = self.thought = self.total = 0

    def add(self, response) -> None:
        self.requests += 1
        usage = getattr(response, "usage", None)
        if usage is not None:
            self.input += usage.total_input_tokens or 0
            self.output += usage.total_output_tokens or 0
            self.thought += usage.total_thought_tokens or 0
            self.total += usage.total_tokens or 0

    def line(self) -> str:
        return (f"GEMINI USAGE: {self.requests} requests, {self.input} input tokens, "
                f"{self.output} output, {self.thought} thinking, {self.total} total")


def load_key() -> None:
    """Take GEMINI_API_KEY from the untracked .env at the repo root when it is not set."""
    if os.environ.get("GEMINI_API_KEY") or os.environ.get("GOOGLE_API_KEY"):
        return
    # GEMINI_ENV_FILE points elsewhere, e.g. from a git worktree that has no .env of its own.
    env = Path(os.environ.get("GEMINI_ENV_FILE") or Path(__file__).resolve().parent.parent / ".env")
    if env.is_file():
        for line in env.read_text().splitlines():
            name, _, value = line.partition("=")
            if name.strip() == "GEMINI_API_KEY" and value.strip():
                os.environ["GEMINI_API_KEY"] = value.strip().strip("\"'")


async def ask(client, attempts: int = 3, **request):
    """One model turn. 503 means overloaded: wait and retry. 429 is the spend cap: stop."""
    from google.genai import errors

    for attempt in range(attempts):
        try:
            return await client.interactions.create(**request)
        except errors.APIError as error:
            if error.code == 429:
                raise SystemExit("Gemini returned 429 (spend cap reached); not retrying.") from None
            if error.code != 503 or attempt == attempts - 1:
                raise
            await asyncio.sleep(3 * (attempt + 1))


async def run(task: str, model: str, cameras: list[str], bar_mm: float, max_turns: int,
              tools_class: type["RelocateTools"] | None = None, instructions: str = INSTRUCTIONS) -> None:
    from google import genai
    from hebbian_rua.client.llm.gemini import GeminiInteractionRobotTools

    load_key()
    async with StationClient() as station:
        async with station.holding_lease(task, required_cameras=cameras) as lease:
            robot = (tools_class or RelocateTools)(station, lease, "arm", cameras).configured()
            robot.worm = Inchworm(station, lease, bar_distance_meters=bar_mm / 1000)
            robot.wrist_camera = next((name for name in cameras if "wrist" in name), None)
            await robot.worm.ensure_enabled()
            adapter = GeminiInteractionRobotTools(robot)
            pending = [{"type": "user_input", "content": [{"type": "text", "text": task}]}]
            continuation: dict[str, str] = {}
            instructions = instructions + " Robot context: " + json.dumps(await robot.context())
            usage = Usage()
            async with genai.Client().aio as client:
                for turn_number in range(1, max_turns + 1):
                    observation = await adapter.observe(wait_for_recovery=True)
                    pending.append(observation.message)
                    response = await ask(
                        client, model=model, stream=False, system_instruction=instructions,
                        tools=adapter.tools, store=True, input=pending, **continuation,
                    )
                    usage.add(response)
                    turn = await adapter.execute(response, expected_revisions=observation.revisions)
                    for result in turn.results:
                        print(f"[turn {turn_number}] {result.call.name}"
                              f"({json.dumps(result.call.arguments)}) -> {result.text[:600]}", flush=True)
                    continuation = {"previous_interaction_id": response.id}
                    pending = turn.messages
                    if robot.finish_reason is not None:
                        print("FINISHED:", robot.finish_reason)
                        print(usage.line(), flush=True)
                        return
                    if not turn.results:
                        print("MODEL:", response.output_text or "")
                        return
                    if any(result.halt for result in turn.results):
                        print("Stopped after a hard fault.")
                        return
            print(f"Stopped after {max_turns} turns without finish.")
            print(usage.line(), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("task")
    parser.add_argument("--model", default=MODEL)
    parser.add_argument("--camera", action="append", default=[])
    parser.add_argument("--bar-mm", type=float, default=250.0)
    parser.add_argument("--max-turns", type=int, default=8)
    options = parser.parse_args()
    asyncio.run(run(options.task, options.model, options.camera, options.bar_mm, options.max_turns))
