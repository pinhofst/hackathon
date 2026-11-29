"""Gemini drives the locking pair (SIMULATION ONLY) with one tool: advance(cycles).

Usage (simulator started with WHEELS_PARTNER=1, see test_pair.py):
  python pair_agent.py "Move both bases forward about 200 mm" [--model NAME] [--max-turns 4]

The partner base has no arm of its own: the one arm grips its post and the brakes alternate.
"""

import argparse
import asyncio
import json

from hebbian_rua import RobotToolCall, RobotToolResult, RobotToolSpec

import relocate_agent
from gemini_config import MODEL
from relocate_agent import FINISH, RelocateTools
from test_pair import Holder, gait

ADVANCE = RobotToolSpec(
    name="advance",
    description=(
        "Move both wheeled bases forward together across open floor. Base A carries the arm; base B "
        "is a braked partner box with a post the arm grips. Each cycle: brake B and pull A about "
        "100 mm toward it, then brake A and push B about 100 mm away. The result gives simulator "
        "ground truth for both bases after every half-cycle, joint-measured travel, slip and peak "
        "joint load (percent of rated). Call it alone."
    ),
    parameters_schema={
        "type": "object",
        "properties": {"cycles": {"type": "integer", "minimum": 1, "maximum": 3}},
        "required": ["cycles"],
        "additionalProperties": False,
    },
)
INSTRUCTIONS = (
    "You control an SO-101 arm on a wheeled box with no motors, next to a second wheeled box (the "
    "partner) that has brakes but no arm. Nothing in the room is fixed. The only way to move is the "
    "advance tool. Decide how many cycles the task needs (about 100 mm per cycle), call advance, check "
    "the result (completed, a_advanced_mm, b_advanced_mm, peak load), and call finish with a "
    "one-sentence verdict that quotes the numbers. Do not retry after a failure; report it."
)


class PairTools(RelocateTools):
    holder: Holder | None = None

    @property
    def tools(self) -> list[RobotToolSpec]:
        kept = [tool for tool in RelocateTools.tools.fget(self) if tool.name in {"observe", "stop"}]
        return [*kept, ADVANCE, FINISH]

    async def execute(self, calls, wrap=None, *, expected_revision=None, expected_revisions=None):
        results: list[RobotToolResult] = []
        for call in calls:
            if call.name == "advance":
                results.append(await self._advance(call))
            else:
                results.extend(await super().execute([call], wrap, expected_revision=expected_revision,
                                                     expected_revisions=expected_revisions))
        return results

    async def _advance(self, call: RobotToolCall) -> RobotToolResult:
        assert self.worm is not None
        try:
            cycles = int(call.arguments["cycles"])  # type: ignore[index]
            if not 1 <= cycles <= 3:
                raise ValueError("cycles must be 1 to 3")
            if self.holder is None:
                self.holder = Holder(self.worm.arm, self.worm.moving)
            report = await gait(self.holder, cycles)
        except (KeyError, TypeError, ValueError, RuntimeError) as error:
            return RobotToolResult(call, str(error), is_error=True, data=str(error))
        self.reports.append(report)
        return RobotToolResult(call, json.dumps(report), is_error=not report["completed"], data=report)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("task")
    parser.add_argument("--model", default=MODEL)
    parser.add_argument("--max-turns", type=int, default=4)
    options = parser.parse_args()
    asyncio.run(relocate_agent.run(options.task, options.model, [], 360.0, options.max_turns,
                                   tools_class=PairTools, instructions=INSTRUCTIONS))
