"""One Gemini agent with every skill of the self-moving arm.

Gemini chooses skills and numbers; the skills are plain code and correct themselves from
joint state without further model calls:
  look              what is where, in the arm's frame (simulator ground truth for now)
  travel_sideways   roll the base along the desk by pushing on pegs (closed loop inside)
  relocate          pull the base toward a bar ahead, or push it away
  pick / place      grasp or release a small object at a point
  finish            report; a separate Gemini call then judges before/after images

Usage (simulated station running, e.g. `. ./demo_env.sh && ./restart_sim.sh`):
  python mobile_agent.py "Move the green cube into the blue basket." [--camera sim_wrist]
"""

import argparse
import asyncio
import json

from hebbian_rua import RobotToolCall, RobotToolResult, RobotToolSpec

import carry
from base_planner import travel
from gemini_config import MODEL
from inchworm import read_cart
from judge import judge
from relocate_agent import FINISH, RELOCATE, RelocateTools, run

NO_ARGUMENTS = {"type": "object", "properties": {}, "additionalProperties": False}
POINT = {
    "type": "object",
    "properties": {name: {"type": "number"} for name in ("x_mm", "y_mm", "z_mm")},
    "required": ["x_mm", "y_mm", "z_mm"],
    "additionalProperties": False,
}
LOOK = RobotToolSpec(
    name="look",
    description=(
        "Where things are right now in the arm's frame, in millimetres: the object, each "
        "drop-off with the point to release at, and the base's estimated position along the "
        "desk. Call it again after the base moves; everything fixed to the desk shifts."
    ),
    parameters_schema=NO_ARGUMENTS,
)
TRAVEL = RobotToolSpec(
    name="travel_sideways",
    description=(
        "Roll the base along the desk edge by pushing on the fixed pegs. distance_mm > 0 moves "
        "the base to the arm's left (+Y), < 0 to its right. One call can cover 600 mm. The skill "
        "plans its own strokes, checks its position by touch after each one, re-localises and "
        "retries when a stroke misses. It needs an empty gripper. The result says whether it "
        "reached the target, the estimated base position, remaining_along_desk_mm and why it "
        "stopped; if it stopped short, call it again with the remaining distance."
    ),
    parameters_schema={
        "type": "object",
        "properties": {"distance_mm": {"type": "number", "minimum": -600, "maximum": 600}},
        "required": ["distance_mm"],
        "additionalProperties": False,
    },
)
PICK = RobotToolSpec(
    name="pick",
    description=(
        "Grasp the small object centred at this point and lift it. Out of reach: nothing moves "
        "and shortfall_mm says by how much. Otherwise reports whether the gripper holds something."
    ),
    parameters_schema=POINT,
)
PLACE = RobotToolSpec(
    name="place",
    description=(
        "Carry the held object to this release point and let go. Out of reach: nothing moves "
        "and shortfall_mm says by how much."
    ),
    parameters_schema=POINT,
)
OVERVIEW = "sim_overview"
INSTRUCTIONS = (
    "You control an SO-101 arm clamped to a wheeled stand with no motors, in front of a desk. "
    "Coordinates are the arm's own frame: +X forward toward the desk, +Y to the arm's left, +Z "
    "up. The arm reaches points up to about 400 mm from its base, and works best on targets "
    "within about 150 mm to either side of straight ahead. Anything further along the desk needs "
    "the base moved first: travel_sideways rolls the base along the desk. Travel only as far as "
    "needed: choose distance_mm so the next target's Y ends up between -100 and +100 mm (a "
    "target at Y = 380 mm needs about 300 to 380 mm). After the base moves left by d, everything "
    "on the desk has its Y smaller by d, so call look again before using coordinates. If pick "
    "or place reports a shortfall, travel a little more toward the target and try again. The gripper cannot push pegs while holding something: to carry an object along "
    "the desk, place it on the tray on the stand, travel, then pick it up from the tray. Call "
    "one tool per turn. When the task is done, or you cannot proceed, call finish alone with a "
    "one-sentence report."
)


class MobileTools(RelocateTools):
    position: tuple[float, float] = (0.0, 0.0)
    holding: bool = False
    before_jpeg: bytes | None = None
    use_judge: bool = True
    claim: str = ""

    @property
    def tools(self) -> list[RobotToolSpec]:
        kept = [tool for tool in super().tools if tool.name in {"observe", "stop"}]
        return [*kept, LOOK, TRAVEL, RELOCATE, PICK, PLACE, FINISH]

    async def execute(self, calls, wrap=None, *, expected_revision=None, expected_revisions=None):
        if self.use_judge and self.before_jpeg is None:
            self.before_jpeg = (await self.station.camera_jpeg(OVERVIEW)).jpeg
        handlers = {"look": self._look, "travel_sideways": self._travel, "pick": self._pick, "place": self._place}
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
                if call.name == "finish" and self.use_judge:
                    after = (await self.station.camera_jpeg(OVERVIEW)).jpeg
                    print("JUDGE:", json.dumps(await judge(self.before_jpeg, after, self.claim)), flush=True)
        return results

    def _scene(self) -> tuple[dict, dict]:
        cart = read_cart() or {}
        return cart, cart.get("settings", {})

    async def _look(self, _arguments) -> tuple[dict, bool]:
        cart, settings = self._scene()
        if "object_in_arm_frame" not in cart:
            return {"error": "no object position is available"}, True
        tray = [settings["tray_x_meters"], settings["tray_y_meters"], 0.0]
        report = {
            "object_centre_mm": [round(v * 1000) for v in cart["object_in_arm_frame"]],
            "object_edge_mm": round(settings["object_width_meters"] * 1000),
            "tray_on_stand_release_mm": [round(tray[0] * 1000), round(tray[1] * 1000), 40],
            "base_position_along_desk_mm": round(self.position[1] * 1000),
            "gripper_holding": self.holding,
            "source": "simulator ground truth; on hardware this comes from the pointing model",
        }
        if "basket_in_arm_frame" in cart:
            basket = cart["basket_in_arm_frame"]
            report["basket_release_mm"] = [round(basket[0] * 1000), round(basket[1] * 1000), round(basket[2] * 1000) + 30]
        return report, False

    async def _travel(self, arguments) -> tuple[dict, bool]:
        if self.holding:
            return {"error": "the gripper is holding something; place it on the tray first"}, True
        distance = float(arguments["distance_mm"]) / 1000
        _, settings = self._scene()
        arm_in_cart = (settings["arm_offset_meters"], 0.0)
        pegs = [(arm_in_cart[0] + settings["peg_x_meters"], settings["peg_y_meters"] + i * settings["peg_spacing_meters"])
                for i in range(int(settings["peg_count"]))]
        if not pegs:
            return {"error": "this scene has no pegs to push on"}, True
        start = self.position
        target = (0.0, start[1] + distance)
        report = await travel(self.worm, pegs, arm_in_cart, target, start=start)
        # The estimate (X from touch, Y from the pushed peg) carries over to the next call.
        self.position = tuple(v / 1000 for v in report["estimated_position_mm"])
        brief = {key: value for key, value in report.items() if key not in ("log", "target_mm")}
        brief["requested_mm"] = round(distance * 1000)
        brief["moved_along_desk_mm"] = round((self.position[1] - start[1]) * 1000)
        brief["peak_joint_effort_percent"] = max(
            (max(entry["peak_efforts_percent"].values()) for entry in report["log"] if entry.get("peak_efforts_percent")),
            default=0.0)
        arrived = abs(self.position[1] - target[1]) <= 0.04
        if not arrived:
            brief["next"] = ("stopped short: call look, then travel_sideways again with about "
                             f"{brief['remaining_along_desk_mm']:.0f} mm, or work from here if the "
                             "target is already within reach")
        return brief, not arrived

    async def _pick(self, arguments) -> tuple[dict, bool]:
        point = [float(arguments[name]) / 1000 for name in ("x_mm", "y_mm", "z_mm")]
        _, settings = self._scene()
        report = await carry.pick_at(self.station.arm(self.arm), self.lease.arm(self.arm), point,
                                     settings.get("object_width_meters", 0.03))
        self.holding = bool(report.get("holding"))
        return report, not self.holding

    async def _place(self, arguments) -> tuple[dict, bool]:
        if not self.holding:
            return {"error": "nothing is held; pick first"}, True
        point = [float(arguments[name]) / 1000 for name in ("x_mm", "y_mm", "z_mm")]
        _, settings = self._scene()
        report = await carry.place_at(self.station.arm(self.arm), self.lease.arm(self.arm), point,
                                      settings.get("object_width_meters", 0.03))
        if report.get("released"):
            self.holding = False
        return report, not report.get("released")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("task", nargs="?", default="Move the green cube from the desk into the blue basket square on the desk.")
    parser.add_argument("--claim", default="The green cube moved from the left side of the desk onto the blue square on the right side of the desk.")
    parser.add_argument("--model", default=MODEL)
    parser.add_argument("--camera", action="append", default=[])
    parser.add_argument("--bar-mm", type=float, default=250.0)
    parser.add_argument("--max-turns", type=int, default=16)
    parser.add_argument("--no-judge", action="store_true")
    options = parser.parse_args()
    MobileTools.use_judge = not options.no_judge
    MobileTools.claim = options.claim
    asyncio.run(run(options.task, options.model, options.camera, options.bar_mm,
                    options.max_turns, MobileTools, INSTRUCTIONS))
