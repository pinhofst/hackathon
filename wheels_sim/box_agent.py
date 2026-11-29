"""Gemini agent for the arm on a wheeled box whose wheels roll one way, anchored on a table leg.

Gemini names targets; the skills work out the motion:
  look        what is where, in the arm's frame (simulator ground truth for now)
  approach    roll the box along its wheels until a point is within reach, by gripping the leg
  move_base   roll the box a given distance the same way (positive toward the leg)
  pick/place  grasp or release a small object at a point
  finish      report; a separate Gemini call then judges before/after images

Usage (simulated station on the box scene, see box_leg_env.sh):
  python box_agent.py "Put the green cube on the blue spot on the box lid." [--camera sim_wrist]
"""

import argparse
import asyncio
import json

from hebbian_rua import RobotToolSpec, RobotToolResult

import carry
import grip
import paddle
from gemini_config import MODEL
from inchworm import read_cart
from judge import judge
from relocate_agent import FINISH, RelocateTools, run

NO_ARGUMENTS = {"type": "object", "properties": {}, "additionalProperties": False}
POINT = {
    "type": "object",
    "properties": {name: {"type": "number"} for name in ("x_mm", "y_mm", "z_mm")},
    "required": ["x_mm", "y_mm", "z_mm"],
    "additionalProperties": False,
}
LOOK = RobotToolSpec(
    name="look",
    description=("Where things are right now in the arm's frame, in millimetres: the object, the drop-off "
                 "point on the base top, and the table leg the arm can grip. Call it again after the base moves."),
    parameters_schema=NO_ARGUMENTS,
)
APPROACH = RobotToolSpec(
    name="approach",
    description=("Move the base until this point is within the arm's reach, by gripping the table leg and "
                 "pulling, or with no anchor by paddling on the table top along it and toward it as needed. "
                 "The skill works out the distance itself and reports how far the base moved. Needs an empty gripper."),
    parameters_schema=POINT,
)
MOVE = RobotToolSpec(
    name="move_base",
    description=("Roll the base a distance. With a table leg: wheels along X, distance_mm > 0 is toward "
                 "the leg; wheels along Y, > 0 is to the arm's left. With no anchor (casters): only negative, "
                 "which backs the base away from the table. Needs an empty gripper. Prefer approach when you have a target point."),
    parameters_schema={
        "type": "object",
        "properties": {"distance_mm": {"type": "number", "minimum": -300, "maximum": 300}},
        "required": ["distance_mm"],
        "additionalProperties": False,
    },
)
PICK = RobotToolSpec(
    name="pick",
    description=("Grasp the small object centred at this point and lift it. Out of reach: nothing moves and "
                 "shortfall_mm says by how much. Otherwise reports whether the gripper holds something."),
    parameters_schema=POINT,
)
PLACE = RobotToolSpec(
    name="place",
    description="Carry the held object to this release point and let go.",
    parameters_schema=POINT,
)
OVERVIEW = "sim_overview"
INSTRUCTIONS = (
    "You control an SO-101 arm mounted on the top of a base with wheels and no motors. look says which "
    "way the wheels roll (one axis, or any direction on casters) and how the arm moves the base: by "
    "gripping a fixed table leg, or with no anchor by pressing its fingertips on the table top and "
    "dragging. A target may be both along the table and too deep into it, so the base may need to move "
    "along the table and toward it; approach handles both and is the tool to use before a pick that is "
    "out of reach. move_base moves it a given distance: with a table leg either way, with no anchor only "
    "negative (back away from the table). Coordinates are the arm's own frame: "
    "+X forward, +Y left, +Z up, Z=0 the base top. After the base moves, everything fixed to the room shifts "
    "the other way in this frame, so call look again before using coordinates. The gripper cannot grip "
    "the leg while holding an object: to carry an object further than the arm reaches, place it on the "
    "drop-off on the base top, move, then pick it up from there. Call one tool per turn. With no anchor, the last "
    "step once everything is placed is to back out from the table with move_base(-150), then finish. "
    "When the task is done, or you cannot proceed, call finish alone with a one-sentence report."
)


class BoxTools(RelocateTools):
    post_distance: float | None = None
    post_side: float = 0.0
    roll_axis: str = "x"
    any_way: bool = False
    holding: bool = False
    before_jpeg: bytes | None = None
    use_judge: bool = True
    claim: str = ""

    @property
    def tools(self) -> list[RobotToolSpec]:
        kept = [tool for tool in super().tools if tool.name in {"observe", "stop"}]
        return [*kept, LOOK, APPROACH, MOVE, PICK, PLACE, FINISH]

    async def execute(self, calls, wrap=None, *, expected_revision=None, expected_revisions=None):
        if self.use_judge and self.before_jpeg is None:
            self.before_jpeg = (await self.station.camera_jpeg(OVERVIEW)).jpeg
        handlers = {"look": self._look, "approach": self._approach, "move_base": self._move,
                    "pick": self._pick, "place": self._place}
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

    def _settings(self) -> tuple[dict, dict]:
        cart = read_cart() or {}
        settings = cart.get("settings", {})
        if self.post_distance is None:
            self.post_distance = settings.get("bar_distance_meters", 0.36)
            self.roll_axis = settings.get("roll_axis") or "x"
            # Desk scene with casters (no roll_axis setting): the base rolls any way and paddles in two directions.
            self.any_way = settings.get("anchor") == "desk" and not settings.get("roll_axis")
        return cart, settings

    async def _look(self, _arguments) -> tuple[dict, bool]:
        cart, settings = self._settings()
        if "object_in_arm_frame" not in cart:
            return {"error": "no object position is available"}, True
        cubes = cart.get("objects_in_arm_frame") or [cart["object_in_arm_frame"]]
        return {
            "cubes_mm": [{"cube": index, "centre": [round(v * 1000) for v in cube], "on_lid": cube[2] < 0.06 and abs(cube[0]) < 0.15}
                         for index, cube in enumerate(cubes)],
            "travel_method": "paddle on the bench top (no anchor)" if settings.get("anchor") == "desk" else "grip the table leg",
            "object_centre_mm": [round(v * 1000) for v in cart["object_in_arm_frame"]],
            "object_edge_mm": round(settings["object_width_meters"] * 1000),
            "lid_drop_off_release_mm": [round(settings["tray_x_meters"] * 1000), round(settings["tray_y_meters"] * 1000), 40],
            "table_leg_mm": [round(self.post_distance * 1000), round(self.post_side * 1000)],
            "wheels_roll_along": ("any direction (casters)" if self.any_way
                                  else "X, forward and back" if self.roll_axis == "x" else "Y, left and right"),
            "gripper_holding": self.holding,
            "source": "simulator ground truth for objects; the leg position is the skill's own estimate",
            **({"basket_release_mm": [round(cart["basket_in_arm_frame"][0] * 1000), round(cart["basket_in_arm_frame"][1] * 1000),
                                      round(cart["basket_in_arm_frame"][2] * 1000) + 30]} if "basket_in_arm_frame" in cart else {}),
        }, False

    async def _grip_move(self, distance_mm: float) -> dict:
        _, settings = self._settings()
        arm, moving, width = self.station.arm(self.arm), self.lease.arm(self.arm), settings.get("leg_width_meters", 0.04)
        if self.roll_axis == "y":
            report = await grip.grip_slide(arm, moving, (self.post_distance, self.post_side), distance_mm, width=width)
            if "post_now_mm" in report:
                self.post_distance, self.post_side = (value / 1000 for value in report["post_now_mm"])
            return report
        report = await grip.grip_relocate(arm, moving, self.post_distance, distance_mm, width=width)
        self.post_distance = report["post_distance_mm"] / 1000
        return report

    async def _approach(self, arguments) -> tuple[dict, bool]:
        if self.holding:
            return {"error": "the gripper is holding something"}, True
        self._settings()
        point = [float(arguments[name]) / 1000 for name in ("x_mm", "y_mm", "z_mm")]
        cart, settings = self._settings()
        if settings.get("anchor") == "desk" and (self.roll_axis == "y" or self.any_way):
            # No anchor: paddle along the bench until the nearest cube to this point is within reach.
            def where() -> list[float]:
                cubes = read_cart()["objects_in_arm_frame"]
                return min(cubes, key=lambda cube: (cube[0] - point[0]) ** 2 + (cube[1] - where.guess) ** 2)

            cubes = cart["objects_in_arm_frame"]
            index = min(range(len(cubes)), key=lambda i: (cubes[i][0] - point[0]) ** 2 + (cubes[i][1] - point[1]) ** 2)

            def track() -> list[float]:
                return read_cart()["objects_in_arm_frame"][index]

            def edge_x() -> float:
                now = read_cart()
                return now["settings"]["desk_edge_meters"] - now["x"]

            if self.any_way:
                report = await paddle.paddle_to_reach(self.worm, track, edge_x=edge_x,
                                                      surface_z=read_cart()["settings"]["desk_rise_meters"])
            else:
                report = await paddle.paddle_until(self.worm, track, edge_x=edge_x)
            brief = {key: value for key, value in report.items() if key != "log"}
            if self.any_way:
                travel = [entry.get("true_base_travel_mm") or [0, 0] for entry in report["log"]]
                brief["base_travel_mm"] = [round(sum(t[0] for t in travel), 1), round(sum(t[1] for t in travel), 1)]
            else:
                brief["base_travel_mm"] = round(sum((entry.get("true_base_travel_mm") or [0, 0])[1] for entry in report["log"]), 1)
            brief["note"] = "position after each stroke came from simulator ground truth, standing in for a camera"
            return brief, not report["within_reach"]
        sideways = self.roll_axis == "y"
        distance = (grip.slide_to_reach(point, (self.post_distance, self.post_side)) if sideways
                    else grip.travel_to_reach(point, self.post_distance))
        if abs(distance) < 5:
            return {"moved_mm": 0.0, "note": "the point is already within reach, or the leg is at the end of the grip's range"}, False
        report = await self._grip_move(distance)
        moved = report["moved_mm"]
        report["point_now_mm"] = ([round(point[0] * 1000), round(point[1] * 1000 - moved), round(point[2] * 1000)] if sideways
                                  else [round(point[0] * 1000 - moved), round(point[1] * 1000), round(point[2] * 1000)])
        return report, not report["reached"]

    async def _move(self, arguments) -> tuple[dict, bool]:
        if self.holding:
            return {"error": "the gripper is holding something"}, True
        distance_mm = float(arguments["distance_mm"])
        if self.any_way:
            if distance_mm >= 0:
                return {"error": "on this base move_base only backs away from the table (negative distance); "
                                 "use approach to move toward or along it"}, True

            def edge_x() -> float:
                now = read_cart()
                return now["settings"]["desk_edge_meters"] - now["x"]

            desk_z = read_cart()["settings"]["desk_rise_meters"]
            # A desk below the stand top: keep the fingertips clear of the overhanging top.
            over = {"min_start_x": 0.13, "max_strokes": 7} if desk_z < 0 else {}
            report = await paddle.paddle_out(self.worm, -distance_mm / 1000, edge_x=edge_x, surface_z=desk_z, **over)
            return report, report["moved_out_mm"] < 0.5 * -distance_mm
        report = await self._grip_move(distance_mm)
        return report, not report["reached"]

    async def _pick(self, arguments) -> tuple[dict, bool]:
        point = [float(arguments[name]) / 1000 for name in ("x_mm", "y_mm", "z_mm")]
        _, settings = self._settings()
        tucked = await self.worm._hook_joints(self.worm.geometry.nearest_tool_meters)
        report = await grip.pick_clear(self.station.arm(self.arm), self.lease.arm(self.arm), tucked, point,
                                       settings.get("object_width_meters", 0.03))
        self.holding = bool(report.get("holding"))
        return report, not self.holding

    async def _place(self, arguments) -> tuple[dict, bool]:
        if not self.holding:
            return {"error": "nothing is held; pick first"}, True
        point = [float(arguments[name]) / 1000 for name in ("x_mm", "y_mm", "z_mm")]
        _, settings = self._settings()
        tucked = await self.worm._hook_joints(self.worm.geometry.nearest_tool_meters)
        report = await grip.place_clear(self.station.arm(self.arm), self.lease.arm(self.arm), tucked, point,
                                        settings.get("object_width_meters", 0.03))
        if report.get("released"):
            self.holding = False
        return report, not report.get("released")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("task", nargs="?", default="Put the green cube on the blue spot on the box lid.")
    parser.add_argument("--claim", default="The green cube moved from the stool onto the blue spot on the lid of the box the robot arm is mounted on.")
    parser.add_argument("--model", default=MODEL)
    parser.add_argument("--camera", action="append", default=[])
    parser.add_argument("--max-turns", type=int, default=12)
    parser.add_argument("--no-judge", action="store_true")
    options = parser.parse_args()
    BoxTools.use_judge = not options.no_judge
    BoxTools.claim = options.claim
    asyncio.run(run(options.task, options.model, options.camera, 250.0, options.max_turns, BoxTools, INSTRUCTIONS))
