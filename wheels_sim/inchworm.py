"""Inchworm strokes: hook the closed gripper behind a fixed bar and drag the base.

RUA believes the base is fixed, so its "world" frame is really the arm's base
frame. A stroke is therefore a tool move *relative to the base*: with the
fingers hooked on a fixed bar, moving the tool 100 mm toward the base moves
the base 100 mm toward the bar.

Frames: +X forward from the arm base, +Z up, Z=0 the arm's mounting surface.
"""

import asyncio
import json
import math
import os
import urllib.request
from dataclasses import asdict, dataclass, field
from pathlib import Path

from hebbian_rua.client.contract.station_api import (
    ArmMode,
    GraspOrientation,
    NamedApproach,
    PreviewRefused,
)

JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")
# The same variables the SDK and restart_sim.sh read, so a second instance needs no code change.
STATE_URL = os.environ.get("HEBBIAN_STATION_URL", "http://127.0.0.1:8792").rstrip("/") + "/state"
SOCKETS = Path(os.environ.get("WHEELS_SOCKETS", "/tmp/hebbian-station"))
# Jaws along the bar (world Y) so both closed fingers bear on it with their flat sides;
# the load goes into the wrist, not the weak gripper servo.
HOOK = GraspOrientation(approach=NamedApproach.down, jaw_yaw_radians=math.pi / 2)


@dataclass(frozen=True)
class StrokeGeometry:
    # Half the finger thickness along X plus half the bar width: tool to bar centre in contact.
    contact_offset_meters: float = 0.012 + 0.010
    # Finger bottoms sit at about tool Z; hook this far above the mounting surface.
    hook_height_meters: float = 0.05
    # Straight-down reach window for the tool at the hook height.
    nearest_tool_meters: float = 0.14
    farthest_tool_meters: float = 0.285
    # Shoulder lift taken off the hook pose to clear the bar on the way in and out.
    clearance_lift_radians: float = 0.25
    # For a tall anchor such as a table leg: come down this far to the side of it (+Y) and
    # slide in behind it, and leave the same way. 0 swings over a low bar instead.
    side_entry_meters: float = 0.0
    # Contact check from joint load: dragging the base loads wrist_flex. In simulation its
    # peak is 26 % of rated at 2 N of caster friction and 64 % at 10 N; in free air 5 %.
    engaged_wrist_effort_percent: float = 12.0
    step_meters: float = 0.015
    # Effort guard: stop a stroke once any joint passes this load (percent of rated). The
    # simulator caps load at 79 %; RUA's own lag trip comes later, near the cap.
    effort_limit_percent: float = 60.0
    drag_joint_speed: float = 0.4
    transit_joint_speed: float = 0.6


@dataclass
class StrokeResult:
    direction: str
    requested_mm: float
    # Tool travel in the base frame while hooked, from measured joints: the base travel estimate.
    odometry_mm: float = 0.0
    engaged: bool = False
    tripped: bool = False
    # The effort guard stopped the stroke early (a joint passed the effort limit).
    effort_limited: bool = False
    detail: str | None = None
    steps_completed: int = 0
    peak_efforts_percent: dict[str, float] = field(default_factory=dict)
    mean_drag_efforts_percent: dict[str, float] = field(default_factory=dict)
    peak_lag_radians: float = 0.0
    bar_distance_after_mm: float | None = None
    # Simulator ground truth, absent on hardware.
    true_travel_mm: float | None = None
    true_yaw_degrees: float | None = None


def read_raw_state(arm_name: str | None = None) -> dict:
    """One arm's raw station state: the first arm, or the one called arm_name."""
    with urllib.request.urlopen(STATE_URL, timeout=2) as reply:
        arms = json.load(reply)["arms"]
    return next((arm for arm in arms if arm.get("arm") == arm_name), arms[0]) if arm_name else arms[0]


def read_cart(directory: Path = SOCKETS) -> dict | None:
    try:
        return json.loads((directory / "cart_state.json").read_text())
    except (OSError, ValueError):
        return None


class LoadMonitor:
    """Samples joint efforts and command lag from station state while a stroke runs."""

    def __init__(self, arm_name: str | None = None) -> None:
        self.arm_name = arm_name
        self.peak = [0.0] * len(JOINTS)
        self.sums = [0.0] * len(JOINTS)
        self.samples = 0
        self.peak_lag = 0.0
        self._task: asyncio.Task | None = None

    async def _run(self) -> None:
        while True:
            arm = await asyncio.to_thread(read_raw_state, self.arm_name)
            efforts = arm.get("measured_joint_efforts") or []
            for index, effort in enumerate(efforts[: len(JOINTS)]):
                self.peak[index] = max(self.peak[index], effort)
                self.sums[index] += effort
            self.samples += 1
            commanded, measured = arm.get("commanded_joints"), arm.get("measured_joints")
            if commanded and measured:
                self.peak_lag = max(
                    self.peak_lag, max(abs(c - m) for c, m in zip(commanded, measured))
                )
            await asyncio.sleep(0.04)

    async def __aenter__(self) -> "LoadMonitor":
        self._task = asyncio.create_task(self._run())
        return self

    async def __aexit__(self, *_: object) -> None:
        assert self._task is not None
        self._task.cancel()
        try:
            await self._task
        except (asyncio.CancelledError, OSError):
            pass

    def peaks(self) -> dict[str, float]:
        return {name: round(value, 1) for name, value in zip(JOINTS, self.peak)}

    def means(self) -> dict[str, float]:
        count = max(self.samples, 1)
        return {name: round(value / count, 1) for name, value in zip(JOINTS, self.sums)}


class Inchworm:
    def __init__(self, station, lease, arm_name: str = "arm", *,
                 bar_distance_meters: float = 0.25,
                 geometry: StrokeGeometry = StrokeGeometry(),
                 effort_limit_percent: float | None = None) -> None:
        self.station = station
        self.arm_name = arm_name
        self.arm = station.arm(arm_name)
        self.moving = lease.arm(arm_name)
        self.geometry = geometry
        # Believed distance from the arm base to the bar centre; updated after every stroke.
        self.bar_distance = bar_distance_meters
        self.effort_limit = (geometry.effort_limit_percent if effort_limit_percent is None
                             else effort_limit_percent)

    def _start(self, direction: str) -> tuple[float, float, float]:
        """Tool X where the fingers meet the bar, where the descent lands, and the travel sign."""
        g = self.geometry
        sign = -1.0 if direction == "pull" else 1.0  # tool motion along X in the base frame
        # Land a little clear of the bar: the descent arcs outward by about 14 mm.
        gap = 0.006 if direction == "pull" else 0.020
        contact_x = self.bar_distance - sign * g.contact_offset_meters
        return contact_x, contact_x - sign * gap, sign

    def available_mm(self, direction: str) -> float:
        """How far one stroke can move the base from here; 0 when the bar is out of the window."""
        g = self.geometry
        contact_x, start_x, sign = self._start(direction)
        if not g.nearest_tool_meters <= start_x <= g.farthest_tool_meters:
            return 0.0
        limit = g.nearest_tool_meters if direction == "pull" else g.farthest_tool_meters
        return max(0.0, sign * (limit - contact_x) * 1000)

    async def ensure_enabled(self) -> None:
        if (await self.arm.state()).mode != ArmMode.holding:
            enabled = await self.arm.enable()
            if not enabled.completed:
                raise RuntimeError(f"Could not enable the arm: {enabled.detail}")

    async def _hook_joints(self, tool_x: float) -> list[float]:
        g = self.geometry
        preview = await self.arm.preview_pose([tool_x, 0.0, g.hook_height_meters], HOOK)
        if isinstance(preview, PreviewRefused):
            raise RuntimeError(f"Preview refused: {preview.detail}")
        outcome = preview.outcome
        if not getattr(outcome, "within_tolerance", False):
            raise RuntimeError(f"Hook pose at {tool_x * 1000:.0f} mm is not reachable: "
                               f"{getattr(outcome, 'reason', None)}")
        return list(outcome.pose.joints)

    async def _approach(self, hook: list[float], hook_x: float | None = None) -> str | None:
        """Gripper closed, rise near the base, swing out above the hook pose, come down onto it.

        With side_entry_meters set (and hook_x given), everything happens to the side of the
        anchor and the last move slides the fingers in behind it.
        """
        g = self.geometry
        await self.moving.set_gripper(0.0)
        tucked = await self._hook_joints(g.nearest_tool_meters)
        lift = g.clearance_lift_radians
        side = g.side_entry_meters if hook_x is not None else 0.0
        landing = hook
        if side:
            preview = await self.arm.preview_pose([hook_x, side, g.hook_height_meters], HOOK)
            landing = list(preview.outcome.pose.joints)
            tucked = [landing[0], *tucked[1:]]
        now = list((await self.arm.state()).measured_joints)
        if now[1] < -1.4:
            # Folded at rest the gripper lies against the shoulder. Open the elbow first (the
            # tool rises to about 85 mm), then the wrist: swinging the wrist first sweeps the
            # fingers out low to about 210 mm, into a bar 220 mm ahead.
            pan = landing[0] if side else now[0]
            unfolds = [[pan, max(now[1], -1.74), min(now[2], 1.68), now[3], now[4]]] if side else []
            unfolds += [[pan, max(now[1], -1.74), min(now[2], 1.2), now[3], now[4]],
                        [pan, max(now[1], -1.74), min(now[2], 1.2), 0.6, now[4]]]
            for unfold in unfolds:
                unfolded = await self.moving.move_to_joints(unfold, max_joint_speed=g.transit_joint_speed)
                if not unfolded.completed:
                    return f"reach (unfold): {unfolded.detail}"
        reach = (
            ("rise", [tucked[0], tucked[1] - lift, *tucked[2:]]),
            ("swing out", [landing[0], landing[1] - lift, *landing[2:]]),
            ("descend", landing),
        )
        for label, joints in reach:
            moved = await self.moving.move_to_joints(joints, max_joint_speed=g.transit_joint_speed)
            if not moved.completed:
                return f"reach ({label}): {moved.detail}"
        if side:
            slid = await self.moving.move_to_pose([hook_x, 0.0, g.hook_height_meters], HOOK,
                                                  max_joint_speed=g.drag_joint_speed)
            if not slid.completed:
                return f"reach (slide in): {slid.detail}"
        return None

    async def _lift_off(self) -> None:
        g = self.geometry
        if g.side_entry_meters:
            x = (await self.arm.state()).tool.position[0]
            await self.moving.move_to_pose([x, g.side_entry_meters, g.hook_height_meters], HOOK,
                                           max_joint_speed=g.drag_joint_speed)
        now = (await self.arm.state()).measured_joints
        lifted = [now[0], now[1] - g.clearance_lift_radians, *now[2:]]
        await self.moving.move_to_joints(lifted, max_joint_speed=g.transit_joint_speed)

    async def stroke(self, distance_mm: float) -> StrokeResult:
        """One stroke. Positive pulls the base toward the bar, negative pushes it away."""
        g = self.geometry
        direction = "pull" if distance_mm > 0 else "push"
        result = StrokeResult(direction=direction, requested_mm=abs(distance_mm))
        contact_x, start_x, sign = self._start(direction)
        available = self.available_mm(direction)
        if available <= 0:
            result.detail = (f"The bar, believed {self.bar_distance * 1000:.0f} mm ahead, is outside "
                             f"the {direction} window; no motion was commanded")
            return result
        end_x = contact_x + sign * min(abs(distance_mm), available) / 1000
        cart_before = read_cart()
        await self.ensure_enabled()
        await self.moving.set_gripper(0.0)
        hook = await self._hook_joints(start_x)
        if (problem := await self._approach(hook, start_x)):
            result.tripped, result.detail = True, problem
            return result
        steps = max(1, math.ceil(abs(end_x - start_x) / g.step_meters))
        measured_x = (await self.arm.state()).tool.position[0]
        async with LoadMonitor() as monitor:
            for index in range(1, steps + 1):
                x = start_x + (end_x - start_x) * index / steps
                moved = await self.moving.move_to_pose(
                    [x, 0.0, g.hook_height_meters], HOOK, max_joint_speed=g.drag_joint_speed
                )
                measured_x = (await self.arm.state()).tool.position[0]
                if not moved.completed:
                    result.tripped, result.detail = True, moved.detail
                    break
                result.steps_completed = index
                # Effort guard: the monitor's peaks since the drag began plus a fresh sample.
                now_efforts = (await asyncio.to_thread(read_raw_state)).get(
                    "measured_joint_efforts") or []
                loads = [max(peak, abs(now)) for peak, now in
                         zip(monitor.peak, list(now_efforts[: len(JOINTS)]) + [0.0] * len(JOINTS))]
                worst = max(range(len(JOINTS)), key=lambda k: loads[k])
                if loads[worst] > self.effort_limit:
                    result.effort_limited = True
                    result.detail = (f"effort limit: {JOINTS[worst]} reached {loads[worst]:.0f} % "
                                     f"of rated (limit {self.effort_limit:.0f} %) after step "
                                     f"{index} of {steps}; stroke stopped")
                    break
        result.peak_efforts_percent = monitor.peaks()
        result.mean_drag_efforts_percent = monitor.means()
        result.peak_lag_radians = round(monitor.peak_lag, 3)
        # Base travel = how far the tool came past the point where it met the bar, counted
        # only when the wrist felt the drag; without contact the tool just moved through air.
        result.engaged = (
            result.peak_efforts_percent.get("wrist_flex", 0.0) >= g.engaged_wrist_effort_percent
        )
        if result.engaged:
            result.odometry_mm = round(max(0.0, sign * (measured_x - contact_x)) * 1000, 1)
        cart_after = read_cart()
        if cart_before and cart_after:
            result.true_travel_mm = round((cart_after["x"] - cart_before["x"]) * 1000, 1)
            result.true_yaw_degrees = round(math.degrees(cart_after["yaw"]), 2)
        if not result.tripped:
            if result.engaged:
                self.bar_distance = measured_x + sign * g.contact_offset_meters
            elif not result.effort_limited:
                result.detail = "No drag was felt on the wrist: the fingers did not catch the bar"
            result.bar_distance_after_mm = round(self.bar_distance * 1000, 1)
            await self._lift_off()
        return result

    async def find_bar(self, *, step_meters: float = 0.004, joint_speed: float = 0.2,
                       on_top_margin_meters: float = 0.008) -> dict:
        """Find the bar by touch: land closed at the far end of the window, drag slowly inward.

        Contact is the wrist_flex load reaching the engagement threshold. On contact the bar
        distance is set from the measured tool position; otherwise it is left unchanged and
        the result says no bar was found. If the descent stops short (fingers on top of the
        bar) it does not drag and says so.
        """
        g = self.geometry
        report: dict = {"found": False, "bar_distance_before_mm": round(self.bar_distance * 1000, 1)}
        cart_before = read_cart()
        await self.ensure_enabled()
        # The exact window end is 1 mm past a joint limit; start just inside it.
        far = g.farthest_tool_meters - 0.005
        hook = await self._hook_joints(far)
        problem = await self._approach(hook)
        landed = (await self.arm.state()).tool.position
        report["landed_tool_mm"] = [round(value * 1000, 1) for value in landed]
        wrist = JOINTS.index("wrist_flex")

        def finish(detail: str) -> dict:
            report["detail"] = detail
            report["bar_distance_after_mm"] = round(self.bar_distance * 1000, 1)
            cart_after = read_cart()
            if cart_before and cart_after:
                report["true_cart_travel_mm"] = round((cart_after["x"] - cart_before["x"]) * 1000, 1)
            return report

        if problem and "descend" not in problem:
            return finish(f"could not reach the search start; no drag was attempted: {problem}")
        if problem or landed[2] > g.hook_height_meters + on_top_margin_meters:
            await self._lift_off()
            return finish(
                f"the descent stopped {1000 * (landed[2] - g.hook_height_meters):.0f} mm above the hook "
                f"height at {landed[0] * 1000:.0f} mm: the fingers are probably on top of the bar; "
                f"no drag was attempted ({problem or 'descent completed short'})")
        steps = max(1, math.ceil((far - g.nearest_tool_meters) / step_meters))
        async with LoadMonitor() as monitor:
            for index in range(1, steps + 1):
                x = far - (far - g.nearest_tool_meters) * index / steps
                moved = await self.moving.move_to_pose([x, 0.0, g.hook_height_meters], HOOK,
                                                       max_joint_speed=joint_speed)
                arm = await asyncio.to_thread(read_raw_state)
                effort = (arm.get("measured_joint_efforts") or [0.0] * len(JOINTS))[wrist]
                measured_x = (await self.arm.state()).tool.position[0]
                if not moved.completed:
                    await self._lift_off()
                    return finish(f"RUA stopped the drag at {measured_x * 1000:.0f} mm: {moved.detail}")
                load = max(abs(effort), monitor.peak[wrist])
                if load >= g.engaged_wrist_effort_percent:
                    self.bar_distance = measured_x - g.contact_offset_meters
                    report.update(found=True, contact_tool_mm=round(measured_x * 1000, 1),
                                  wrist_flex_percent=round(load, 1))
                    break
            report["peak_efforts_percent"] = monitor.peaks()
        await self._lift_off()
        if not report["found"]:
            return finish(f"no bar found between {far * 1000:.0f} and "
                          f"{g.nearest_tool_meters * 1000:.0f} mm; bar distance left unchanged")
        return finish(f"bar found at {self.bar_distance * 1000:.1f} mm by wrist load")


SIDE_HOOK = GraspOrientation(approach=NamedApproach.down, jaw_yaw_radians=math.pi)


async def sideways_stroke(worm: "Inchworm", distance_mm: float, peg_xy: tuple[float, float], *,
                          hook_height: float = 0.05, peg_width: float = 0.02) -> dict:
    """Experimental: hook a peg from its side and sweep the tool across, moving the base in Y.

    Positive distance moves the base toward +Y (left). peg_xy is the peg in the arm's frame.
    Jaws close along X, so the peg bears on the flat sides of both fingers.
    """
    g = worm.geometry
    sign = 1.0 if distance_mm > 0 else -1.0
    px, py = peg_xy
    # Centre the fixed finger (20 mm to the near side of the tool point) on the peg; with the
    # tool centred, the peg wedges the weak swinging jaw open and slips between the fingers.
    px += 0.020
    contact_y = py + sign * (0.012 + peg_width / 2)
    start_y = contact_y + sign * 0.008
    end_y = contact_y - sign * abs(distance_mm) / 1000
    arm, moving = worm.arm, worm.moving
    before = read_cart()
    await worm.ensure_enabled()
    await moving.set_gripper(0.0)

    async def joints_for(y: float) -> list[float]:
        preview = await arm.preview_pose([px, y, hook_height], SIDE_HOOK)
        outcome = preview.outcome
        if not getattr(outcome, "within_tolerance", False) and outcome.pose.position_error_meters > 0.002:
            raise RuntimeError(f"side hook at y={y * 1000:.0f} mm unreachable: {outcome.reason}")
        return list(outcome.pose.joints)

    hook = await joints_for(start_y)
    await joints_for(end_y)
    now = list((await arm.state()).measured_joints)
    stages = []
    if now[1] < -1.4:
        stages.append([now[0], max(now[1], -1.74), min(now[2], 1.68), 0.6, now[4]])
    tucked = await worm._hook_joints(g.nearest_tool_meters)
    stages += [[tucked[0], tucked[1] - 0.25, *tucked[2:]], [hook[0], hook[1] - 0.25, *hook[2:]], hook]
    for joints in stages:
        moved = await moving.move_to_joints(joints, max_joint_speed=g.transit_joint_speed)
        if not moved.completed:
            return {"tripped": True, "detail": f"reach: {moved.detail}"}
    report: dict = {"tripped": False, "detail": None}
    steps = max(1, math.ceil(abs(end_y - start_y) / g.step_meters))
    measured_y = (await arm.state()).tool.position[1]
    async with LoadMonitor() as monitor:
        for index in range(1, steps + 1):
            y = start_y + (end_y - start_y) * index / steps
            moved = await moving.move_to_pose([px, y, hook_height], SIDE_HOOK,
                                              max_joint_speed=g.drag_joint_speed)
            measured_y = (await arm.state()).tool.position[1]
            if not moved.completed:
                report.update(tripped=True, detail=moved.detail)
                break
    after = read_cart()
    report.update(
        requested_mm=distance_mm,
        odometry_mm=round(sign * (contact_y - measured_y) * 1000, 1),
        peak_efforts_percent=monitor.peaks(),
        peak_lag_radians=round(monitor.peak_lag, 3),
    )
    if before and after:
        report.update(
            true_travel_y_mm=round((after["y"] - before["y"]) * 1000, 1),
            true_travel_x_mm=round((after["x"] - before["x"]) * 1000, 1),
            true_yaw_degrees=round(math.degrees(after["yaw"] - before["yaw"]), 2),
        )
    if not report["tripped"]:
        now = list((await arm.state()).measured_joints)
        await moving.move_to_joints([now[0], now[1] - 0.25, *now[2:]], max_joint_speed=g.transit_joint_speed)
    return report


def as_dict(result: StrokeResult) -> dict:
    return asdict(result)


async def relocate(worm: Inchworm, distance_mm: float, *, max_stroke_mm: float = 70.0,
                   max_strokes: int = 5, tolerance_mm: float = 8.0,
                   first_stroke_mm: float | None = 30.0) -> dict:
    """Repeat strokes until the base has moved distance_mm (positive: toward the bar).

    The first stroke is only first_stroke_mm long (None: no short first stroke): a probe
    that must engage the bar and stay under the effort limit before longer strokes follow.
    The effort guard stops a stroke past worm.effort_limit and relocate does not retry.

    Progress is checked after every stroke from the joint state: the tool's measured travel
    in the base frame while the wrist load shows the fingers were dragging on the bar.
    """
    direction = "pull" if distance_mm > 0 else "push"
    sign = 1.0 if distance_mm > 0 else -1.0
    remaining, moved, strokes, true_travel = abs(distance_mm), 0.0, [], 0.0
    reason = "reached the requested distance"
    while remaining > tolerance_mm:
        if len(strokes) >= max_strokes:
            reason = f"stopped after {max_strokes} strokes"
            break
        available = worm.available_mm(direction)
        if available < tolerance_mm:
            reason = (f"the bar, now about {worm.bar_distance * 1000:.0f} mm ahead, is outside "
                      f"the {direction} window; a new anchor is needed to go further")
            break
        length = min(remaining, max_stroke_mm, available)
        if not strokes and first_stroke_mm:
            length = min(length, first_stroke_mm)
        stroke = await worm.stroke(sign * length)
        strokes.append(as_dict(stroke))
        moved += stroke.odometry_mm
        remaining -= stroke.odometry_mm
        true_travel += stroke.true_travel_mm or 0.0
        if stroke.tripped:
            reason = f"RUA stopped the motion (base too heavy or blocked): {stroke.detail}"
            break
        if stroke.effort_limited:
            # Not retried: the next stroke would load the same joint the same way.
            reason = stroke.detail
            break
        if not stroke.engaged:
            reason = "no drag felt on the wrist: the fingers missed or slipped off the bar"
            break
    report = {
        "requested_mm": distance_mm,
        "moved_mm": round(sign * moved, 1),
        "verified_by": "joint state: tool travel while wrist_flex load showed contact",
        "reached": remaining <= tolerance_mm,
        "stopped_because": reason,
        "strokes": len(strokes),
        "bar_distance_mm": round(worm.bar_distance * 1000, 1),
        "effort_limit_percent": worm.effort_limit,
        "first_stroke_mm": first_stroke_mm,
        "peak_joint_effort_percent": max(
            (max(s["peak_efforts_percent"].values(), default=0.0) for s in strokes), default=0.0),
        "stroke_details": strokes,
    }
    if read_cart() is not None:
        report["simulator_ground_truth_mm"] = round(true_travel, 1)
    return report
