"""Mid-level planner: turn a desired motion of the wheeled stand into tool waypoints.

While the fixed finger pushes on a fixed peg, the peg is a pivot. The arm sets where the
peg is in its own frame (2 numbers); the stand has 3 (x, y, yaw); caster friction decides
the third. Two motions come out predictably, like a differential-drive car:

- translate: move the stand along a line. It stays yaw-free when that line passes through
  the caster centroid and the peg; off that line the stand also pivots.
- rotate: turn the stand about its caster centroid, which is the cheapest place to turn.

Frames: the cart frame has its origin at the caster centroid, +X forward; the arm frame
(RUA's "world") is the cart frame shifted by ARM (the arm base in the cart frame).
All planning is in the cart frame as it was when the move started.
"""

import math
from dataclasses import dataclass

from hebbian_rua.client.contract.station_api import GraspOrientation, NamedApproach

from inchworm import Inchworm, LoadMonitor, read_cart

FINGER_HALF_THICKNESS = 0.012   # the fixed finger, across its flat faces
FIXED_FINGER_OFFSET = 0.020     # fixed finger centre from the tool point, along the jaw axis
PEG_HALF_WIDTH = 0.010
START_GAP = 0.008
STEP = 0.015


@dataclass(frozen=True)
class Waypoint:
    tool: tuple[float, float]   # arm frame
    jaw_yaw: float              # radians, jaws close along this direction


def _rotate(v: tuple[float, float], angle: float) -> tuple[float, float]:
    c, s = math.cos(angle), math.sin(angle)
    return (c * v[0] - s * v[1], s * v[0] + c * v[1])


def peg_path(peg_arm: tuple[float, float], arm_in_cart: tuple[float, float], *,
             translate: tuple[float, float] = (0.0, 0.0), rotate: float = 0.0,
             steps: int | None = None) -> list[tuple[float, float]]:
    """Where the peg must appear in the arm frame as the stand translates and rotates."""
    q0 = (peg_arm[0] + arm_in_cart[0], peg_arm[1] + arm_in_cart[1])
    radius = math.hypot(*q0)
    length = math.hypot(*translate) + abs(rotate) * radius
    count = steps or max(2, math.ceil(length / STEP))
    path = []
    for index in range(count + 1):
        s = index / count
        shifted = (q0[0] - translate[0] * s, q0[1] - translate[1] * s)
        q = _rotate(shifted, -rotate * s)
        path.append((q[0] - arm_in_cart[0], q[1] - arm_in_cart[1]))
    return path


def tool_waypoints(path: list[tuple[float, float]], flip: bool = False) -> list[Waypoint]:
    """Tool poses that keep the fixed finger's flat face behind the peg along the path."""
    waypoints = []
    for index, peg in enumerate(path):
        ahead = path[min(index + 1, len(path) - 1)]
        behind = path[max(index - 1, 0)]
        dx, dy = ahead[0] - behind[0], ahead[1] - behind[1]
        norm = math.hypot(dx, dy) or 1.0
        d = (dx / norm, dy / norm)
        jaw = math.atan2(d[1], d[0]) + (-math.pi / 2 if flip else math.pi / 2)
        c = (math.cos(jaw), math.sin(jaw))
        back = FINGER_HALF_THICKNESS + PEG_HALF_WIDTH
        finger = (peg[0] - d[0] * back, peg[1] - d[1] * back)
        waypoints.append(Waypoint((finger[0] - FIXED_FINGER_OFFSET * c[0],
                                   finger[1] - FIXED_FINGER_OFFSET * c[1]), jaw % (2 * math.pi)))
    first, second = waypoints[0], waypoints[1]
    dx, dy = second.tool[0] - first.tool[0], second.tool[1] - first.tool[1]
    norm = math.hypot(dx, dy) or 1.0
    start = Waypoint((first.tool[0] - START_GAP * dx / norm, first.tool[1] - START_GAP * dy / norm), first.jaw_yaw)
    return [start, *waypoints]


async def _reach_error(arm, waypoint: Waypoint, height: float) -> float:
    orientation = GraspOrientation(approach=NamedApproach.down, jaw_yaw_radians=waypoint.jaw_yaw)
    outcome = (await arm.preview_pose([*waypoint.tool, height], orientation)).outcome
    if getattr(outcome, "within_tolerance", False):
        return 0.0
    pose = getattr(outcome, "pose", None)
    return 999.0 if pose is None else pose.position_error_meters * 1000 + math.degrees(pose.orientation_error_radians)


async def plan_push(arm, peg_arm: tuple[float, float], arm_in_cart: tuple[float, float], *,
                    translate: tuple[float, float] = (0.0, 0.0), rotate: float = 0.0,
                    height: float = 0.05) -> list[Waypoint] | None:
    """Tool waypoints for one stroke, or None when the arm cannot reach them."""
    path = peg_path(peg_arm, arm_in_cart, translate=translate, rotate=rotate)
    for flip in (False, True):
        candidate = tool_waypoints(path, flip)
        probes = (candidate[0], candidate[len(candidate) // 2], candidate[-1])
        # 4 mm of slack: the first waypoint only sets the approach gap ahead of the peg.
        if max([await _reach_error(arm, w, height) for w in probes]) <= 4.0:
            return candidate
    return None


def peg_from_tool(tool: tuple[float, float], waypoint: Waypoint, direction: tuple[float, float]) -> tuple[float, float]:
    """Invert tool_waypoints: where the peg is, given where the tool ended while pushing it."""
    c = (math.cos(waypoint.jaw_yaw), math.sin(waypoint.jaw_yaw))
    back = FINGER_HALF_THICKNESS + PEG_HALF_WIDTH
    return (tool[0] + FIXED_FINGER_OFFSET * c[0] + direction[0] * back,
            tool[1] + FIXED_FINGER_OFFSET * c[1] + direction[1] * back)


async def push_peg(worm: Inchworm, peg_arm: tuple[float, float], arm_in_cart: tuple[float, float], *,
                   translate: tuple[float, float] = (0.0, 0.0), rotate: float = 0.0,
                   height: float = 0.05) -> dict:
    """Plan and run one stroke on a peg. Returns what the joints and (in simulation) the cart did."""
    arm, moving, g = worm.arm, worm.moving, worm.geometry
    plan = await plan_push(arm, peg_arm, arm_in_cart, translate=translate, rotate=rotate, height=height)
    if plan is None:
        return {"planned": False, "detail": "stroke is out of reach"}
    before = read_cart()
    await worm.ensure_enabled()
    await moving.set_gripper(0.0)
    start = plan[0]
    start_orientation = GraspOrientation(approach=NamedApproach.down, jaw_yaw_radians=start.jaw_yaw)
    hook = list((await arm.preview_pose([*start.tool, height], start_orientation)).outcome.pose.joints)
    now = list((await arm.state()).measured_joints)
    stages = []
    if now[1] < -1.4:
        stages.append([now[0], max(now[1], -1.74), min(now[2], 1.68), 0.6, now[4]])
    tucked = await worm._hook_joints(g.nearest_tool_meters)
    stages += [[tucked[0], tucked[1] - 0.25, *tucked[2:]], [hook[0], hook[1] - 0.25, *hook[2:]], hook]
    for joints in stages:
        moved = await moving.move_to_joints(joints, max_joint_speed=g.transit_joint_speed)
        if not moved.completed:
            return {"planned": True, "tripped": True, "detail": f"reach: {moved.detail}"}
    report: dict = {"planned": True, "tripped": False, "detail": None, "waypoints": len(plan)}
    async with LoadMonitor() as monitor:
        for index, waypoint in enumerate(plan[1:], start=1):
            orientation = GraspOrientation(approach=NamedApproach.down, jaw_yaw_radians=waypoint.jaw_yaw)
            moved = await moving.move_to_pose([*waypoint.tool, height], orientation, max_joint_speed=g.drag_joint_speed)
            if not moved.completed:
                report.update(tripped=True, detail=moved.detail, stopped_at_waypoint=index)
                break
    report.update(peak_efforts_percent=monitor.peaks(), peak_lag_radians=round(monitor.peak_lag, 3))
    # Where the peg ended up in the arm frame, from measured joints: the stroke's own feedback.
    tool_now = (await arm.state()).tool.position
    last, before_last = plan[-1], plan[-2]
    dx, dy = last.tool[0] - before_last.tool[0], last.tool[1] - before_last.tool[1]
    norm = math.hypot(dx, dy) or 1.0
    peg_end = peg_from_tool((tool_now[0], tool_now[1]), last, (dx / norm, dy / norm))
    report.update(peg_end_arm_mm=[round(peg_end[0] * 1000, 1), round(peg_end[1] * 1000, 1)],
                  engaged=max(monitor.peak[0], monitor.peak[3]) >= 12.0)
    after = read_cart()
    if before and after:
        report.update(true_x_mm=round((after["x"] - before["x"]) * 1000, 1),
                      true_y_mm=round((after["y"] - before["y"]) * 1000, 1),
                      true_yaw_degrees=round(math.degrees(after["yaw"] - before["yaw"]), 2))
    if not report["tripped"]:
        now = list((await arm.state()).measured_joints)
        await moving.move_to_joints([now[0], now[1] - 0.25, *now[2:]], max_joint_speed=g.transit_joint_speed)
    return report


# --- Forward model: what the stand does when the peg is dragged along a path -------------

DEFAULT_CASTERS = ((0.24, 0.22), (0.24, -0.22), (-0.24, 0.22), (-0.24, -0.22))


def predict(path: list[tuple[float, float]], arm_in_cart: tuple[float, float],
            casters: tuple[tuple[float, float], ...] = DEFAULT_CASTERS, *, norm: str = "l1") -> dict:
    """Quasi-static prediction of the stand's motion for a peg path given in the arm frame.

    With the peg pinned, the stand's pose is fixed by its yaw alone. At each step the yaw
    that costs the casters the least sliding work is taken (equal load on each caster).
    norm "l1" matches the simulator's per-axis caster friction; "l2" is isotropic friction.
    Returns the stand's travel in its starting frame (mm) and yaw (degrees).
    """
    ax, ay = arm_in_cart
    yaw = 0.0

    def caster_positions(angle: float, peg: tuple[float, float]) -> list[tuple[float, float]]:
        # World frame with the peg at the origin: caster = R(yaw) (c - arm - peg_in_arm).
        return [_rotate((cx - ax - peg[0], cy - ay - peg[1]), angle) for cx, cy in casters]

    def cost(angle: float, peg: tuple[float, float], previous: list[tuple[float, float]]) -> float:
        total = 0.0
        for (x, y), (px, py) in zip(caster_positions(angle, peg), previous):
            total += abs(x - px) + abs(y - py) if norm == "l1" else math.hypot(x - px, y - py)
        return total

    start_centre = _rotate((-ax - path[0][0], -ay - path[0][1]), 0.0)
    for index in range(1, len(path)):
        previous = caster_positions(yaw, path[index - 1])
        low, high = yaw - 0.15, yaw + 0.15
        for _ in range(40):  # ternary search; the cost is convex in the yaw step
            a, b = low + (high - low) / 3, high - (high - low) / 3
            if cost(a, path[index], previous) < cost(b, path[index], previous):
                high = b
            else:
                low = a
        yaw = (low + high) / 2
    end_centre = _rotate((-ax - path[-1][0], -ay - path[-1][1]), yaw)
    return {"x_mm": round((end_centre[0] - start_centre[0]) * 1000, 1),
            "y_mm": round((end_centre[1] - start_centre[1]) * 1000, 1),
            "yaw_degrees": round(math.degrees(yaw), 2)}


# --- Tacking: sideways travel from yaw-free strokes -------------------------------------


async def travel(worm: Inchworm, pegs: list[tuple[float, float]], arm_in_cart: tuple[float, float],
                 target: tuple[float, float], *, x_limits: tuple[float, float] = (-0.04, 0.09),
                 tolerance: float = 0.015, max_strokes: int = 8,
                 start: tuple[float, float] = (0.0, 0.0)) -> dict:
    """Move the stand's caster centre to target (metres, in its starting frame) by strokes
    along peg-to-centre lines, which do not turn the stand under either friction law.

    pegs are in the same starting frame. After every stroke the stand's position is taken
    from where the pushed peg ended up in the arm frame (joint state only, no model call),
    and the next stroke is chosen from there.
    """
    position = list(start)
    log = []
    reason = "reached the target"
    for _ in range(max_strokes):
        error = (target[0] - position[0], target[1] - position[1])
        if math.hypot(*error) <= tolerance:
            break
        candidates = []
        for peg in pegs:
            r = (peg[0] - position[0], peg[1] - position[1])
            distance = math.hypot(*r)
            if distance < 0.04:
                continue
            for sign in (1.0, -1.0):  # pull toward the peg, or push away from it
                for length in (0.14, 0.11, 0.08, 0.05, 0.03):
                    step = (sign * r[0] / distance * length, sign * r[1] / distance * length)
                    after = (position[0] + step[0], position[1] + step[1])
                    if not x_limits[0] <= after[0] <= x_limits[1]:
                        continue
                    gain = math.hypot(*error) - math.hypot(target[0] - after[0], target[1] - after[1])
                    if gain > 0.008:
                        candidates.append((gain, peg, step))
        candidates.sort(key=lambda item: -item[0])
        chosen = None
        for gain, peg, step in candidates:
            peg_arm = (peg[0] - position[0] - arm_in_cart[0], peg[1] - position[1] - arm_in_cart[1])
            if math.hypot(*peg_arm) > 0.33:  # far outside the hook window; skip the reach query
                continue
            if await plan_push(worm.arm, peg_arm, arm_in_cart, translate=step) is not None:
                chosen = (peg, peg_arm, step)
                break
        if chosen is None:
            reason = ("as close as the available strokes allow" if math.hypot(*error) <= 0.04
                      else "no reachable stroke makes progress from here")
            break
        peg, peg_arm, step = chosen
        result = await push_peg(worm, peg_arm, arm_in_cart, translate=step)
        entry = {"peg_mm": [round(v * 1000) for v in peg], "step_mm": [round(v * 1000, 1) for v in step],
                 **{k: result.get(k) for k in ("tripped", "engaged", "detail", "peak_efforts_percent",
                                               "true_x_mm", "true_y_mm", "true_yaw_degrees")}}
        log.append(entry)
        if result.get("tripped") or not result.get("engaged"):
            reason = "stroke tripped" if result.get("tripped") else "no contact felt on the peg"
            break
        end = result["peg_end_arm_mm"]
        position = [peg[0] - arm_in_cart[0] - end[0] / 1000, peg[1] - arm_in_cart[1] - end[1] / 1000]
        entry["estimated_position_mm"] = [round(v * 1000, 1) for v in position]
    else:
        reason = f"stopped after {max_strokes} strokes"
    return {"target_mm": [round(v * 1000) for v in target],
            "estimated_position_mm": [round(v * 1000, 1) for v in position],
            "strokes": len(log), "stopped_because": reason, "log": log}
