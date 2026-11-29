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

import asyncio
import math
from dataclasses import dataclass

from hebbian_rua.client.contract.station_api import GraspOrientation, NamedApproach

from inchworm import Inchworm, LoadMonitor, read_cart

FINGER_HALF_THICKNESS = 0.012   # the fixed finger, across its flat faces
FIXED_FINGER_OFFSET = 0.020     # fixed finger centre from the tool point, along the jaw axis
PEG_HALF_WIDTH = 0.010
START_GAP = 0.008
# Free-air sweeps average about 5 % on the pan and wrist; pushing 6 N of drag averages far more.
ENGAGED_MEAN_PERCENT = 12.0
STEP = 0.015


FINGER_HALF_LENGTH = 0.015      # the fixed finger, along the jaw axis


@dataclass(frozen=True)
class Waypoint:
    tool: tuple[float, float]        # arm frame
    jaw_yaw: float                   # radians, jaws close along this direction
    peg_offset: tuple[float, float]  # where the pushed peg is relative to the tool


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


def tool_waypoints(path: list[tuple[float, float]], mode: str = "end",
                   peg_half_width: float = PEG_HALF_WIDTH) -> list[Waypoint]:
    """Tool poses that keep the fixed finger pushing the peg along the path.

    "end" pushes with the fixed finger's outer end face, jaws along the push: the weak
    swinging jaw sits behind the fixed finger and the peg cannot wedge between them.
    "side" and "side-flipped" push with a flat side of the fixed finger, jaws across the
    push; they reach poses the end push cannot, but a peg about 1 cm off slips into the gap.
    """
    waypoints = []
    for index, peg in enumerate(path):
        ahead = path[min(index + 1, len(path) - 1)]
        behind = path[max(index - 1, 0)]
        dx, dy = ahead[0] - behind[0], ahead[1] - behind[1]
        norm = math.hypot(dx, dy) or 1.0
        d = (dx / norm, dy / norm)
        if mode == "end":
            jaw = math.atan2(d[1], d[0])
            reach = peg_half_width + FINGER_HALF_LENGTH + FIXED_FINGER_OFFSET
            offset = (d[0] * reach, d[1] * reach)
        else:
            jaw = math.atan2(d[1], d[0]) + (-math.pi / 2 if mode == "side-flipped" else math.pi / 2)
            c = (math.cos(jaw), math.sin(jaw))
            back = FINGER_HALF_THICKNESS + peg_half_width
            offset = (d[0] * back + FIXED_FINGER_OFFSET * c[0], d[1] * back + FIXED_FINGER_OFFSET * c[1])
        waypoints.append(Waypoint((peg[0] - offset[0], peg[1] - offset[1]), jaw % (2 * math.pi), offset))
    first, second = waypoints[0], waypoints[1]
    dx, dy = second.tool[0] - first.tool[0], second.tool[1] - first.tool[1]
    norm = math.hypot(dx, dy) or 1.0
    start = Waypoint((first.tool[0] - START_GAP * dx / norm, first.tool[1] - START_GAP * dy / norm),
                     first.jaw_yaw, first.peg_offset)
    return [start, *waypoints]


async def _reach_error(arm, waypoint: Waypoint, height: float) -> float:
    orientation = GraspOrientation(approach=NamedApproach.down, jaw_yaw_radians=waypoint.jaw_yaw)
    outcome = (await arm.preview_pose([*waypoint.tool, height], orientation)).outcome
    if getattr(outcome, "within_tolerance", False):
        return 0.0
    pose = getattr(outcome, "pose", None)
    return 999.0 if pose is None else pose.position_error_meters * 1000 + math.degrees(pose.orientation_error_radians)


ALL_MODES = ("end", "side", "side-flipped")


async def plan_push(arm, peg_arm: tuple[float, float], arm_in_cart: tuple[float, float], *,
                    translate: tuple[float, float] = (0.0, 0.0), rotate: float = 0.0,
                    height: float = 0.05, modes: tuple[str, ...] = ALL_MODES,
                    peg_half_width: float = PEG_HALF_WIDTH) -> list[Waypoint] | None:
    """Tool waypoints for one stroke, or None when the arm cannot reach them."""
    path = peg_path(peg_arm, arm_in_cart, translate=translate, rotate=rotate)
    for mode in modes:
        candidate = tool_waypoints(path, mode, peg_half_width)
        probes = (candidate[0], candidate[len(candidate) // 2], candidate[-1])
        # 4 mm of slack: the first waypoint only sets the approach gap ahead of the peg.
        if max([await _reach_error(arm, w, height) for w in probes]) <= 4.0:
            return candidate
    return None


async def push_peg(worm: Inchworm, peg_arm: tuple[float, float], arm_in_cart: tuple[float, float], *,
                   translate: tuple[float, float] = (0.0, 0.0), rotate: float = 0.0,
                   height: float = 0.05, modes: tuple[str, ...] = ALL_MODES,
                   peg_half_width: float = PEG_HALF_WIDTH) -> dict:
    """Plan and run one stroke on a peg. Returns what the joints and (in simulation) the cart did."""
    arm, moving, g = worm.arm, worm.moving, worm.geometry
    plan = await plan_push(arm, peg_arm, arm_in_cart, translate=translate, rotate=rotate, height=height,
                           modes=modes, peg_half_width=peg_half_width)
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
    # Rise close to the base, turn toward the start while still tucked, then reach straight out
    # and come down: the arm stays compact while it turns, clear of pegs and table legs.
    stages += [[tucked[0], tucked[1] - 0.25, *tucked[2:]], [hook[0], tucked[1] - 0.25, *tucked[2:]],
               [hook[0], hook[1] - 0.25, *hook[2:]], hook]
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
    last = plan[-1]
    peg_end = (tool_now[0] + last.peg_offset[0], tool_now[1] + last.peg_offset[1])
    # Contact is judged on the average load over the stroke: a peg that slips past the finger
    # gives a brief spike, a peg being pushed loads the pan or wrist the whole way.
    means = monitor.means()
    sustained = max(means["shoulder_pan"], means["wrist_flex"])
    report.update(peg_end_arm_mm=[round(peg_end[0] * 1000, 1), round(peg_end[1] * 1000, 1)],
                  mean_push_effort_percent=sustained, engaged=sustained >= ENGAGED_MEAN_PERCENT)
    after = read_cart()
    if before and after:
        report.update(true_x_mm=round((after["x"] - before["x"]) * 1000, 1),
                      true_y_mm=round((after["y"] - before["y"]) * 1000, 1),
                      true_yaw_degrees=round(math.degrees(after["yaw"] - before["yaw"]), 2))
    # Lift clear whatever happened, so the next reach starts above the pegs.
    await worm.ensure_enabled()
    now = list((await arm.state()).measured_joints)
    await moving.move_to_joints([now[0], max(now[1] - 0.25, -1.70), *now[2:]], max_joint_speed=g.transit_joint_speed)
    return report


# --- Fore-aft by touch: the near face of a peg ---------------------------------------------

# Jaws along Y (an approach-down pose with the jaws along X is out of the wrist's range): the
# fixed finger, 20 mm to the tool's +Y, touches the peg's near face with its flat side.
PROBE_JAW = math.pi / 2
# Tool point to peg centre along X when the load rise is seen: the contact geometry less the
# 2.5 mm the tool has pressed on by then (measured in simulation: 247.6 reported, 245.1 true).
PROBE_REACH = PEG_HALF_WIDTH + FINGER_HALF_THICKNESS - 0.0025
PROBE_STEP = 0.0015
PROBE_SPEED = 0.15
# Load rise on any joint from one step to the next that counts as touching (percent of rated).
# Free-air steps change the load by under 1 %; gravity drifts it slowly, so no fixed baseline.
PROBE_RISE_PERCENT = 2.5


async def _effort_sample() -> list[float]:
    from inchworm import read_raw_state
    state = await asyncio.to_thread(read_raw_state)
    return [abs(v) for v in (state.get("measured_joint_efforts") or [0.0] * 5)[:5]]


async def probe_peg_x(worm: Inchworm, peg_arm: tuple[float, float], *, height: float = 0.05,
                      before: float = 0.025, after: float = 0.035, verbose: bool = False) -> dict:
    """Find a peg's X in the arm frame by touch: land the closed gripper behind the peg with the
    fixed finger's flat side facing +X, then step forward until the joint load rises.

    peg_arm is the best guess; Y must be good to about 15 mm (the finger is 24 mm wide), X is
    searched from `before` short of the expected contact to `after` past it. Forces stay small:
    each 1.5 mm step is checked before the next one. Returns {"found", "peg_x_mm", ...}.
    """
    arm, moving, g = worm.arm, worm.moving, worm.geometry
    orientation = GraspOrientation(approach=NamedApproach.down, jaw_yaw_radians=PROBE_JAW)
    tool_y = peg_arm[1] - FIXED_FINGER_OFFSET
    start_x = peg_arm[0] - PROBE_REACH - before
    end_x = peg_arm[0] - PROBE_REACH + after
    report: dict = {"found": False, "guess_mm": [round(peg_arm[0] * 1000, 1), round(peg_arm[1] * 1000, 1)]}
    await worm.ensure_enabled()
    await moving.set_gripper(0.0)
    land = await arm.preview_pose([start_x, tool_y, height], orientation)
    if not getattr(land.outcome, "within_tolerance", False):
        report["detail"] = "probe start is out of reach"
        return report
    now = list((await arm.state()).measured_joints)
    land_joints = list(land.outcome.pose.joints)
    # Like a stroke's approach: the landing pose with the shoulder raised, then straight down.
    above_joints = [land_joints[0], land_joints[1] - 0.25, *land_joints[2:]]
    stages = []
    if now[1] < -1.4:
        stages.append([now[0], max(now[1], -1.74), min(now[2], 1.68), 0.6, now[4]])
    stages += [above_joints, land_joints]
    for joints in stages:
        moved = await moving.move_to_joints(joints, max_joint_speed=g.transit_joint_speed)
        if not moved.completed:
            report["detail"] = f"probe approach: {moved.detail}"
            await _lift(worm)
            return report
    landed = (await arm.state()).tool.position
    if landed[2] > height + 0.008:
        report["detail"] = f"landed {1000 * (landed[2] - height):.0f} mm high: on top of the peg?"
        await _lift(worm)
        return report
    await asyncio.sleep(0.2)
    baseline = await _effort_sample()
    steps = max(1, math.ceil((end_x - start_x) / PROBE_STEP))
    trace = []
    for index in range(1, steps + 1):
        x = start_x + (end_x - start_x) * index / steps
        moved = await moving.move_to_pose([x, tool_y, height], orientation, max_joint_speed=PROBE_SPEED)
        await asyncio.sleep(0.08)
        sample = await _effort_sample()
        measured = (await arm.state()).tool.position
        rise = max(s - b for s, b in zip(sample, baseline))
        baseline = sample
        if verbose:
            trace.append([round(measured[0] * 1000, 1), [round(s, 1) for s in sample]])
        if not moved.completed:
            report["detail"] = f"RUA stopped the probe at {measured[0] * 1000:.0f} mm: {moved.detail}"
            break
        if rise >= PROBE_RISE_PERCENT:
            report.update(found=True, peg_x_mm=round((measured[0] + PROBE_REACH) * 1000, 1),
                          load_rise_percent=round(rise, 1))
            break
    else:
        report["detail"] = "no peg felt in the search span"
    if verbose:
        report["trace"] = trace
    await _lift(worm)
    return report


async def _lift(worm: Inchworm) -> None:
    await worm.ensure_enabled()
    now = list((await worm.arm.state()).measured_joints)
    # Back off 10 mm first so the finger does not drag on the peg on the way up.
    tool = (await worm.arm.state()).tool.position
    orientation = GraspOrientation(approach=NamedApproach.down, jaw_yaw_radians=PROBE_JAW)
    await worm.moving.move_to_pose([tool[0] - 0.01, tool[1], tool[2]], orientation,
                                   max_joint_speed=worm.geometry.drag_joint_speed)
    now = list((await worm.arm.state()).measured_joints)
    await worm.moving.move_to_joints([now[0], max(now[1] - 0.25, -1.70), *now[2:]],
                                     max_joint_speed=worm.geometry.transit_joint_speed)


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
                 target: tuple[float, float], *, x_limits: tuple[float, float] = (-0.08, 0.09),
                 tolerance: float = 0.015, max_strokes: int = 10,
                 start: tuple[float, float] = (0.0, 0.0), modes: tuple[str, ...] = ALL_MODES,
                 peg_half_width: float = PEG_HALF_WIDTH, roll_axis: str = "",
                 probe: bool = True, max_misses: int = 3) -> dict:
    """Move the stand's caster centre to target (metres, in its starting frame) by strokes
    along peg-to-centre lines, which do not turn the stand under either friction law.
    With roll_axis set ("x" or "y") the base has one-way wheels and strokes run along it.

    pegs are in the same starting frame. After every stroke the stand's Y is taken from where
    the pushed peg ended up in the arm frame (joint state only, no model call). Its X (toward
    the desk) cannot be seen that way, since the peg slides along the finger's face; with probe
    set it is measured by touching the near face of a peg (probe_peg_x) at the start, after
    every stroke, and after a stroke that felt no contact. A missed or tripped stroke is
    followed by a fresh probe and a new plan, up to max_misses times.
    """
    position = list(start)
    log = []
    reason = "reached the target"
    misses = 0

    def peg_in_arm(peg):
        return (peg[0] - position[0] - arm_in_cart[0], peg[1] - position[1] - arm_in_cart[1])

    async def relocalise(peg, y_arm: float | None = None) -> dict:
        """Touch peg's near face and set the stand's X from it (Y is left as it is)."""
        guess = peg_in_arm(peg)
        if y_arm is not None:
            guess = (guess[0], y_arm)
        found = await probe_peg_x(worm, guess)
        if not found["found"]:  # wider search, once
            found = await probe_peg_x(worm, guess, before=0.045, after=0.06)
        entry = {"probe_peg_mm": [round(v * 1000) for v in peg],
                 **{k: found.get(k) for k in ("found", "peg_x_mm", "detail")}}
        if found["found"]:
            old = position[0]
            position[0] = peg[0] - arm_in_cart[0] - found["peg_x_mm"] / 1000
            entry["x_correction_mm"] = round((position[0] - old) * 1000, 1)
            entry["estimated_position_mm"] = [round(v * 1000, 1) for v in position]
        log.append(entry)
        return found

    def nearest_peg():
        return min(pegs, key=lambda peg: abs(peg_in_arm(peg)[1]))

    probing = probe and not roll_axis
    if probing:
        await relocalise(nearest_peg())
    strokes = 0
    while True:
        error = (target[0] - position[0], target[1] - position[1])
        if abs(error[1]) <= tolerance:
            break
        if strokes >= max_strokes:
            reason = f"stopped after {max_strokes} strokes"
            break
        candidates = []
        for peg in pegs:
            r = (peg[0] - position[0], peg[1] - position[1])
            distance = math.hypot(*r)
            if roll_axis:
                # One-way wheels: the base only rolls along this axis, whichever peg is pushed.
                r, distance = ((1.0, 0.0) if roll_axis == "x" else (0.0, 1.0)), 1.0
            elif distance < 0.04:
                continue
            for sign in (1.0, -1.0):  # pull toward the peg, or push away from it
                for length in (0.14, 0.11, 0.08, 0.05, 0.03):
                    step = (sign * r[0] / distance * length, sign * r[1] / distance * length)
                    after = (position[0] + step[0], position[1] + step[1])
                    if not x_limits[0] <= after[0] <= x_limits[1]:
                        continue
                    # Progress is judged along the desk: these strokes cannot steer the
                    # stand's X, only the probe measures it.
                    gain = abs(error[1]) - abs(target[1] - after[1])
                    if gain > 0.008:
                        candidates.append((gain, peg, step))
        candidates.sort(key=lambda item: -item[0])
        chosen = None
        for gain, peg, step in candidates:
            peg_arm = peg_in_arm(peg)
            if math.hypot(*peg_arm) > 0.33:  # far outside the hook window; skip the reach query
                continue
            if await plan_push(worm.arm, peg_arm, arm_in_cart, translate=step, modes=modes,
                               peg_half_width=peg_half_width) is not None:
                chosen = (peg, peg_arm, step)
                break
        if chosen is None:
            reason = ("as close as the available strokes allow" if abs(error[1]) <= 0.04
                      else "no reachable stroke makes progress from here")
            break
        peg, peg_arm, step = chosen
        strokes += 1
        result = await push_peg(worm, peg_arm, arm_in_cart, translate=step, modes=modes,
                                peg_half_width=peg_half_width)
        entry = {"peg_mm": [round(v * 1000) for v in peg], "step_mm": [round(v * 1000, 1) for v in step],
                 **{k: result.get(k) for k in ("tripped", "engaged", "detail", "peak_efforts_percent", "mean_push_effort_percent",
                                               "true_x_mm", "true_y_mm", "true_yaw_degrees")}}
        log.append(entry)
        if result.get("tripped") or not result.get("engaged"):
            misses += 1
            entry["missed"] = "stroke tripped" if result.get("tripped") else "no contact felt on the peg"
            if misses > max_misses or not probing:
                reason = f"{entry['missed']} ({misses} missed strokes)"
                break
            # The stand barely moves on a miss: find where it is fore-aft, then plan again.
            found = await relocalise(peg)
            if not found["found"]:
                found = await relocalise(nearest_peg())
            if not found["found"]:
                reason = f"{entry['missed']}, and no peg could be found by touch to re-localise"
                break
            continue
        end = result["peg_end_arm_mm"]
        position = [peg[0] - arm_in_cart[0] - end[0] / 1000, peg[1] - arm_in_cart[1] - end[1] / 1000]
        entry["estimated_position_mm"] = [round(v * 1000, 1) for v in position]
        if probing:
            await relocalise(peg, end[1] / 1000)
    return {"target_mm": [round(v * 1000) for v in target],
            "estimated_position_mm": [round(v * 1000, 1) for v in position],
            "remaining_along_desk_mm": round((target[1] - position[1]) * 1000, 1),
            "reached": abs(target[1] - position[1]) <= max(tolerance, 0.02),
            "strokes": strokes, "missed_strokes": misses, "stopped_because": reason, "log": log}
