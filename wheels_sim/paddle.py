"""Move the base with no anchor: press the closed fingertips on a surface and drag.

Like pulling a wheeled chair along a desk by hand. Friction between the fingers and the
surface has to exceed the base's rolling drag, so the press depth matters; when it slips,
the tool moves and the base does not, and joint state alone cannot tell the difference.
"""

import math

from hebbian_rua.client.contract.station_api import GraspOrientation, NamedApproach

from inchworm import Inchworm, LoadMonitor, read_cart

STEP = 0.015


async def paddle(worm: Inchworm, start: tuple[float, float], stroke: tuple[float, float], *,
                 surface_z: float = 0.04, press: float = 0.012, clearance: float = 0.05,
                 jaw_yaw: float = math.pi / 2, speed: float = 0.4, tilt_degrees: float = 0.0) -> dict:
    """One stroke: come down on the surface at start (arm frame), drag the fingertips by stroke, lift.

    The base moves opposite to the stroke if the fingers do not slip. press is how far below
    the surface the tool is commanded, which sets the downward force.
    """
    arm, moving = worm.arm, worm.moving
    orientation = GraspOrientation(approach=NamedApproach.down, jaw_yaw_radians=jaw_yaw)
    if tilt_degrees:
        # Fingers leaning forward reach further onto the table; only for strokes straight ahead.
        tilt = math.radians(tilt_degrees)
        orientation = GraspOrientation(approach=[math.sin(tilt), 0.0, -math.cos(tilt)], jaw_yaw_radians=jaw_yaw)
    high, low = surface_z + clearance, surface_z - press
    before = read_cart()
    await worm.ensure_enabled()
    await moving.set_gripper(0.0)
    now = list((await arm.state()).measured_joints)
    if now[1] < -1.4:  # leave the rest pose: elbow first, then wrist
        for joints in ([now[0], -1.74, 1.2, now[3], now[4]], [now[0], -1.74, 1.2, 0.6, now[4]]):
            await moving.move_to_joints(joints, max_joint_speed=0.6)
    report: dict = {"tripped": False, "detail": None}
    moved = await moving.move_to_pose([start[0], start[1], high], orientation, max_joint_speed=speed)
    if not moved.completed:
        return {"tripped": True, "detail": f"reach: {moved.detail}"}
    # Pressing onto the surface ends "stopped short": that is the contact we want, not a fault.
    pressed = await moving.move_to_pose([start[0], start[1], low], orientation, max_joint_speed=0.3)
    landed = (await arm.state()).tool.position[2]
    if not pressed.completed and landed > surface_z + 0.02:
        return {"tripped": True, "detail": f"reach: stopped {1000 * (landed - surface_z):.0f} mm above the surface: {pressed.detail}"}
    await worm.ensure_enabled()
    steps = max(1, math.ceil(math.hypot(*stroke) / STEP))
    async with LoadMonitor(getattr(worm, "arm_name", None)) as monitor:
        for index in range(1, steps + 1):
            target = [start[0] + stroke[0] * index / steps, start[1] + stroke[1] * index / steps, low]
            moved = await moving.move_to_pose(target, orientation, max_joint_speed=speed)
            if not moved.completed and "short" not in (moved.detail or ""):
                report.update(tripped=True, detail=moved.detail)
                break
    here = (await arm.state()).tool.position
    tool_travel = (here[0] - start[0], here[1] - start[1])
    report.update(tool_travel_mm=[round(v * 1000, 1) for v in tool_travel],
                  peak_efforts_percent=monitor.peaks(), mean_efforts_percent=monitor.means())
    after = read_cart()
    if before and after:
        base = (after["x"] - before["x"], after["y"] - before["y"])
        report.update(true_base_travel_mm=[round(v * 1000, 1) for v in base],
                      true_yaw_degrees=round(math.degrees(after["yaw"] - before["yaw"]), 2),
                      grip_ratio=round(math.hypot(*base) / max(math.hypot(*tool_travel), 1e-6), 2))
    await worm.ensure_enabled()
    here = (await arm.state()).tool.position
    await moving.move_to_pose([here[0], here[1], high], orientation, max_joint_speed=speed)
    return report


async def paddle_until(worm: Inchworm, where, *, edge_x, within: float = 0.11, max_strokes: int = 7,
                       grip_guess: float = 0.65, press: float = 0.008) -> dict:
    """Roll the base sideways by paddling until a target's Y is within reach.

    where() returns the target's current [x, y, z] in the arm frame and edge_x() the desk
    edge's X there; both stand in for a camera (simulator ground truth today). Stroke
    length is chosen from how far is left and how much the fingers usually slip.
    """
    log = []
    reason = "target within reach"
    for _ in range(max_strokes):
        y = where()[1]
        if abs(y) <= within:
            break
        needed = abs(y) - within * 0.6
        length = min(0.20, max(0.06, needed / grip_guess))
        sign = 1.0 if y > 0 else -1.0  # base must move toward the target
        start = (edge_x() + 0.035, sign * length / 2)
        result = await paddle(worm, start, (0.0, -sign * length), press=press)
        log.append({key: result.get(key) for key in ("tripped", "detail", "tool_travel_mm", "true_base_travel_mm", "true_yaw_degrees", "grip_ratio")})
        if result.get("tripped"):
            reason = f"a stroke was stopped: {result.get('detail')}"
            # A stopped stroke still usually moved the base; carry on unless it happens twice.
            if len([entry for entry in log if entry["tripped"]]) >= 2:
                break
    else:
        reason = f"stopped after {max_strokes} strokes"
    final = where()
    return {"strokes": len(log), "target_now_mm": [round(v * 1000) for v in final],
            "within_reach": abs(final[1]) <= within, "stopped_because": reason, "log": log}


FAR_TOOL_X = 0.275        # straight-down reach at the pressing height
FAR_TILTED_X = 0.325      # reach with the fingers leaning 20 degrees forward
INTO_TILT_DEGREES = 20.0
HOME_EDGE_X = 0.22        # where the table edge sits when the base is at its usual distance
DRIFT_EDGE_X = 0.24       # further out than this, pull back in first
REACH_AHEAD = 0.40        # a pick is comfortable up to here


async def paddle_to_reach(worm: Inchworm, where, *, edge_x, within: float = 0.11, max_strokes: int = 10,
                          grip_guess: float = 0.6, press: float = 0.008, surface_z: float = 0.04) -> dict:
    """Bring a target within reach by paddling along the table and into it; for a base that rolls any way.

    Sideways first, until the target is nearly straight ahead; then toward the table until it is
    near enough. where() and edge_x() give the target and the table edge in the arm frame after
    each stroke (simulator ground truth today, standing in for a camera).
    """
    log = []
    reason = "target within reach"
    for _ in range(max_strokes):
        x, y, _z = where()
        edge = edge_x()
        if edge > DRIFT_EDGE_X and FAR_TILTED_X - (edge + 0.015) >= 0.02:
            # Sideways strokes push the base away from the table; pull back in before it is out of reach.
            length = min(0.10, FAR_TILTED_X - (edge + 0.015), (edge - HOME_EDGE_X + 0.01) / grip_guess)
            start, stroke, label = (FAR_TILTED_X, 0.0), (-length, 0.0), "back in"
        elif abs(y) > within:
            length = min(0.20, max(0.06, (abs(y) - within * 0.6) / grip_guess))
            sign = 1.0 if y > 0 else -1.0
            start, stroke, label = (edge_x() + 0.04, sign * length / 2), (0.0, -sign * length), "along"
        elif x > REACH_AHEAD:
            length = min(0.10, FAR_TILTED_X - (edge + 0.015), (x - REACH_AHEAD + 0.03) / grip_guess)
            if length < 0.02:
                reason = "no room left on the table edge to pull against"
                break
            start, stroke, label = (FAR_TILTED_X, 0.0), (-length, 0.0), "into"
        else:
            break
        result = await paddle(worm, start, stroke, press=press, surface_z=surface_z, tilt_degrees=0.0 if label == "along" else INTO_TILT_DEGREES)
        log.append({"direction": label, **{key: result.get(key) for key in ("tripped", "detail", "tool_travel_mm", "true_base_travel_mm", "true_yaw_degrees")}})
        if result.get("tripped") and len([entry for entry in log if entry["tripped"]]) >= 2:
            reason = f"strokes were stopped: {result.get('detail')}"
            break
    else:
        reason = f"stopped after {max_strokes} strokes"
    final = where()
    reached = abs(final[1]) <= within and final[0] <= REACH_AHEAD
    return {"strokes": len(log), "along_strokes": len([e for e in log if e["direction"] == "along"]),
            "into_strokes": len([e for e in log if e["direction"] != "along"]),
            "target_now_mm": [round(v * 1000) for v in final], "within_reach": reached,
            "stopped_because": reason if reached or reason != "target within reach" else "ran out of useful strokes", "log": log}


async def paddle_out(worm: Inchworm, distance: float, *, edge_x, press: float = 0.008, max_strokes: int = 4,
                     surface_z: float = 0.04, min_start_x: float = 0.0) -> dict:
    """Push the base back out from the table by about distance metres, pressing and pushing the fingertips forward."""
    before, done, strokes = read_cart(), 0.0, 0
    while done < distance - 0.015 and strokes < max_strokes:
        # min_start_x keeps the fingertips clear of the stand's own top when it overhangs the desk.
        start_x = max(edge_x() + 0.035, min_start_x)
        length = min(0.09, FAR_TOOL_X - start_x, (distance - done) / 0.6)
        if length < 0.02:
            break
        result = await paddle(worm, (start_x, 0.0), (length, 0.0), press=press, surface_z=surface_z)
        strokes += 1
        now = read_cart()
        done = (before["x"] - now["x"]) if before and now else done + length * 0.6
        if result.get("tripped") and strokes >= 2:
            break
    return {"strokes": strokes, "moved_out_mm": round(done * 1000, 1)}
