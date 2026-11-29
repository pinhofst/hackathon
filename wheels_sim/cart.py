"""The wheeled laptop stand the arm rides on, and the fixed desk it pulls against.

Every number here is a guess about hardware we have not measured; override them
with WHEELS_* environment variables when starting the simulator.
"""

import json
import os
from dataclasses import asdict, dataclass
from pathlib import Path

from mujoco_runtime import mujoco

CART_STATE_FILE = "cart_state.json"


def _env(name: str, default: float) -> float:
    return float(os.environ.get(f"WHEELS_{name}", default))


@dataclass(frozen=True)
class CartSettings:
    # Caster resistance: Coulomb force on each planar axis (N) and viscous term (N s/m).
    frictionloss_newtons: float = _env("FRICTIONLOSS", 5.0)
    damping: float = _env("DAMPING", 10.0)
    # 1 lumps the caster drag on the x, y and yaw joints (independent limits). 4 puts a quarter
    # of it at each of four casters, so off-centre pulls trade sliding against pivoting.
    caster_count: int = int(_env("CASTERS", 1))
    caster_half_length_meters: float = _env("CASTER_HALF_LENGTH", 0.24)
    caster_half_width_meters: float = _env("CASTER_HALF_WIDTH", 0.22)
    # Fixed (non-swivel) wheels roll along one axis of the base and must skid across it:
    # "x" is the arm's forward axis, "y" its sideways axis, "" means casters that roll any way.
    # frictionloss_newtons is then the rolling drag and skid_newtons the sideways skid force.
    roll_axis: str = os.environ.get("WHEELS_ROLL_AXIS", "")
    skid_newtons: float = _env("SKID", 12.0)
    # The base's top surface, centred on the wheels: length along X, width along Y.
    # Zero keeps the laptop stand's top.
    top_length_meters: float = _env("TOP_LENGTH", 0.0)
    top_width_meters: float = _env("TOP_WIDTH", 0.0)
    # Stand, belongings and weights on the feet.
    mass_kilograms: float = _env("MASS", 10.0)
    # Casters sit about this far from the yaw axis; scales the yaw resistance.
    caster_radius_meters: float = _env("CASTER_RADIUS", 0.22)
    # Stand top (the arm's mounting surface) above the floor, stand lowered.
    top_height_meters: float = _env("TOP_HEIGHT", 0.70)
    # Arm base ahead of the stand's post.
    arm_offset_meters: float = _env("ARM_OFFSET", 0.15)
    # Where the stand's (visual-only) post stands, along X from the casters' centre. Zero is the
    # centre; "back" puts it at the back edge of the top, behind the arm, for a C-shaped stand
    # whose top overhangs a desk while its feet run under it.
    post_x: str = os.environ.get("WHEELS_POST_X", "0")
    # The arm's sideways position on the base and its turn about vertical (degrees, + is left),
    # for an arm clamped at a corner or on the diagonal.
    arm_y_meters: float = _env("ARM_Y", 0.0)
    arm_yaw_degrees: float = _env("ARM_YAW", 0.0)
    # Desk front edge ahead of the arm base, and desk top above the stand top.
    desk_edge_meters: float = _env("DESK_EDGE", 0.22)
    desk_rise_meters: float = _env("DESK_RISE", 0.04)
    # Fixed bar on the desk: centre ahead of the arm base, width (along X) and height.
    bar_distance_meters: float = _env("BAR_DISTANCE", 0.25)
    bar_width_meters: float = _env("BAR_WIDTH", 0.02)
    bar_height_meters: float = _env("BAR_HEIGHT", 0.03)
    # Square pegs on the desk for sideways strokes: X ahead of the arm base, the first peg's Y,
    # how many, and their spacing along Y. Zero pegs leaves them out.
    peg_count: int = int(_env("PEG_COUNT", 0))
    peg_x_meters: float = _env("PEG_X", 0.24)
    peg_y_meters: float = _env("PEG_Y", 0.12)
    peg_spacing_meters: float = _env("PEG_SPACING", 0.24)
    peg_width_meters: float = 0.02
    # The desk's centre along Y and half its width, for long benches.
    desk_y_meters: float = _env("DESK_Y", 0.0)
    desk_half_width_meters: float = _env("DESK_HALF_WIDTH", 0.6)
    # More cubes on the desk: "x,y;x,y" in metres ahead of / left of the arm base.
    extra_objects: str = os.environ.get("WHEELS_EXTRA_OBJECTS", "")
    # A cube on the desk for the fetch demo, ahead of the arm base; 0 leaves it out.
    # The arm's reach at desk height ends near 0.48 m.
    object_distance_meters: float = _env("OBJECT_DISTANCE", 0.54)
    object_y_meters: float = _env("OBJECT_Y", 0.0)
    # A marked drop-off square on the desk (arm frame at the start); 0, 0 leaves it out.
    basket_x_meters: float = _env("BASKET_X", 0.0)
    basket_y_meters: float = _env("BASKET_Y", 0.0)
    # How far back the overview camera sits; wider scenes need more.
    overview_distance_meters: float = _env("OVERVIEW_DISTANCE", 0.95)
    object_width_meters: float = _env("OBJECT_WIDTH", 0.03)
    object_height_meters: float = _env("OBJECT_HEIGHT", 0.03)
    # 1 stands the object on the floor instead of on the desk.
    object_on_floor: int = int(_env("OBJECT_ON_FLOOR", 0))
    # "desk" is a desk with a bar across it; "leg" is one table leg ahead of the arm and no desk.
    anchor: str = os.environ.get("WHEELS_ANCHOR", "desk")
    leg_width_meters: float = _env("LEG_WIDTH", 0.04)
    # Where fetched things go: a spot on the stand top, in the arm's frame (x, y).
    tray_x_meters: float = _env("TRAY_X", 0.0)
    tray_y_meters: float = _env("TRAY_Y", -0.17)
    # 1 replaces the fixed leg with a partner: a second wheeled box (rolls along X only) whose
    # 40 mm post, at its near end, stands bar_distance_meters ahead of the arm base. Nothing is
    # fixed. Both bases have brakes, set from brakes.json in the socket directory.
    partner: int = int(_env("PARTNER", 0))
    partner_mass_kilograms: float = _env("PARTNER_MASS", 5.0)
    partner_frictionloss_newtons: float = _env("PARTNER_FRICTIONLOSS", 2.0)
    partner_length_meters: float = _env("PARTNER_LENGTH", 0.55)
    brake_newtons: float = _env("BRAKE", 60.0)


BRAKES_FILE = "brakes.json"


def add_partner(spec: mujoco.MjSpec, settings: CartSettings) -> None:
    """A second wheeled box ahead of the arm, carrying a post at its near end; no motors, no arm.

    Only the post collides, so the gripper can work above the partner's lid without touching it.
    """
    box, cylinder = mujoco.mjtGeom.mjGEOM_BOX, mujoco.mjtGeom.mjGEOM_CYLINDER
    visual = {"contype": 0, "conaffinity": 0}
    half_post = settings.leg_width_meters / 2
    post_x = settings.arm_offset_meters + settings.bar_distance_meters
    near = post_x - half_post
    half_l, half_w, top = settings.partner_length_meters / 2, 0.19, settings.top_height_meters
    partner = spec.worldbody.add_body(name="partner", pos=[near + half_l, 0, 0])
    partner.explicitinertial = True
    partner.mass = settings.partner_mass_kilograms
    partner.ipos = [0, 0, top / 2]
    partner.inertia = [0.2, 0.2, 0.2]
    partner.add_joint(name="partner_x", type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[1, 0, 0],
                      damping=settings.damping, frictionloss=settings.partner_frictionloss_newtons)
    partner.add_geom(type=box, size=[half_l, half_w, 0.01], pos=[0, 0, top - 0.01], rgba=[0.9, 0.85, 0.75, 1], **visual)
    partner.add_geom(type=box, size=[half_l - 0.01, half_w - 0.01, (top - 0.06) / 2], pos=[0, 0, 0.04 + (top - 0.06) / 2],
                     rgba=[0.95, 0.8, 0.6, 0.45], **visual)
    for x in (half_l - 0.06, -half_l + 0.06):
        for y in (half_w - 0.04, -half_w + 0.04):
            partner.add_geom(type=cylinder, size=[0.02, 0.012, 0], pos=[x, y, 0.02], quat=[0.7071, 0.7071, 0, 0],
                             rgba=[0.15, 0.15, 0.15, 1], **visual)
    partner.add_geom(name="bar", type=box, size=[half_post, half_post, 0.375], pos=[-half_l + half_post, 0, 0.375],
                     rgba=[0.9, 0.3, 0.1, 1])
    world = spec.worldbody
    # Floor marks every 100 mm, with a longer one every 500 mm, to read both bases' travel.
    for index in range(-4, 16):
        long = index % 5 == 0
        world.add_geom(type=box, size=[0.004 if not long else 0.006, 0.40 if long else 0.30, 0.0005],
                       pos=[0.1 * index, 0, 0.0005], rgba=[1.0, 0.85, 0.1, 1], **visual)
    # Side view of both bases and the floor marks.
    world.add_camera(name="pair", pos=[0.55, -2.05, 0.75], xyaxes=[1, 0, 0, 0, 0.26, 0.966], fovy=45)
    world.add_camera(name="behind", pos=[settings.arm_offset_meters - 0.75, 0.0, 1.15],
                     xyaxes=[0, -1, 0, 0.64, 0, 0.77], fovy=52)


def add_cart(spec: mujoco.MjSpec, settings: CartSettings) -> mujoco.MjsBody:
    """Add the stand as a planar body (x, y, yaw) and return it; arms attach to it."""
    top = settings.top_height_meters
    cart = spec.worldbody.add_body(name="cart")
    cart.explicitinertial = True
    cart.mass = settings.mass_kilograms
    cart.ipos = [0.0, 0.0, 0.35]
    cart.inertia = [1.0, 1.0, settings.mass_kilograms * 0.2**2]
    for name, axis in (("cart_x", [1, 0, 0]), ("cart_y", [0, 1, 0])):
        cart.add_joint(
            name=name,
            type=mujoco.mjtJoint.mjJNT_SLIDE,
            axis=axis,
            damping=settings.damping,
            frictionloss=settings.frictionloss_newtons,
        )
    lumped = settings.caster_count != 4
    for joint in cart.joints:
        if not lumped:
            joint.frictionloss = 0.0
    cart.add_joint(
        name="cart_yaw",
        type=mujoco.mjtJoint.mjJNT_HINGE,
        axis=[0, 0, 1],
        damping=settings.damping * settings.caster_radius_meters**2,
        frictionloss=settings.frictionloss_newtons * settings.caster_radius_meters if lumped else 0.0,
    )
    if not lumped:
        # Each caster's travel along world X and Y, linearised about zero yaw, as a fixed
        # tendon carrying a quarter of the drag. Good for the yaw angles a stroke produces.
        quarter = settings.frictionloss_newtons / 4
        along = {"x": (quarter, settings.skid_newtons / 4), "y": (settings.skid_newtons / 4, quarter)}
        friction_x, friction_y = along.get(settings.roll_axis, (quarter, quarter))
        half_x, half_y = settings.caster_half_length_meters, settings.caster_half_width_meters
        for index, (cx, cy) in enumerate(((half_x, half_y), (half_x, -half_y), (-half_x, half_y), (-half_x, -half_y))):
            along_x = spec.add_tendon(name=f"caster{index}_x", frictionloss=friction_x)
            along_x.wrap_joint("cart_x", 1.0)
            along_x.wrap_joint("cart_yaw", -cy)
            along_y = spec.add_tendon(name=f"caster{index}_y", frictionloss=friction_y)
            along_y.wrap_joint("cart_y", 1.0)
            along_y.wrap_joint("cart_yaw", cx)
    grey, dark = [0.75, 0.75, 0.78, 1], [0.15, 0.15, 0.15, 1]
    box, cylinder = mujoco.mjtGeom.mjGEOM_BOX, mujoco.mjtGeom.mjGEOM_CYLINDER
    arm_x = settings.arm_offset_meters
    visual = {"contype": 0, "conaffinity": 0}
    if settings.top_length_meters > 0:
        # A wheeled storage box: the lid is the only part that collides; walls are for show.
        half_l, half_w = settings.top_length_meters / 2, settings.top_width_meters / 2
        cart.add_geom(name="cart_top", type=box, size=[half_l, half_w, 0.01], pos=[0, 0, top - 0.01],
                      rgba=[0.8, 0.85, 0.9, 1])
        cart.add_geom(type=box, size=[half_l - 0.01, half_w - 0.01, (top - 0.06) / 2],
                      pos=[0, 0, 0.04 + (top - 0.06) / 2], rgba=[0.75, 0.85, 0.95, 0.35], **visual)
        cart.add_geom(type=cylinder, size=[0.035, 0.0005, 0], rgba=[0.2, 0.6, 0.9, 1],
                      pos=[arm_x + settings.tray_x_meters, settings.tray_y_meters, top + 0.0005], **visual)
        for x in (half_l - 0.06, -half_l + 0.06):
            for y in (half_w - 0.04, -half_w + 0.04):
                cart.add_geom(type=cylinder, size=[0.02, 0.012, 0], pos=[x, y, 0.02],
                              quat=[0.7071, 0.7071, 0, 0] if settings.roll_axis != "y" else [0.7071, 0, 0.7071, 0],
                              rgba=dark, **visual)
        return cart
    # The top the arm is clamped to; the only part of the stand that collides.
    cart.add_geom(
        name="cart_top",
        type=box,
        size=[0.24, 0.23, 0.01],
        pos=[arm_x - 0.17, 0, top - 0.01],
        rgba=[0.55, 0.4, 0.25, 1],
    )
    post = arm_x - 0.17 - 0.24 + 0.03 if settings.post_x == "back" else float(settings.post_x)
    cart.add_geom(type=cylinder, size=[0.025, (top - 0.07) / 2, 0],
                  pos=[post, 0, 0.05 + (top - 0.07) / 2], rgba=grey, **visual)
    cart.add_geom(type=box, size=[0.02, 0.28, 0.015], pos=[0.22, 0, 0.06], rgba=grey, **visual)
    back = min(post, -0.24)
    cart.add_geom(type=box, size=[(0.24 - back) / 2, 0.02, 0.015], pos=[(0.24 + back) / 2, 0, 0.06], rgba=grey, **visual)
    cart.add_geom(type=cylinder, size=[0.035, 0.0005, 0], rgba=[0.2, 0.6, 0.9, 1],
                  pos=[arm_x + settings.tray_x_meters, settings.tray_y_meters, top + 0.0005], **visual)
    for x, y in ((0.22, 0.27), (0.22, -0.27), (min(-0.22, post), 0.0), (0.22, 0.0)):
        cart.add_geom(type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[0.025, 0, 0],
                      pos=[x, y, 0.025], rgba=dark, **visual)
    return cart


def add_desk(spec: mujoco.MjSpec, settings: CartSettings) -> None:
    """A fixed desk with a bar across its top, in front of the stand."""
    world = spec.worldbody
    box = mujoco.mjtGeom.mjGEOM_BOX
    arm_x = settings.arm_offset_meters
    desk_top = settings.top_height_meters + settings.desk_rise_meters
    if settings.partner:
        add_partner(spec, settings)
        return
    if settings.anchor == "leg":
        # One fixed table leg from the floor to above the arm; the gripper hooks behind it.
        half = settings.leg_width_meters / 2
        if settings.peg_count:
            # Table legs at the peg positions, for sideways travel.
            for index in range(settings.peg_count):
                world.add_geom(name=f"peg{index}", type=box, size=[half, half, 0.375], rgba=[0.9, 0.3, 0.1, 1],
                               pos=[arm_x + settings.peg_x_meters,
                                    settings.peg_y_meters + index * settings.peg_spacing_meters, 0.375])
        else:
            world.add_geom(name="bar", type=box, size=[half, half, 0.375],
                           pos=[arm_x + settings.bar_distance_meters, 0, 0.375], rgba=[0.9, 0.3, 0.1, 1])
        world.add_geom(type=box, size=[0.35, 0.30, 0.012], pos=[arm_x + settings.bar_distance_meters + 0.31, 0.26, 0.762],
                       rgba=[0.85, 0.82, 0.75, 0.5], contype=0, conaffinity=0)
        if settings.object_distance_meters > 0 and not settings.object_on_floor:
            # A stool-like platform for the object, its top a little above the lid.
            top_z = settings.top_height_meters + settings.desk_rise_meters
            world.add_geom(name="platform", type=box, size=[0.09, 0.09, top_z / 2], rgba=[0.85, 0.82, 0.75, 1],
                           pos=[arm_x + settings.object_distance_meters, settings.object_y_meters, top_z / 2])
        if settings.basket_x_meters or settings.basket_y_meters:
            # A second stool with the drop-off marker on top.
            top_z = settings.top_height_meters + settings.desk_rise_meters
            world.add_geom(name="basket_stool", type=box, size=[0.09, 0.09, top_z / 2], rgba=[0.85, 0.82, 0.75, 1],
                           pos=[arm_x + settings.basket_x_meters, settings.basket_y_meters, top_z / 2])
            world.add_geom(name="basket", type=box, size=[0.045, 0.045, 0.001], contype=0, conaffinity=0,
                           pos=[arm_x + settings.basket_x_meters, settings.basket_y_meters, top_z + 0.001],
                           rgba=[0.2, 0.6, 0.9, 1])
        world.add_camera(name="behind", pos=[arm_x - 0.75, 0.0, 1.15], xyaxes=[0, -1, 0, 0.64, 0, 0.77], fovy=52)
        world.add_camera(name="clip", pos=[0.25, -1.05, 0.75], xyaxes=[1, 0, 0, 0, 0.42, 0.91], fovy=50)
        for index in range(3):
            world.add_geom(type=box, size=[0.004, 0.33, 0.0005], pos=[0.30 + 0.1 * index, 0, 0.0005],
                           rgba=[1.0, 0.85, 0.1, 1], contype=0, conaffinity=0)
        return
    edge = arm_x + settings.desk_edge_meters
    half_width = settings.desk_half_width_meters
    world.add_geom(name="desk", type=box, size=[0.30, half_width, 0.015],
                   pos=[edge + 0.30, settings.desk_y_meters, desk_top - 0.015], rgba=[0.85, 0.82, 0.75, 1])
    # A camera behind and above a low bench, for the box travelling along it.
    world.add_camera(name="bench", pos=[arm_x - 0.95, settings.desk_y_meters, desk_top + 0.71],
                     xyaxes=[0, -1, 0, 0.515, 0, 0.857], fovy=62)
    for y in (settings.desk_y_meters + half_width - 0.05, settings.desk_y_meters - half_width + 0.05):
        world.add_geom(type=box, size=[0.02, 0.02, (desk_top - 0.03) / 2],
                       pos=[edge + 0.04, y, (desk_top - 0.03) / 2],
                       rgba=[0.3, 0.3, 0.3, 1], contype=0, conaffinity=0)
    world.add_geom(
        name="bar",
        type=box,
        size=[settings.bar_width_meters / 2, 0.30, settings.bar_height_meters / 2],
        pos=[arm_x + settings.bar_distance_meters, 0,
             desk_top + settings.bar_height_meters / 2],
        rgba=[0.9, 0.3, 0.1, 1],
    )
    for index in range(settings.peg_count):
        world.add_geom(
            name=f"peg{index}", type=box,
            size=[settings.peg_width_meters / 2, settings.peg_width_meters / 2, 0.02],
            pos=[arm_x + settings.peg_x_meters,
                 settings.peg_y_meters + index * settings.peg_spacing_meters, desk_top + 0.02],
            rgba=[0.9, 0.3, 0.1, 1],
        )
    if settings.basket_x_meters or settings.basket_y_meters:
        world.add_geom(name="basket", type=box, size=[0.045, 0.045, 0.001], contype=0, conaffinity=0,
                       pos=[arm_x + settings.basket_x_meters, settings.basket_y_meters, desk_top + 0.001],
                       rgba=[0.2, 0.6, 0.9, 1])
    # A camera behind the stand looking at the desk, for sideways travel.
    world.add_camera(name="behind", pos=[arm_x - 0.62, 0.0, 1.52], xyaxes=[0, -1, 0, 0.64, 0, 0.77], fovy=52)
    # Floor marks every 100 mm ahead of the stand's front foot, to read travel off the clip.
    for index in range(3):
        world.add_geom(type=box, size=[0.004, 0.33, 0.0005], pos=[0.245 + 0.1 * index, 0, 0.0005],
                       rgba=[1.0, 0.85, 0.1, 1], contype=0, conaffinity=0)
    # A fixed camera for the demo clip.
    world.add_camera(name="clip", pos=[0.20, -1.15, 1.05], xyaxes=[1, 0, 0, 0, 0.42, 0.91], fovy=50)


def add_object(spec: mujoco.MjSpec, settings: CartSettings) -> None:
    """A light cube on the desk, beyond the arm's reach."""
    if settings.object_distance_meters <= 0:
        return
    desk_top = 0.0 if settings.object_on_floor else settings.top_height_meters + settings.desk_rise_meters
    half_w, half_h = settings.object_width_meters / 2, settings.object_height_meters / 2
    block = spec.worldbody.add_body(
        name="object",
        pos=[settings.arm_offset_meters + settings.object_distance_meters, settings.object_y_meters,
             desk_top + half_h],
    )
    block.add_freejoint()
    block.add_geom(name="object", type=mujoco.mjtGeom.mjGEOM_BOX, size=[half_w, half_w, half_h],
                   mass=0.03 if settings.object_height_meters < 0.05 else 0.08, rgba=[0.2, 0.75, 0.3, 1], friction=[1.5, 0.02, 0.0002], condim=4)
    colours = ([0.85, 0.2, 0.2, 1], [0.95, 0.75, 0.1, 1], [0.6, 0.3, 0.8, 1])
    for index, pair in enumerate(filter(None, settings.extra_objects.split(";")), start=1):
        x, y = (float(value) for value in pair.split(","))
        extra = spec.worldbody.add_body(name=f"object{index}", pos=[settings.arm_offset_meters + x, y, desk_top + half_h])
        extra.add_freejoint()
        extra.add_geom(name=f"object{index}", type=mujoco.mjtGeom.mjGEOM_BOX, size=[half_w, half_w, half_h], mass=0.03,
                       rgba=colours[(index - 1) % len(colours)], friction=[1.5, 0.02, 0.0002], condim=4)


class CartMonitor:
    """Ground truth for experiments only: the real stand has no such sensor."""

    def __init__(self, model: mujoco.MjModel, directory: Path, settings: CartSettings) -> None:
        self._addresses = [int(model.joint(n).qposadr[0]) for n in ("cart_x", "cart_y", "cart_yaw")]
        self._path = directory / CART_STATE_FILE
        self._settings = asdict(settings)
        names = [model.body(index).name for index in range(model.nbody)]
        self._object = model.body("object").id if "object" in names else None
        self._objects = [model.body(name).id for name in names if name.startswith("object")]
        self._base = next(model.body(name).id for name in names if name.endswith("base_link"))
        # Every arm's base, for two-arm scenes: objects in each arm's own frame.
        self._bases = {name.removesuffix("base_link").rstrip("_") or name: model.body(name).id
                       for name in names if name.endswith("base_link")}
        geoms = [model.geom(index).name for index in range(model.ngeom)]
        self._basket = model.geom("basket").id if "basket" in geoms else None
        joints = [model.joint(index).name for index in range(model.njnt)]
        self._partner = int(model.joint("partner_x").qposadr[0]) if "partner_x" in joints else None
        self._model, self._steps, self._brake_newtons = model, 0, settings.brake_newtons
        self._brakes_path = directory / BRAKES_FILE
        # Each base's dofs and their free-rolling frictionloss; a brake raises them to brake_newtons.
        self._dofs = {"a": [int(model.joint(n).dofadr[0]) for n in ("cart_x", "cart_y", "cart_yaw")]}
        if self._partner is not None:
            self._dofs["b"] = [int(model.joint("partner_x").dofadr[0])]
        self._free = {k: [float(model.dof_frictionloss[d]) for d in v] for k, v in self._dofs.items()}
        self._brakes = {k: False for k in self._dofs}
        if self._partner is not None:
            self._set_brakes({"a": False, "b": True})

    def _set_brakes(self, wanted: dict) -> None:
        for key, dofs in self._dofs.items():
            locked = bool(wanted.get(key, self._brakes[key]))
            for dof, free in zip(dofs, self._free[key]):
                # The yaw dof's friction is a torque: scale the brake by the caster radius as add_cart does.
                scale = 1.0 if self._model.jnt_type[self._model.dof_jntid[dof]] == mujoco.mjtJoint.mjJNT_SLIDE else 0.22
                self._model.dof_frictionloss[dof] = self._brake_newtons * scale if locked else free
            self._brakes[key] = locked

    def write(self, data: mujoco.MjData) -> None:
        self._steps += 1
        if self._partner is not None and self._steps % 20 == 0:
            try:
                self._set_brakes(json.loads(self._brakes_path.read_text()))
            except (OSError, ValueError):
                pass
        x, y, yaw = (float(data.qpos[a]) for a in self._addresses)
        state = {"x": x, "y": y, "yaw": yaw, "time": float(data.time), "settings": self._settings}
        if self._partner is not None:
            state["partner_x"] = float(data.qpos[self._partner])
            state["brakes"] = dict(self._brakes)
        if self._object is not None:
            # The block in the arm's base frame, which is what RUA calls the world frame.
            offset = data.xpos[self._object] - data.xpos[self._base]
            local = data.xmat[self._base].reshape(3, 3).T @ offset
            state["object_in_arm_frame"] = [round(float(value), 4) for value in local]
            rotation = data.xmat[self._base].reshape(3, 3).T
            state["objects_in_arm_frame"] = [
                [round(float(value), 4) for value in rotation @ (data.xpos[body] - data.xpos[self._base])]
                for body in self._objects]
            state["objects_by_arm"] = {
                arm: [[round(float(v), 4) for v in data.xmat[base].reshape(3, 3).T @ (data.xpos[body] - data.xpos[base])]
                      for body in self._objects]
                for arm, base in self._bases.items()}
            state["objects_world"] = [[round(float(v), 4) for v in data.xpos[body]] for body in self._objects]
        if self._basket is not None:
            offset = data.geom_xpos[self._basket] - data.xpos[self._base]
            local = data.xmat[self._base].reshape(3, 3).T @ offset
            state["basket_in_arm_frame"] = [round(float(value), 4) for value in local]
        scratch = self._path.with_suffix(".tmp")
        scratch.write_text(json.dumps(state))
        os.replace(scratch, self._path)
