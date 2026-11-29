"""Where the cube and tray are in the arm's frame, with or without simulator ground truth.

On hardware there is no cart_state.json: the cube's position is given once (arm frame, mm)
and every relocate's reported moved_mm is subtracted from its X (dead reckoning). Joint
odometry over-reads the true travel by 4-8 mm in simulation, so the estimate drifts by that
much per relocate.
"""

from dataclasses import dataclass, field

from inchworm import read_cart


@dataclass
class ObjectEstimate:
    object_mm: list[float] = field(default_factory=lambda: [540.0, 0.0, 55.0])
    tray_mm: list[float] = field(default_factory=lambda: [0.0, -170.0])
    width_mm: float = 30.0
    # False: never read the simulator's ground truth for the cube or tray (hardware mode).
    use_ground_truth: bool = True
    relocated_mm: float = 0.0

    @property
    def dead_reckoning(self) -> bool:
        return not self.use_ground_truth or read_cart() is None

    def after_relocate(self, moved_mm: float) -> None:
        """The base moved moved_mm toward +X, so a fixed object is that much nearer."""
        self.relocated_mm += moved_mm
        self.object_mm[0] -= moved_mm

    def object_m(self) -> list[float]:
        if not self.dead_reckoning:
            return list(read_cart()["object_in_arm_frame"])
        return [value / 1000 for value in self.object_mm]

    def tray_m(self) -> list[float]:
        if not self.dead_reckoning:
            settings = read_cart().get("settings", {})
            return [settings.get("tray_x_meters", 0.0), settings.get("tray_y_meters", -0.17), 0.0]
        return [self.tray_mm[0] / 1000, self.tray_mm[1] / 1000, 0.0]

    def width_m(self) -> float:
        if not self.dead_reckoning:
            return read_cart().get("settings", {}).get("object_width_meters", self.width_mm / 1000)
        return self.width_mm / 1000

    def source(self) -> str:
        if not self.dead_reckoning:
            return "simulator ground truth; on hardware this comes from the pointing model"
        start_x = self.object_mm[0] + self.relocated_mm
        return (f"given at start (X {start_x:.0f} mm) and adjusted by dead reckoning: "
                f"X reduced by the {self.relocated_mm:.1f} mm relocate reported (joint odometry, "
                f"which over-reads by a few mm)")


def add_arguments(parser) -> None:
    parser.add_argument("--object-mm", type=float, nargs=3, default=[540.0, 0.0, 55.0],
                        metavar=("X", "Y", "Z"), help="cube centre in the arm frame at start")
    parser.add_argument("--tray-mm", type=float, nargs=2, default=[0.0, -170.0], metavar=("X", "Y"))
    parser.add_argument("--no-ground-truth", action="store_true",
                        help="use --object-mm/--tray-mm and dead reckoning, not cart_state.json")


def from_arguments(options) -> ObjectEstimate:
    return ObjectEstimate(list(options.object_mm), list(options.tray_mm),
                          use_ground_truth=not options.no_ground_truth)
