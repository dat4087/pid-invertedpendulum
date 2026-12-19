"""Shared dimensionally consistent three-dimensional Furuta mechanism view.

Every simulator animation uses this module so physical geometry and explanatory
base/motion envelopes cannot silently diverge between balance, swing-up, and
hybrid results. The support and plate are visualization geometry only; they do
not add collision, mass, inertia, or travel limits to the plant equations.
"""

import dataclasses
import math

import numpy as np
from mpl_toolkits.mplot3d.art3d import Poly3DCollection


@dataclasses.dataclass
class MechanismView:
    """Mutable artists and geometry needed to update one mechanism frame."""

    arm_radius_m: float
    pendulum_length_m: float
    circle_phase: np.ndarray
    pendulum_envelope: Poly3DCollection
    arm_line: object
    pendulum_line: object
    pendulum_tip: object

    def update(self, arm_angle_rad, pendulum_angle_rad):
        """Move links and the pendulum plane to the supplied truth angles."""
        theta = arm_angle_rad
        alpha = pendulum_angle_rad
        pivot = np.array(
            [
                self.arm_radius_m * math.cos(theta),
                self.arm_radius_m * math.sin(theta),
                0.0,
            ]
        )
        tangent = np.array([-math.sin(theta), math.cos(theta), 0.0])
        vertical = np.array([0.0, 0.0, 1.0])
        tip = pivot + self.pendulum_length_m * math.sin(alpha) * tangent
        tip[2] = -self.pendulum_length_m * math.cos(alpha)
        envelope_vertices = pivot + self.pendulum_length_m * (
            np.sin(self.circle_phase)[:, np.newaxis] * tangent
            + np.cos(self.circle_phase)[:, np.newaxis] * vertical
        )
        self.pendulum_envelope.set_verts([envelope_vertices])
        self.arm_line.set_data_3d([0.0, pivot[0]], [0.0, pivot[1]], [0.0, 0.0])
        self.pendulum_line.set_data_3d(
            [pivot[0], tip[0]], [pivot[1], tip[1]], [pivot[2], tip[2]]
        )
        self.pendulum_tip.set_data_3d([tip[0]], [tip[1]], [tip[2]])
        return (
            self.pendulum_envelope,
            self.arm_line,
            self.pendulum_line,
            self.pendulum_tip,
        )


def create_mechanism_view(
    axis,
    arm_radius_m,
    pendulum_length_m,
    vertical_support_height_m=0.170,
    base_plate_width_m=0.063,
    base_plate_height_m=0.012,
):
    """Configure an axis and return artists for the measured GL-001 geometry.

    Lengths are meters. The default 170 mm support is directly measured; the
    63 mm plate width comes from the drawing, while its unreported 12 mm visual
    thickness is illustrative. Faint disks show the arm's fixed horizontal
    sweep and the pendulum's arm-relative vertical plane without implying stops.
    """
    values = (
        arm_radius_m,
        pendulum_length_m,
        vertical_support_height_m,
        base_plate_width_m,
        base_plate_height_m,
    )
    if any(not math.isfinite(value) or value <= 0.0 for value in values):
        raise ValueError("mechanism visualization dimensions must be positive")

    extent = 1.15 * (arm_radius_m + pendulum_length_m)
    axis.set_xlim(-extent, extent)
    axis.set_ylim(-extent, extent)
    minimum_z = -1.08 * (vertical_support_height_m + base_plate_height_m)
    maximum_z = 1.15 * pendulum_length_m
    axis.set_zlim(minimum_z, maximum_z)
    # Matplotlib's 3D projection does not preserve equal data-unit scale by
    # default. Match the box aspect to the actual axis spans so one meter has
    # the same projected scale along x, y, and z before ordinary perspective.
    # A hand-selected visual ratio made the vertical pendulum appear longer
    # than the physically longer horizontal arm.
    axis.set_box_aspect((2.0 * extent, 2.0 * extent, maximum_z - minimum_z))
    axis.set_xlabel("x (m)")
    axis.set_ylabel("y (m)")
    axis.set_zlabel("z (m)")
    axis.set_title("Furuta mechanism")
    axis.view_init(elev=24, azim=-55)

    phase = np.linspace(0.0, 2.0 * math.pi, 73)
    support_radius_m = 0.07 * arm_radius_m
    support_phase = np.linspace(0.0, 2.0 * math.pi, 25)
    support_phase_grid, support_z_grid = np.meshgrid(
        support_phase, np.linspace(-vertical_support_height_m, 0.0, 2)
    )
    axis.plot_surface(
        support_radius_m * np.cos(support_phase_grid),
        support_radius_m * np.sin(support_phase_grid),
        support_z_grid,
        color="dimgray",
        alpha=0.55,
        linewidth=0.0,
        shade=True,
    )

    plate_radius_m = base_plate_width_m / 2.0
    plate_top_z = -vertical_support_height_m
    plate_bottom_z = plate_top_z - base_plate_height_m
    plate_phase_grid, plate_z_grid = np.meshgrid(
        support_phase, np.array([plate_bottom_z, plate_top_z])
    )
    axis.plot_surface(
        plate_radius_m * np.cos(plate_phase_grid),
        plate_radius_m * np.sin(plate_phase_grid),
        plate_z_grid,
        color="slategray",
        alpha=0.65,
        linewidth=0.0,
        shade=True,
    )
    plate_edge = np.column_stack(
        (
            plate_radius_m * np.cos(support_phase),
            plate_radius_m * np.sin(support_phase),
            np.full_like(support_phase, plate_bottom_z),
        )
    )
    plate_top = plate_edge.copy()
    plate_top[:, 2] = plate_top_z
    axis.add_collection3d(
        Poly3DCollection(
            [plate_edge, plate_top],
            facecolor="slategray",
            edgecolor="dimgray",
            linewidth=0.5,
            alpha=0.65,
        )
    )

    arm_envelope_vertices = np.column_stack(
        (
            arm_radius_m * np.cos(phase),
            arm_radius_m * np.sin(phase),
            np.zeros_like(phase),
        )
    )
    axis.add_collection3d(
        Poly3DCollection(
            [arm_envelope_vertices],
            facecolor="tab:blue",
            edgecolor="tab:blue",
            linewidth=0.7,
            alpha=0.07,
        )
    )
    pendulum_envelope = Poly3DCollection(
        [np.zeros((len(phase), 3))],
        facecolor="tab:orange",
        edgecolor="tab:orange",
        linewidth=0.7,
        alpha=0.07,
    )
    axis.add_collection3d(pendulum_envelope)
    axis.plot([0.0], [0.0], [0.0], marker="o", color="black")
    (arm_line,) = axis.plot([], [], [], linewidth=5, color="tab:blue")
    (pendulum_line,) = axis.plot([], [], [], linewidth=4, color="tab:orange")
    (pendulum_tip,) = axis.plot([], [], [], marker="o", markersize=7, color="tab:red")
    return MechanismView(
        arm_radius_m,
        pendulum_length_m,
        phase,
        pendulum_envelope,
        arm_line,
        pendulum_line,
        pendulum_tip,
    )
