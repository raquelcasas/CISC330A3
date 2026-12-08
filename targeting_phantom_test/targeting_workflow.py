"""Phantom Targeting Workflow: ideal straight needle, coincident robot/MRI home frames.

From the project root, run `python -m targeting_phantom_test.targeting_workflow` to print the joint settings and predicted
marker positions for T1-T3 and write figures/targeting-workflow/home-and-three-targets.png.
"""

from dataclasses import dataclass

import numpy as np
from utils.config import (
    FIGURES, MARKER_POSITIONS_ROBOT_MM as HOME_MARKERS, MARKER_NAMES,
    NEEDLE_ANGLE_DEG, ROBOT_RADIUS_MM, MAX_PROSTATE_RADIUS_MM,
    PROSTATE_CENTRE_DISTANCE_MM,
)
from utils.math_and_transforms import (
    rotation_matrix_z, homogeneous_transform, transform_points,
)
from utils.display import INK, ORANGE, TEAL, xyz

TARGETS = {"T1": (-10., -50., 55.), "T2": (10., -60., 55.), "T3": (10., -55., 40.)}
NEEDLE_ANGLE = np.deg2rad(NEEDLE_ANGLE_DEG)
PHANTOM_CENTRE_Z_MM = 50.0 # Separate from the workspace.py simulation centre.
HOME_DIRECTION = np.array([0., -np.sin(NEEDLE_ANGLE), np.cos(NEEDLE_ANGLE)])


@dataclass(frozen=True)
class Joints:
    translation_mm: float
    rotation_deg: float
    insertion_mm: float    # Distance along the straight needle, measured from Ctr.


def inverse_kinematics(target):
    x, y, z = target
    radius = np.hypot(x, y)
    rotation = np.rad2deg(np.arctan2(x, -y)) if radius else 0.0
    insertion = radius / np.sin(NEEDLE_ANGLE)
    translation = z - insertion * np.cos(NEEDLE_ANGLE)
    return Joints(translation, rotation, insertion)


def move_with_shaft(points, joints):
    rotation = rotation_matrix_z(np.deg2rad(joints.rotation_deg))
    T = homogeneous_transform(rotation, [0., 0., joints.translation_mm])
    points = np.asarray(points, dtype=float)
    # Preserve the original interface for one point (3,) or many (N, 3).
    moved = transform_points(np.atleast_2d(points), T)
    return moved[0] if points.ndim == 1 else moved


def predicted_markers(joints):
    return move_with_shaft(HOME_MARKERS, joints)


def forward_tip(joints):
    return move_with_shaft(joints.insertion_mm * HOME_DIRECTION, joints)


# -------------------------------------------------------------------- 3D scene

def draw_configuration(ax, joints, active):
    from mpl_toolkits.mplot3d import proj3d

    # For a side view of the shaft, plot scanner Z horizontally and Y vertically.
    ax.set(xlim=(-130, 95), ylim=(-42, 42), zlim=(-90, 25),
           xlabel="Z (mm)", ylabel="X (mm)", zlabel="Y (mm)")
    ax.set_box_aspect((225, 84, 115))
    ax.view_init(elev=18, azim=-72)
    ax.set_proj_type("ortho")
    ax.set_xticks([-100, -50, 0, 50])
    ax.set_yticks([-30, 0, 30])
    ax.set_zticks([-75, -50, -25, 0])
    ax.tick_params(labelsize=7, pad=0)
    for axis in (ax.xaxis, ax.yaxis, ax.zaxis):
        axis.pane.fill = False
    ax.grid(False)

    def label(point, text, offset, color):
        x, y, z = point
        u, v, _ = proj3d.proj_transform(z, x, y, ax.get_proj())
        ax.annotate(text, (u, v), xytext=offset, textcoords="offset points",
                    fontsize=8, color=color, fontweight="bold")

    # Schematic prostate sphere and 30 mm diameter shaft.
    longitude, latitude = np.meshgrid(np.linspace(0, 2*np.pi, 19), np.linspace(0, np.pi, 11))
    R = MAX_PROSTATE_RADIUS_MM
    ax.plot_wireframe(PHANTOM_CENTRE_Z_MM + R*np.cos(latitude),
                      R*np.sin(latitude)*np.cos(longitude),
                      -PROSTATE_CENTRE_DISTANCE_MM + R*np.sin(latitude)*np.sin(longitude), lw=.45,
                      color="#718797", alpha=.50)
    a, z = np.meshgrid(np.linspace(0, 2*np.pi, 25), [-108., 24.])
    ax.plot_surface(z + joints.translation_mm, ROBOT_RADIUS_MM*np.cos(a), ROBOT_RADIUS_MM*np.sin(a),
                    color="#648898", alpha=.13, shade=False)
    ax.plot(z[:, 0] + joints.translation_mm, [0, 0], [0, 0], "--", color=INK, lw=.9)
    markers = predicted_markers(joints)
    ax.plot(markers[:2, 2], markers[:2, 0], markers[:2, 1], color=INK, lw=1)
    ax.scatter(markers[:, 2], markers[:, 0], markers[:, 1], color=TEAL, s=25, depthshade=False)
    for point, name, offset in zip(markers, MARKER_NAMES, [(3, -10), (2, 5), (-13, -10)]):
        label(point, name, offset, TEAL)

    origin = np.array([0., 0., joints.translation_mm])
    tip = forward_tip(joints)
    ax.plot([origin[2], tip[2]], [origin[0], tip[0]], [origin[1], tip[1]],
            color=ORANGE, lw=2.5)
    ax.scatter(tip[2], tip[0], tip[1], color=ORANGE, s=17, depthshade=False)
    offsets = {"T1": (5, -1), "T2": (2, -12), "T3": (-15, 5)}
    for name, (x, y, z) in TARGETS.items():
        color = ORANGE if name == active or active is None else "#8e9ba4"
        ax.scatter(z, x, y, edgecolors=color, facecolors="none", marker="o",
                   s=64 if name == active else 35, linewidths=1.1, depthshade=False)
        if name == active or active is None:
            label((x, y, z), name, offsets[name], color)


def plot_phantom(configurations, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D

    fig = plt.figure(figsize=(11, 8))
    fig.subplots_adjust(left=.03, right=.97, top=.89, bottom=.10, wspace=.02, hspace=.16)
    fig.suptitle("Targeting Workflow · 3D scene and configurations", y=.97,
                 color=INK, fontweight="bold", fontsize=17)
    for i, (name, joints) in enumerate([(None, Joints(0., 0., 0.)), *configurations.items()]):
        ax = fig.add_subplot(2, 2, i + 1, projection="3d")
        draw_configuration(ax, joints, name)
        title = f"{name}  |  needle inserted" if name else "Home  |  needle retracted"
        ax.set_title(title, color=INK, fontsize=12, fontweight="bold", pad=0)
    handles = [Line2D([], [], color="#718797", lw=1, label="Prostate phantom"),
               Line2D([], [], color=INK, ls="--", label="Shaft axis"),
               Line2D([], [], color=TEAL, marker="o", ls="", label="M1–M3"),
               Line2D([], [], color=ORANGE, lw=2, marker=".", label="Needle and tip"),
               Line2D([], [], markeredgecolor=ORANGE, markerfacecolor="none",
                      marker="o", ls="", label="Lesion target")]
    fig.legend(handles=handles, loc="lower center", ncol=5, frameon=False,
               bbox_to_anchor=(.5, .02), fontsize=9)
    fig.savefig(path, dpi=160, facecolor="white")
    plt.close(fig)


def main():
    """Print the target tables (markdown) and write the four-panel figure."""
    figure_path = FIGURES / "targeting-workflow" / "home-and-three-targets.png"
    figure_path.parent.mkdir(parents=True, exist_ok=True)
    configurations = {name: inverse_kinematics(target) for name, target in TARGETS.items()}

    print("\nTarget configurations\n")
    print("| Target | Target XYZ (mm) | Translation (mm) | Rotation (°) | "
          "Insertion along needle (mm) | Forward tip XYZ (mm) | Tip error (mm) |")
    print("|---|---|---:|---:|---:|---|---:|")
    for name, joints in configurations.items():
        target = TARGETS[name]
        tip = forward_tip(joints)
        np.testing.assert_allclose(tip, target, rtol=0., atol=1e-10)
        print(f"| {name} | {xyz(target)} | {joints.translation_mm:.2f} | "
              f"{joints.rotation_deg:.2f} | {joints.insertion_mm:.2f} | "
              f"{xyz(tip)} | {np.linalg.norm(tip - target):.2e} |")

    print("\nPost-motion markers (fixed MRI frame)\n")
    print("| Target | M1 XYZ (mm) | M2 XYZ (mm) | M3 XYZ (mm) |")
    print("|---|---|---|---|")
    for name, joints in configurations.items():
        print(f"| {name} | " + " | ".join(xyz(p) for p in predicted_markers(joints)) + " |")

    plot_phantom(configurations, figure_path)
    print(f"\nFigure written to {figure_path}")


if __name__ == "__main__":
    main()
