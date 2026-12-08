"""MRI Marker Localization: recover M1-M3 from frequency-encoded readouts.

Run `python3 marker_localization.py` to localize the four test cases, print the
validation tables, and write one plot per PDF case to figures/mri-marker-localization/.
"""

from dataclasses import dataclass
from itertools import product
from pathlib import Path

import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.optimize import nnls
from scipy.signal import find_peaks
from scipy.spatial.distance import cdist, pdist
from scipy.spatial.transform import Rotation


ROOT = Path(__file__).resolve().parent
DATA = ROOT / "data"
FIGURES = ROOT / "figures"

# Assignment geometry in the robot frame, in mm (handout, page 2).
HOME_MARKERS = np.array([[0., -60., -100.],    # M1
                         [0.,   0., -100.],    # M2
                         [0., -10.,  -20.]])   # M3
MARKER_NAMES = ("M1", "M2", "M3")
CAPLET_DIAMETER_MM = 5.0

INK, TEAL, ORANGE = "#203747", "#007367", "#ae421a"


def xyz(point):
    return "(" + ", ".join(f"{v:.2f}" for v in point) + ")"


# ---------------------------------------------------------------- localization

@dataclass
class AxisPeaks:
    centers: np.ndarray
    fractions: np.ndarray
    smoothed: np.ndarray


@dataclass
class TrackingResult:
    markers: np.ndarray       # Rows M1, M2, M3; columns scanner X, Y, Z.
    peak_ids: np.ndarray      # Index of the measured peak used for each coordinate.
    axes: list[AxisPeaks]
    alternatives: list[np.ndarray]   # Other labelings within one score unit of the best.
    resolved_by_origin: bool


def read_scan(path):
    data = np.genfromtxt(path, names=True, delimiter=",", encoding="utf-8-sig")
    if data.dtype.names != ("position_mm", "X", "Y", "Z") or data.shape != (250,):
        raise ValueError(f"{path}: expected 250 rows of position_mm,X,Y,Z")
    positions = data["position_mm"]
    signals = np.column_stack([data[axis] for axis in "XYZ"])
    if not np.all(np.diff(positions) == 1) or not np.isfinite(signals).all():
        raise ValueError(f"{path}: expected a 1 mm grid and finite signals")
    return positions, signals


def detect_peaks(positions, signal):
    # The baseline occupies most of each axis. MAD estimates its noise robustly.
    smooth = gaussian_filter1d(signal, sigma=0.9)  # samples, on the 1 mm grid
    baseline = np.median(smooth)
    noise = 1.4826 * np.median(np.abs(smooth - baseline))
    threshold = max(4 * noise, 0.01)  # readouts are rounded to 0.01
    peaks, _ = find_peaks(smooth, height=baseline + threshold, prominence=threshold)
    if not len(peaks):
        raise ValueError("No peak exceeded the noise threshold on one scanner axis")

    # Divide neighbouring windows at their midpoint so area is counted once.
    boundaries = (positions[peaks[:-1]] + positions[peaks[1:]]) / 2
    centers, areas = [], []
    for i, peak in enumerate(peaks):
        window = np.abs(positions - positions[peak]) <= CAPLET_DIAMETER_MM
        if i > 0:
            window &= positions > boundaries[i - 1]
        if i < len(boundaries):
            window &= positions <= boundaries[i]
        weights = np.maximum(smooth[window] - baseline, 0)
        centers.append(np.average(positions[window], weights=weights))
        areas.append(weights.sum())
    return AxisPeaks(np.array(centers), np.array(areas) / np.sum(areas), smooth)


def signal_residual(peak_ids, axes):
    # Fit one relative brightness per marker. Coincident projections add their
    # contributions, and an unused candidate contributes unexplained signal.
    membership = np.vstack([np.arange(len(axis.centers))[:, None] == peak_ids[:, k]
                            for k, axis in enumerate(axes)])
    observed = np.concatenate([axis.fractions for axis in axes])
    _, residual = nnls(membership.astype(float), observed)
    return residual


def inferred_origin(markers):
    """Translation of the least-squares rigid pose fitted to the measured triangle."""
    home_center = HOME_MARKERS.mean(axis=0)
    measured_center = markers.mean(axis=0)
    rotation, _ = Rotation.align_vectors(markers - measured_center, HOME_MARKERS - home_center)
    return measured_center - rotation.apply(home_center)


def associate_markers(axes, known_origin=None):
    # A candidate 3D point uses one measured center on each axis. Multiple
    # markers may use the same center. No filename or prescribed pose enters here.
    choices = np.array(list(product(*(range(len(a.centers)) for a in axes))))
    points = np.column_stack([a.centers[choices[:, k]] for k, a in enumerate(axes)])
    distances = cdist(points, points)
    d12, d13, d23 = pdist(HOME_MARKERS)
    gate = 2 * CAPLET_DIAMETER_MM
    fits = []
    for m1, m2 in zip(*np.where(np.abs(distances - d12) <= gate)):
        valid_m3 = ((np.abs(distances[m1] - d13) <= gate)
                    & (np.abs(distances[m2] - d23) <= gate))
        for m3 in np.flatnonzero(valid_m3):
            rows = [m1, m2, m3]
            errors = pdist(points[rows]) - [d12, d13, d23]
            geometry_cost = np.sum((errors / (CAPLET_DIAMETER_MM / 2)) ** 2)
            area_cost = (signal_residual(choices[rows], axes) / 0.15) ** 2
            fits.append((geometry_cost + area_cost, rows))
    if not fits:
        raise ValueError("No peak association is consistent with the marker triangle")
    fits.sort(key=lambda fit: fit[0])
    tied = [rows for score, rows in fits if score <= fits[0][0] + 1.0]
    resolved = False
    if len(tied) > 1 and known_origin is not None:
        # Only break a tie if the closest and next-closest fitted origins
        # differ in distance to the known pivot by more than one sample.
        def pivot_error(rows):
            return np.linalg.norm(inferred_origin(points[rows]) - known_origin)

        by_origin = sorted(tied, key=pivot_error)
        if pivot_error(by_origin[1]) - pivot_error(by_origin[0]) > 1.0:
            tied = by_origin
            resolved = True
    best = tied[0]
    return TrackingResult(points[best], choices[best], axes, [points[rows] for rows in tied[1:]], resolved)


def localize(positions, signals, known_origin=None):
    """Input: 1 mm position grid and three readouts. Output: labeled MRI coordinates."""
    axes = [detect_peaks(positions, channel) for channel in signals.T]
    return associate_markers(axes, known_origin)


# ------------------------------------------------------------ four test cases

@dataclass(frozen=True)
class Case:
    number: int     # Number in the handout; the last two CSV prefixes are reversed.
    title: str
    filename: str
    rotations: tuple


CASES = (
    Case(1, "Ideal home", "Case-1-ideal_home.csv", ()),
    Case(2, "X +30°", "Case-2-rx30.csv", (("x", 30),)),
    Case(3, "X +30°, then Z +15°", "Case-4-rx30_rz15.csv", (("x", 30), ("z", 15))),
    Case(4, "X +30°, then Y +30°", "Case-3-rx30_ry30.csv", (("x", 30), ("y", 30))),
)


def ground_truth(case):
    # Active rotations about successive fixed scanner axes, in the stated order.
    expected = HOME_MARKERS.copy()
    for axis, angle in case.rotations:
        expected = Rotation.from_euler(axis, angle, degrees=True).apply(expected)
    return expected


def plot_scan(case, positions, signals, result, expected, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D

    fig, panels = plt.subplots(3, 1, figsize=(9, 6.6), sharex=True, sharey=True)
    fig.subplots_adjust(left=.09, right=.98, top=.84, bottom=.11, hspace=.2)
    fig.suptitle(f"MRI Marker Localization · Case {case.number} · {case.title}", x=.09, y=.975,
                 ha="left", color=INK, fontsize=14, fontweight="bold")
    for k, (panel, axis) in enumerate(zip(panels, result.axes)):
        panel.plot(positions, signals[:, k], color="#8497a4", lw=.85, label="Readout")
        panel.plot(positions, axis.smoothed, color=INK, lw=1.35, label="Smoothed")
        panel.scatter(expected[:, k], [-.065] * 3, marker="|", s=65, color=ORANGE,
                      label="Predicted coordinate", zorder=3)
        for i, center in enumerate(axis.centers):
            names = [name for name, peak in zip(MARKER_NAMES, result.peak_ids[:, k]) if peak == i]
            if names:
                height = np.interp(center, positions, axis.smoothed)
                panel.scatter(center, height, s=23, color=TEAL, zorder=4)
                # A single label lists all markers contributing to this peak.
                panel.annotate("/".join(names), (center, height), xytext=(0, 7),
                               textcoords="offset points", ha="center", fontsize=8,
                               fontweight="bold", color=TEAL)
        panel.set(ylabel=f"{'XYZ'[k]} signal", ylim=(-.12, 1.2), yticks=[0, .5, 1])
        panel.grid(axis="y", color="#dce3e5", lw=.6)
        panel.spines[["top", "right"]].set_visible(False)
    handles, labels = panels[0].get_legend_handles_labels()
    handles.append(Line2D([], [], marker="o", ls="", ms=5, color=TEAL))
    fig.legend(handles, labels + ["Assigned peak center"], loc="upper left",
               bbox_to_anchor=(.08, .925), ncol=4, frameon=False, fontsize=9)
    panels[-1].set(xlabel="Scanner position (mm)", xlim=(positions[0], positions[-1]))
    fig.savefig(path, dpi=155, facecolor="white")
    plt.close(fig)


def main():
    """Print the validation tables (markdown) and write one figure per case."""
    output_dir = FIGURES / "mri-marker-localization"
    output_dir.mkdir(parents=True, exist_ok=True)
    errors_all = []
    for case in CASES:
        expected = ground_truth(case)
        positions, signals = read_scan(DATA / case.filename)
        result = localize(positions, signals, known_origin=np.zeros(3))
        errors = np.linalg.norm(result.markers - expected, axis=1)
        errors_all.extend(errors)
        pose = "-".join(f"{axis}{angle}" for axis, angle in case.rotations) or "ideal-home"
        plot_scan(case, positions, signals, result, expected, output_dir / f"case-{case.number}-{pose}.png")

        print(f"\nCase {case.number}: {case.title} ({case.filename})\n")
        print("| Marker | Predicted XYZ (mm) | Measured XYZ (mm) | 3D error (mm) |")
        print("|---|---|---|---:|")
        for name, truth, measured, error in zip(MARKER_NAMES, expected, result.markers, errors):
            print(f"| {name} | {xyz(truth)} | {xyz(measured)} | {error:.2f} |")
        for k, axis in enumerate(result.axes):
            for i, center in enumerate(axis.centers):
                labels = [m for m, peak in zip(MARKER_NAMES, result.peak_ids[:, k]) if peak == i]
                if len(labels) > 1:
                    print(f"- {'/'.join(labels)} share the {'XYZ'[k]} peak at {center:.2f} mm.")
        if result.alternatives:
            state = "resolved by the known pivot" if result.resolved_by_origin else "unresolved"
            pivot = np.linalg.norm(inferred_origin(result.markers))
            print(f"- Near-tied labelings ({state}). Chosen fit origin is {pivot:.2f} mm from scanner zero.")
            for alternative in result.alternatives:
                changed = ", ".join(f"{label} {xyz(point)}" for label, point, selected
                                    in zip(MARKER_NAMES, alternative, result.markers)
                                    if not np.array_equal(point, selected))
                other = np.linalg.norm(inferred_origin(alternative))
                print(f"  - alternative: {changed}; origin {other:.2f} mm from scanner zero")

    rms = np.sqrt(np.mean(np.square(errors_all)))
    print(f"\nAll 12 markers: 3D RMS error {rms:.2f} mm, largest error {max(errors_all):.2f} mm.")
    print(f"Figures written to {output_dir}")


if __name__ == "__main__":
    main()
