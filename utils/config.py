from pathlib import Path

import numpy as np

# ============================================================
# ROBOT GEOMETRY
# ============================================================

# Given marker positions in mm
MARKER_POSITIONS_ROBOT_MM = np.array([
    [0.0, -60.0, -100.0],   # M1
    [0.0,   0.0, -100.0],   # M2
    [0.0, -10.0,  -20.0]    # M3
])

MARKER_NAMES = ("M1", "M2", "M3")
CAPLET_DIAMETER_MM = 5.0

ROBOT_DIAMETER_MM = 30.0
ROBOT_RADIUS_MM = ROBOT_DIAMETER_MM / 2
NEEDLE_ANGLE_DEG = 45.0
RECTAL_WALL_THICKNESS_MM = 10.0
MAX_PROSTATE_RADIUS_MM = 30.0
# Assuming the prostate is directly adjacent to the rectal wall
PROSTATE_CENTRE_DISTANCE_MM = (
    ROBOT_RADIUS_MM + RECTAL_WALL_THICKNESS_MM + MAX_PROSTATE_RADIUS_MM
)

# ============================================================
# TARGETING GEOMETRY
# ============================================================

ABLATION_DIAMETER_MM = 12.0
LESION_DIAMETER_MM = 6.0

# ============================================================
# TARGETING ERROR SIMULATION
# ============================================================

RANDOM_SEED = 42

NUM_WORKSPACE_TRIALS = 2000
NUM_TRIALS = 10000

CONFIDENCE_LEVEL = 0.95

WORKSPACE_GRID_SPACING_MM = 2.0
INITIAL_SIGMA_MM = 0.1
SIGMA_STEP_MM = 0.01

PROSTATE_CENTRE_Z_MM = 0.0

# ============================================================
# SHARED REPOSITORY PATHS
# ============================================================
ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "data"
FIGURES = ROOT / "figures"