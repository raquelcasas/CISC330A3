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

ROBOT_DIAMETER_MM = 30.0
NEEDLE_ANGLE_DEG = 45.0
RECTAL_WALL_THICKNESS_MM = 10.0
MAX_PROSTATE_RADIUS_MM = 30.0

# ============================================================
# TARGETING GEOMETRY
# ============================================================

ABLATION_DIAMETER_MM = 12.0
LESION_DIAMETER_MM = 6.0

# ============================================================
# TARGETING GEOMETRY
# ============================================================

RANDOM_SEED = 42
NUM_TRIALS = 10000
CONFIDENCE_LEVEL = 0.95