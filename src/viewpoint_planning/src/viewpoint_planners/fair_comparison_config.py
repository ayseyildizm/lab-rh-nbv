"""
Every parameter must be identical between the RH-NBV planner and the baselines.
"""
import os
import numpy as np


# Single source of truth for target-object placement in Gazebo.
# get_mesh_coordinates() (viewpoint_planning.py) uses these as the mesh
# scale/translation, and move_group_gz_ur5e.launch.py uses them to write
# the matching <pose>/<scale> into the patched SDF world it spawns.
# Keep these two consumers in sync by editing ONLY this dict.
TARGET_GEOMETRY = {
    "bunny":  {"pose": (0.5, -0.30, 0.85), "scale": (1.2, 1.2, 1.2)},
    "mug":    {"pose": (0.5, -0.30, 0.85), "scale": (1.0, 1.0, 1.0)},
    "tomato": {"pose": (0.5, -0.50, 0.90), "scale": (0.4, 0.4, 0.4)},
}


# Target node (centre of the ROI on the object surface).
# Camera starts at Y=+0.20 (target_y + 0.60 m standoff) and looks toward -Y.
def get_target_position() -> np.ndarray:
    tp_env = os.environ.get("TARGET_POS")
    if tp_env:
        return np.array([float(v) for v in tp_env.split(",")])
    target = os.environ.get("TARGET", "bunny").lower()
    if target == "tomato":
        tt = os.environ.get("TOMATO_TARGET", "blossom").lower()
        if tt == "fruit":
            return np.array([0.50, -0.50, 1.16])   # Fruit1-4 centroid
        elif tt == "all":
            return np.array([0.50, -0.50, 1.20])   # full plant centroid
        else:                                        
            return np.array([0.50, -0.50, 1.30])   # Blossom1-3 centroid

    return np.array([0.50, -0.30, 0.92])



# VoxelGrid reconstruction volume
GRID_SIZE  = np.array([0.3, 0.6, 0.3])
VOXEL_SIZE = np.array([0.003])
ROI_HALF        = float(os.environ.get("ROI_HALF", 0.095))  # ±31 voxels @ 3mm = 93mm z_max
F1_THRESH_SCALE = 4.0  # x voxel_size


# ---------------------------------------------------------------------------
# Axis-aligned camera workspace: start_pose +/- this half-width.
# This is Burusa's GradientNBV box; RH mirrors it exactly in rh_planner.py.
# ---------------------------------------------------------------------------
# UR5e + D455. Bunny at y=-0.30, standoff 0.60 m → start_y=+0.30. With ±0.10
def _cam_halfwidths() -> np.ndarray:
    env = os.environ.get("CAM_HW")
    if env:
        return np.array([float(v) for v in env.split(",")], dtype=np.float32)
    return np.array([0.35, 0.10, 0.22], dtype=np.float32)


CAMERA_BOUNDS_HALFWIDTHS = _cam_halfwidths()
CAM_WRAP_Y = float(os.environ.get("CAM_WRAP_Y", 0.60))

# Minimum camera-to-TARGET standoff.
# The Gazebo D455 depth AND color cameras have a 0.40 m near clip (ur5e_l515.urdf.xacro)
MIN_STANDOFF = float(os.environ.get("CAM_MIN_STANDOFF", 0.45))


def push_out_of_standoff(position: np.ndarray, target: np.ndarray) -> np.ndarray:
    """If position is closer than MIN_STANDOFF to target, push it radially out
    to MIN_STANDOFF. Returns a copy; positions already outside are unchanged."""
    p = np.array(position, dtype=float, copy=True)
    t = np.asarray(target, dtype=float)[:3]
    vec = p[:3] - t
    dist = float(np.linalg.norm(vec))
    if dist >= MIN_STANDOFF:
        return p
    if dist < 1e-6:
        vec = np.array([0.0, 1.0, 0.0])
        dist = 1.0
    p[:3] = t + vec / dist * MIN_STANDOFF
    return p


def camera_bounds_for_start(start_pose: np.ndarray) -> np.ndarray:
    s = np.asarray(start_pose, dtype=np.float32)[:3]
    lo = s - CAMERA_BOUNDS_HALFWIDTHS
    hi = s + CAMERA_BOUNDS_HALFWIDTHS
    lo[1] -= CAM_WRAP_Y
    return np.array([lo, hi], dtype=np.float32)


PANELS_MANIFEST = os.path.normpath(os.path.join(
    os.path.dirname(os.path.abspath(__file__)),
    "..", "..", "..", "simulation_environment", "panels_occluders.json"))


def load_panel_occluders():
    """Occluder AABBs for the active OCC=panels* scenario."""
    import json
    candidates = []
    occ = os.environ.get("OCC", "").lower()
    suffix = occ[len("panels"):] if occ.startswith("panels") else ""
    if suffix:
        root, ext = os.path.splitext(PANELS_MANIFEST)
        candidates.append(f"{root}_stage{suffix}{ext}")
    candidates.append(PANELS_MANIFEST)
    path = next((p for p in candidates if os.path.exists(p)), None)
    if path is None:
        print(f"[panels] WARNING: no manifest found (looked for {candidates}) ")
        return None
    with open(path) as f:
        data = json.load(f)
    out = [(np.array(p["center"], dtype=float), np.array(p["half"], dtype=float))
           for p in data.get("panels", [])]
    print(f"[panels] loaded {len(out)} occluder AABB(s) "
          f"(scenario: {data.get('scenario', '?')}) from {os.path.basename(path)}")
    return out or None


def reach_bounds_for_start(start_pose: np.ndarray) -> np.ndarray:
    return camera_bounds_for_start(start_pose)



# Per-trial start-pose perturbation 
# Trial 0 is deterministic (seed None); trial t>0 uses BASE_SEED + t.
START_JITTER = 0.03
BASE_SEED    = int(os.environ.get("BASE_SEED", 42))


def seed_for_trial(trial_idx: int):
    """Deterministic trial 0; reproducible jitter seed for later trials."""
    return None if trial_idx == 0 else (BASE_SEED + trial_idx)


def jitter_start_pose(start_pose: np.ndarray, trial_idx: int) -> np.ndarray:
    pose = np.array(start_pose, dtype=float).copy()
    seed = seed_for_trial(trial_idx)
    if seed is not None:
        rng = np.random.default_rng(seed)
        pose[:3] = pose[:3] + rng.uniform(-START_JITTER, START_JITTER, size=3)
    return pose
