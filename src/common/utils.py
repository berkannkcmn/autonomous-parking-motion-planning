"""Small helpers shared across modules."""

from __future__ import annotations

import math
import random
from pathlib import Path as FsPath

import numpy as np

REPO_ROOT: FsPath = FsPath(__file__).resolve().parents[2]
SCENARIO_DIR: FsPath = REPO_ROOT / "simulation" / "scenarios"
RESULTS_DIR: FsPath = REPO_ROOT / "results"


def set_seed(seed: int) -> np.random.Generator:
    """Seed Python's and NumPy's global RNGs and return a fresh NumPy Generator."""
    random.seed(seed)
    np.random.seed(seed)
    return np.random.default_rng(seed)


def wrap_angle(angle: float) -> float:
    """Wrap an angle to [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi
