"""Ground / obstacle classification of an organized lidar scan by height ABOVE THE LOCAL GROUND.

A fixed height threshold (the first mapper: everything below 0.25 m is ground) cannot see a
curb, a parking stop or a low block: their points are all below the threshold. Real systems
segment the ground along each scan column instead (ray ground filter, e.g. Himmelsbach et al.
2010, "Fast segmentation of 3D point clouds for ground vehicles"):

    walk outwards along one azimuth column, ring by ring (lowest beam first); a point is ground
    if it lies at most  tol + tan(max_slope) * (horizontal step since the last ground point)
    above that last ground point -- a smooth surface. A height step (curb face, block, car)
    breaks the chain: those points are obstacles, the ground reference stays where it was.

``tol`` (8 cm) is ~3 sigma of the height difference of two points with 2 cm range noise;
``max_slope`` (3 deg ~ 5 %) covers parking-lot ramps. It is applied over the horizontal gap to
the last ground point, which near grazing beams is metres long (a 5 deg allowance over a 1.7 m
gap = 15 cm would swallow a 20 cm curb); far curbs are caught once the car is closer and the
rings are denser. To stay safe where the chain starts badly
(an obstacle in the lowest ring), points higher than ``abs_max`` above the vehicle's ground
(plus a ramp at ``max_slope`` from the vehicle) are never ground. Points below ``min_step`` above their local ground stay ground.

Returns per point: is_ground and height above the local ground.
"""

from __future__ import annotations

import math

import numpy as np


def segment_ground(wx: np.ndarray, wy: np.ndarray, wz: np.ndarray, valid: np.ndarray,
                   sensor_xy: tuple[float, float], ground_z0: float, elevation: np.ndarray,
                   tol: float = 0.08, max_slope_deg: float = 3.0, abs_max: float = 0.25
                   ) -> tuple[np.ndarray, np.ndarray]:
    """``wx, wy, wz, valid``: H x W (rings x azimuths) in the world frame; ``elevation``: per
    ring, the beam elevation (any unit, only its order is used). ``ground_z0``: ground height
    under the vehicle. Returns (is_ground H x W bool, height above local ground H x W)."""
    h, w = wz.shape
    d = np.hypot(wx - sensor_xy[0], wy - sensor_xy[1])
    slope = math.tan(math.radians(max_slope_deg))
    d_g = np.zeros(w)  # horizontal distance of the last ground point per column
    z_g = np.full(w, ground_z0)  # its height
    is_ground = np.zeros((h, w), bool)
    rel = np.full((h, w), np.nan)
    for r in np.argsort(elevation):  # lowest beam first: nearest ground first
        ok = valid[r]
        if not ok.any():
            continue
        dz = wz[r] - z_g
        allowed = tol + slope * np.maximum(d[r] - d_g, 0.0)
        # absolute bound: above the vehicle's ground by more than abs_max (+ a ramp at max_slope)
        g = ok & (dz <= allowed) & (wz[r] - ground_z0 < abs_max + slope * d[r])
        rel[r] = np.where(ok, dz, np.nan)
        is_ground[r] = g
        d_g = np.where(g, d[r], d_g)
        z_g = np.where(g, wz[r], z_g)
    return is_ground, rel
