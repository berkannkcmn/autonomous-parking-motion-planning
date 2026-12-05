"""Which lidar returns a real sensor would actually get (Gazebo's gpu_lidar returns every ray).

Gazebo ray-casts ideally: every beam that hits something returns, whatever the surface. Real
time-of-flight lidars lose returns on dark, glancing and distant surfaces. This model drops
points accordingly; it runs on the organized cloud (rings x azimuths) before any mapping.

Lidar equation for an extended Lambertian target: received power ~ rho * cos(theta) / r^2, so
the maximum detection range scales with sqrt(rho * cos(theta)):

    r_max = r10 * sqrt(rho * cos(theta) / 0.1)

``r10`` = range at which a 10 % reflective target at normal incidence is still detected (a
data-sheet value). A point at range r is kept with probability

    p = (1 - base_drop) / (1 + exp((r - r_max) / (edge * r_max)))

* rho: surface reflectivity from the point's intensity (= the hit visual's <laser_retro>, set
  by world_gen: black paint 0.05 ... white paint 0.7, asphalt 0.1); 0 = not set -> default.
* theta: incidence angle between the beam and the surface normal, estimated from the
  neighbouring points of the organized cloud (cross product of the azimuth and ring
  neighbours); no valid neighbours -> normal incidence (no penalty).
* base_drop: random loss of any single return (1 %).

Effects: ground far away (grazing) stops returning; black cars seen side-on from afar get holes;
nearby objects stay solid.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class ReturnModel:
    r10: float  # [m]
    edge: float = 0.1  # width of the detection edge, fraction of r_max
    base_drop: float = 0.01
    default_reflectivity: float = 0.3  # surfaces without <laser_retro> (concrete-like)
    min_cos: float = 0.02

    def keep_probability(self, rng_m: np.ndarray, rho: np.ndarray, cos_t: np.ndarray) -> np.ndarray:
        eff = np.clip(rho * np.clip(cos_t, self.min_cos, 1.0), 1e-4, None)
        r_max = self.r10 * np.sqrt(eff / 0.1)
        z = np.clip((rng_m - r_max) / (self.edge * r_max), -50.0, 50.0)
        return (1.0 - self.base_drop) / (1.0 + np.exp(z))


def incidence_cos(xyz: np.ndarray) -> np.ndarray:
    """|cos| of the incidence angle per point of an organized cloud (H x W x 3, sensor frame,
    NaN = no return). Normal = cross product of the steps to the neighbours along azimuth
    (columns) and rings (rows); 1.0 (no penalty) where no neighbour returned."""
    h, w, _ = xyz.shape
    cos_t = np.ones((h, w), np.float32)
    if h < 2 or w < 2:
        return cos_t
    da = _shorter_step(xyz, axis=1)  # along azimuth
    dr = _shorter_step(xyz, axis=0)  # across rings
    n = np.cross(da, dr)
    nn = np.linalg.norm(n, axis=2)
    pn = np.linalg.norm(xyz, axis=2)
    with np.errstate(invalid="ignore", divide="ignore"):
        c = np.abs(np.einsum("ijk,ijk->ij", n, xyz)) / np.maximum(nn * pn, 1e-9)
    valid = np.isfinite(c) & (nn > 1e-9)
    cos_t[valid] = c[valid]
    return cos_t


def _shorter_step(xyz: np.ndarray, axis: int) -> np.ndarray:
    """Per point, the shorter of the steps to the previous and to the next neighbour along
    ``axis``. At an object edge one of the two lies on the same surface, so the normal stays
    right without a depth-jump threshold -- which would also reject the legitimately large
    ring-to-ring steps on far ground (r^2 / h * dtheta: ~4.7 m at 20 m for the roof lidar)."""
    nan = np.full_like(np.take(xyz, [0], axis=axis), np.nan)
    d = np.diff(xyz, axis=axis)
    back = np.concatenate([nan, d], axis=axis)  # x[i] - x[i-1]
    fwd = np.concatenate([d, nan], axis=axis)  # x[i+1] - x[i]
    nb, nf = np.linalg.norm(back, axis=2), np.linalg.norm(fwd, axis=2)
    use_back = np.isfinite(nb) & (~np.isfinite(nf) | (nb <= nf))
    return np.where(use_back[..., None], back, fwd)


def keep_mask(xyz: np.ndarray, intensity: np.ndarray, model: ReturnModel, rng: np.random.Generator) -> np.ndarray:
    """Boolean mask (H x W): which returns survive. ``xyz`` organized (H x W x 3, NaN = none)."""
    finite = np.isfinite(xyz).all(axis=2)
    r = np.linalg.norm(np.where(finite[..., None], xyz, 0.0), axis=2)
    rho = np.where(intensity > 1e-3, intensity, model.default_reflectivity)
    p = model.keep_probability(r, rho, incidence_cos(xyz))
    return finite & (rng.random(r.shape) < p)
