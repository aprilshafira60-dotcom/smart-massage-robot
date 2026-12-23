"""Polyline helpers (from massage_arm/trajectory_io.py)."""

import numpy as np


def resample_path(waypoints: np.ndarray, spacing_mm: float) -> np.ndarray:
    """Evenly spaced points along a polyline (keeps both end points)."""
    w = np.asarray(waypoints, float)
    if len(w) < 2:
        return w.copy()
    seg = np.linalg.norm(np.diff(w, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    if s[-1] <= 1e-9:
        return w[:1].copy()
    n = max(2, int(np.ceil(s[-1] / max(spacing_mm, 0.1))) + 1)
    t = np.linspace(0.0, s[-1], n)
    return np.stack([np.interp(t, s, w[:, i]) for i in range(w.shape[1])], axis=1)


def point_at_fraction(waypoints: np.ndarray, frac: float) -> np.ndarray:
    """Point at arc-length fraction frac (0..1) along the polyline."""
    w = np.asarray(waypoints, float)
    if len(w) == 1:
        return w[0].copy()
    seg = np.linalg.norm(np.diff(w, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    t = min(max(frac, 0.0), 1.0) * s[-1]
    return np.array([np.interp(t, s, w[:, i]) for i in range(w.shape[1])])


def path_length(waypoints: np.ndarray) -> float:
    w = np.asarray(waypoints, float)
    return float(np.linalg.norm(np.diff(w, axis=0), axis=1).sum()) if len(w) > 1 else 0.0
