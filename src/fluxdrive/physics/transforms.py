"""Coordinate frame transformations: Clarke, Inverse Clarke, Park, and Inverse Park."""

from __future__ import annotations

import numpy as np


def clarke_transform(ia: float, ib: float, ic: float) -> tuple[float, float, float]:
    """Equal-amplitude Clarke transformation from three-phase (abc) to stationary orthogonal frame (alpha, beta, zero)."""
    i_alpha = float((2.0 / 3.0) * (ia - 0.5 * ib - 0.5 * ic))
    i_beta = float((2.0 / 3.0) * (np.sqrt(3.0) / 2.0 * (ib - ic)))
    i_zero = float((1.0 / 3.0) * (ia + ib + ic))
    return i_alpha, i_beta, i_zero


def inv_clarke_transform(i_alpha: float, i_beta: float, i_zero: float = 0.0) -> tuple[float, float, float]:
    """Inverse Clarke transformation from stationary orthogonal frame (alpha, beta) to three-phase (abc)."""
    ia = float(i_alpha + i_zero)
    ib = float(-0.5 * i_alpha + (np.sqrt(3.0) / 2.0) * i_beta + i_zero)
    ic = float(-0.5 * i_alpha - (np.sqrt(3.0) / 2.0) * i_beta + i_zero)
    return ia, ib, ic


def park_transform(i_alpha: float, i_beta: float, theta_e: float) -> tuple[float, float]:
    """Park transformation from stationary orthogonal frame (alpha, beta) to synchronous rotating rotor frame (d, q)."""
    cos_t = np.cos(theta_e)
    sin_t = np.sin(theta_e)
    i_d = float(cos_t * i_alpha + sin_t * i_beta)
    i_q = float(-sin_t * i_alpha + cos_t * i_beta)
    return i_d, i_q


def inv_park_transform(i_d: float, i_q: float, theta_e: float) -> tuple[float, float]:
    """Inverse Park transformation from synchronous rotating rotor frame (d, q) to stationary orthogonal frame (alpha, beta)."""
    cos_t = np.cos(theta_e)
    sin_t = np.sin(theta_e)
    i_alpha = float(cos_t * i_d - sin_t * i_q)
    i_beta = float(sin_t * i_d + cos_t * i_q)
    return i_alpha, i_beta
