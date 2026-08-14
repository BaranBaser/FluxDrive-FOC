"""Unit and invariant tests for Clarke and Park coordinate transformations."""

from __future__ import annotations

import numpy as np
from fluxdrive.physics.transforms import (
    clarke_transform,
    inv_clarke_transform,
    inv_park_transform,
    park_transform,
)


def test_clarke_power_conservation_invariant() -> None:
    """Invariant: For balanced currents, i_alpha^2 + i_beta^2 == (2/3)*(ia^2 + ib^2 + ic^2)."""
    angles = np.linspace(0.0, 2.0 * np.pi, 50)
    I_peak = 10.0

    for theta in angles:
        ia = I_peak * np.cos(theta)
        ib = I_peak * np.cos(theta - 2.0 * np.pi / 3.0)
        ic = I_peak * np.cos(theta + 2.0 * np.pi / 3.0)

        ialpha, ibeta, izero = clarke_transform(ia, ib, ic)

        assert np.isclose(izero, 0.0, atol=1e-6)
        p_abc = (2.0 / 3.0) * (ia**2 + ib**2 + ic**2)
        p_alphabeta = ialpha**2 + ibeta**2
        assert np.isclose(p_alphabeta, p_abc, atol=1e-5)


def test_clarke_inverse_roundtrip() -> None:
    """Invariant: inv_clarke(clarke(ia, ib, ic)) == (ia, ib, ic)."""
    ia, ib, ic = 12.5, -7.2, -5.3
    ialpha, ibeta, izero = clarke_transform(ia, ib, ic)
    ia_rec, ib_rec, ic_rec = inv_clarke_transform(ialpha, ibeta, izero)

    assert np.isclose(ia, ia_rec, atol=1e-7)
    assert np.isclose(ib, ib_rec, atol=1e-7)
    assert np.isclose(ic, ic_rec, atol=1e-7)


def test_park_inverse_roundtrip() -> None:
    """Invariant: inv_park(park(ialpha, ibeta, theta), theta) == (ialpha, ibeta)."""
    for theta in [0.0, 0.5, np.pi / 4.0, np.pi / 2.0, 3.14, 5.8]:
        ialpha, ibeta = 8.4, -3.9
        id_val, iq_val = park_transform(ialpha, ibeta, theta)
        ialpha_rec, ibeta_rec = inv_park_transform(id_val, iq_val, theta)

        assert np.isclose(ialpha, ialpha_rec, atol=1e-7)
        assert np.isclose(ibeta, ibeta_rec, atol=1e-7)


def test_park_norm_preservation() -> None:
    """Invariant: Vector magnitude is preserved under Park rotation (id^2 + iq^2 == ialpha^2 + ibeta^2)."""
    ialpha, ibeta = 15.0, 20.0
    for theta in np.linspace(0, 2 * np.pi, 20):
        id_val, iq_val = park_transform(ialpha, ibeta, theta)
        mag_dq = id_val**2 + iq_val**2
        mag_ab = ialpha**2 + ibeta**2
        assert np.isclose(mag_dq, mag_ab, atol=1e-6)
