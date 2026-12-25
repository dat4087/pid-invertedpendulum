"""Regression tests for powered balance spectral analysis."""

import numpy as np
import pytest
from pidpendulum.powered_balance_analysis import dominant_spectrum


def test_dominant_spectrum_recovers_sinusoid_despite_linear_drift():
    """Detrending must separate the balance oscillation from slow arm drift."""
    time_s = np.arange(0.0, 10.0, 0.005)
    values = 0.03 * np.sin(2.0 * np.pi * 4.4 * time_s) + 0.02 * time_s

    result = dominant_spectrum(time_s, values)

    assert result.dominant_frequency_hz == pytest.approx(4.4, abs=0.02)
    assert result.dominant_amplitude == pytest.approx(0.03, rel=0.02)
    assert result.rms == pytest.approx(0.03 / np.sqrt(2.0), rel=0.02)
