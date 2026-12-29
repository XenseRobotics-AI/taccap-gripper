import numpy as np
import pytest
from xense.taccap.imu_noise import AllanPoint, fit_noise, overlapping_allan


def test_allan_counts_units_and_direct_average():
    x = np.random.default_rng(42).normal(size=120)
    y = overlapping_allan(x + 9.8, 100, [0.01, 0.02, 0.021, 0.14, 0.6])
    assert [p.cluster_size for p in y] == [1, 2, 14, 60]
    for p in y:
        m = p.cluster_size
        means = np.convolve(x, np.ones(m) / m, "valid")
        assert p.pairs == len(means) - m
        assert p.variance == pytest.approx(np.mean((means[m:] - means[:-m]) ** 2) / 2)
    assert overlapping_allan([2, 2], 10, [0.1])[0].deviation == 0


@pytest.mark.parametrize("tau", [[], [0], [0.001], [0.3], [np.inf], [np.nan]])
def test_invalid_allan_input(tau):
    with pytest.raises(ValueError):
        overlapping_allan([1, 2, 3, 4], 10, tau)


def test_only_identifiable_bands_return_coefficients():
    for kind in ("white", "walk"):
        points = [
            AllanPoint(t, t, 900, 40, 4 / t if kind == "white" else 4 * t / 3)
            for t in (1, 2, 3, 4, 5)
        ]
        assert fit_noise(points, kind=kind).coefficient == pytest.approx(2)
        assert (
            fit_noise(points, kind="white" if kind == "walk" else "walk").coefficient
            is None
        )
        with pytest.raises(ValueError):
            fit_noise(points[:4], kind=kind)
    with pytest.raises(ValueError):
        overlapping_allan([1, np.nan, 3], 10, [0.1])


def test_block_boundary_constant_offset_and_white_noise():
    x = np.random.default_rng(4).normal(0, 0.005, 140000)
    points = overlapping_allan(x, 1000, [0.001, 0.002, 0.004, 0.008, 0.016, 0.032])
    for point in points:
        assert point.deviation == pytest.approx(
            0.005 / np.sqrt(point.cluster_size), rel=0.04
        )
    fit = fit_noise(points, kind="white")
    assert fit.coefficient == pytest.approx(0.005 / np.sqrt(1000), rel=0.025)
    with pytest.raises(ValueError):
        fit_noise(points[::-1], kind="white")
