"""Disturbance timing, reproducibility, control isolation and guard envelope."""

import math
import random
import pytest
from trajectory_controller.perturbation import inject


def test_off_is_exact_and_window_has_no_disturbance_at_start_or_end():
    """Baseline and settling must remain identical to the existing interface."""
    cmd = (0.050123456789123, -0.123456789123456)
    for t in (0, 2, 5, 6, 20, 53, 56):
        assert inject(cmd, t, 53, "none")[0] == cmd
    for mode in ("linear", "angular", "both"):
        for t in (0, 4.9, 5, 53, 56):
            out, data = inject(cmd, t, 53, mode)
            assert out == cmd and data["disturbance_applied"] == [0, 0]


def test_modes_and_reproducibility():
    """Only selected axes are perturbed with the same phase on each run."""
    cmd = (0.05, 0.125)
    out, d = inject(cmd, 10, 53, "both")
    assert d["disturbance_requested"] == pytest.approx(
        [0.003 * math.sin(2 * math.pi * 5 / 8), 0.02 * math.sin(2 * math.pi * 5 / 11)]
    )
    assert inject(cmd, 10, 53, "both") == (out, d)
    assert inject(cmd, 10, 53, "linear")[0][1] == cmd[1]
    assert inject(cmd, 10, 53, "angular")[0][0] == cmd[0]


def test_only_disturbance_is_limited_and_bounds_hold():
    """No extra publisher or silent repair of a bad nominal command is needed."""
    rng = random.Random(18)
    for _ in range(3000):
        v, w = rng.uniform(0, 0.1), rng.uniform(-0.6, 0.6)
        out, d = inject((v, w), rng.uniform(0, 113), 110, "both")
        assert 0 <= out[0] <= 0.1 + 1e-12
        assert abs(out[1]) <= 0.8 + 1e-12
        assert max(abs(out[0] - 0.08 * out[1]), abs(out[0] + 0.08 * out[1])) <= 0.15 + 1e-12
        assert abs(d["disturbance_applied"][0]) <= 0.003 + 1e-12
        assert abs(d["disturbance_applied"][1]) <= 0.02 + 1e-12
    out, d = inject((0.1, 0), 7, 53, "linear")
    assert out == (0.1, 0) and d["disturbance_limited"]
    with pytest.raises(ValueError):
        inject((0.2, 0), 10, 53, "both")
    with pytest.raises(ValueError):
        inject((0.05, 0), 10, 53, "typo")


def test_perturbed_full_cascade_model():
    """Numerical regression with delayed quantized actuators, not hardware validation."""
    from trajectory_controller.offline_cascade_check import evaluate

    result = evaluate("eight", noise=True, gain_scale=0.8, lag_scale=1.2, disturbance="both")
    assert result["position_peak"] < 0.10
    assert result["heading_peak"] < 0.20
