"""Ensure reports distinguish a completed run from a validated physical result."""

import csv
import io
import json
import zipfile

import pytest

from trajectory_controller.cascade_report import summarize
from trajectory_controller.offline_cascade_check import evaluate


@pytest.mark.parametrize("state,complete", [("DONE", True), ("FAULT", False)])
def test_report_weighting_and_scope(tmp_path, state, complete):
    """Weight RMS by elapsed time and avoid interpreting completion as validation."""
    data = io.StringIO()
    writer = csv.writer(data)
    writer.writerow(["event", "data"])
    for dt, error in [(0.05, 0.1), (0.15, 0.2)]:
        writer.writerow(
            [
                "tick",
                json.dumps(
                    dict(
                        state="RUNNING",
                        errors=[error, 0, 0.3],
                        control_dt_s=dt,
                        velocity_error=[0.01, 0.02],
                        limited=[False, False],
                        kinematic_limited=[False, False],
                        path_reference=[0, 0, 0, 0, 0, 0, 0],
                    )
                ),
            ]
        )
    archive = tmp_path / "result.zip"
    with zipfile.ZipFile(archive, "w") as z:
        z.writestr("events.csv", data.getvalue())
        z.writestr(
            "manifest.json",
            json.dumps(
                dict(
                    version="paper_cascade_v1",
                    final_state=state,
                    final_reason="test",
                    config={"trajectory": "circle"},
                )
            ),
        )
    report = summarize(archive)
    assert report["position_rmse_odom_m"] == pytest.approx((0.0325) ** 0.5)
    assert report["trial_complete"] is complete
    assert report["world_accuracy_verified"] is False
    assert report["torque_verified"] is False


@pytest.mark.parametrize("kind", ["circle", "eight"])
def test_sampled_delayed_cascade_recovers_reference(kind):
    """Detect sign/integration regressions with noise, quantization and mismatch.

    This is only a numerical regression bound for this model and seed.
    It is not a hardware acceptance threshold or a stability proof.
    """
    result = evaluate(kind, noise=True, gain_scale=0.8, lag_scale=1.2)
    assert result["synthetic"]
    assert result["position_peak"] < 0.05
    assert result["heading_peak"] < 0.1
    assert result["final_position"] < 0.025


def test_comparison_requires_matching_completed_baseline(tmp_path):
    """Reject mismatched gains, incomplete trials and a perturbed baseline."""
    from trajectory_controller.cascade_report import compare_runs

    def write(name, mode, state="DONE", gain=1):
        path = tmp_path / name
        data = io.StringIO()
        writer = csv.writer(data)
        writer.writerow(["event", "data"])
        writer.writerow(
            [
                "tick",
                json.dumps(
                    dict(
                        state="RUNNING",
                        errors=[0.01, 0, 0.02],
                        control_dt_s=0.05,
                        velocity_error=[0.001, 0.002],
                        limited=[False, False],
                        kinematic_limited=[False, False],
                        path_reference=[0, 0, 0, 0, 0, 0, 0],
                    )
                ),
            ]
        )
        with zipfile.ZipFile(path, "w") as z:
            z.writestr("events.csv", data.getvalue())
            z.writestr(
                "manifest.json",
                json.dumps(
                    dict(
                        version="paper_cascade_v1",
                        final_state=state,
                        final_reason="test",
                        config=dict(trajectory="eight", disturbance=mode, k1=gain),
                        models={},
                    )
                ),
            )
        return path

    base = write("base.zip", "none")
    perturbed = write("perturbed.zip", "both")
    assert compare_runs(perturbed, base)["position_rmse_odom_m"]["ratio"] == 1
    for other in (write("bad.zip", "none", "FAULT"), write("gain.zip", "none", gain=2), perturbed):
        with pytest.raises(ValueError):
            compare_runs(perturbed, other)
