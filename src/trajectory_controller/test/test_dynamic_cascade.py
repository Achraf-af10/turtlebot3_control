"""Mathematical identities and bounded composition of the pure cascade."""

import math
import random

import pytest
from trajectory_controller.acceleration_interface import Adapter, LINEAR, ANGULAR
from trajectory_controller.control import Gains
from trajectory_controller.dynamic_control import (
    Cascade,
    DynamicGains,
    VelocityFilter,
    dynamic_acceleration,
    kinematic_target,
    clipped_target,
    nominal_wheel_torques,
)
from trajectory_controller.finite_trajectory import FiniteTrajectory
from trajectory_controller.tracking_error import wrap_angle


@pytest.mark.parametrize("kind", ["circle", "eight"])
def test_finite_trajectory_all_derivatives(kind):
    """Check analytic accelerations, geometry, wrap handling and both ramps."""
    path = FiniteTrajectory(kind, (1.2, -0.8, 2.7))
    assert path.reference(0) == pytest.approx((1.2, -0.8, 2.7, 0, 0, 0, 0))
    assert path.reference(path.duration + 1) == pytest.approx(path.reference(0), abs=1e-12)
    h = 1e-5
    times = [0.1, 1.0, 2.99, 3.01, path.duration - 2.0, path.duration - 0.01]
    times += [path.duration * k / 71 for k in range(1, 71)]
    for t in times:
        _, _, theta, v, w, a, alpha = path.reference(t)
        before, after = path.reference(t - h), path.reference(t + h)
        assert (after[0] - before[0]) / (2 * h) == pytest.approx(v * math.cos(theta), abs=1e-8)
        assert (after[1] - before[1]) / (2 * h) == pytest.approx(v * math.sin(theta), abs=1e-8)
        assert wrap_angle(after[2] - before[2]) / (2 * h) == pytest.approx(w, abs=1e-8)
        assert (after[3] - before[3]) / (2 * h) == pytest.approx(a, abs=1e-8)
        assert (after[4] - before[4]) / (2 * h) == pytest.approx(alpha, abs=1e-8)
        assert 0 <= v <= 0.05 + 1e-12


def test_kinematic_derivative_includes_real_velocity_and_reference_acceleration():
    """Differentiate the kinematic law along the actual body error dynamics."""
    gains, h = Gains(), 1e-6
    rng = random.Random(773)
    for _ in range(100):
        e = [rng.uniform(-0.3, 0.3) for _ in range(3)]
        v, w = rng.uniform(0, 0.1), rng.uniform(-0.3, 0.3)
        vr, wr, ar, alphar = 0.05, -0.13, 0.012, -0.021
        reference = (0, 0, 0, vr, wr, ar, alphar)
        _, derivative = kinematic_target(e, reference, (v, w), gains)
        de = (-v + w * e[1] + vr * math.cos(e[2]), -w * e[0] + vr * math.sin(e[2]), wr - w)
        out = []
        for sign in (-1, 1):
            shifted = [x + sign * h * y for x, y in zip(e, de)]
            r = (0, 0, 0, vr + sign * h * ar, wr + sign * h * alphar, ar, alphar)
            out.append(kinematic_target(shifted, r, (v, w), gains)[0])
        assert derivative == pytest.approx(
            tuple((b - a) / (2 * h) for a, b in zip(*out)), abs=1e-8
        )


def test_dynamic_sign_and_lyapunov_identity_without_perturbation():
    """Nominal robust feedback dissipates velocity-error energy in both signs."""
    gains = DynamicGains()
    for measured in ((0.09, -0.2), (-0.03, 0.4), (0.05, 0.1)):
        target, derivative = (0.05, 0.1), (0.01, -0.02)
        a, e, damping, robust = dynamic_acceleration(target, derivative, measured, gains)
        ldot = sum(x * (u - d) for x, u, d in zip(e, a, derivative))
        assert ldot == pytest.approx(sum(x * (d + r) for x, d, r in zip(e, damping, robust)))
        assert ldot <= 1e-14
        if e == (0, 0):
            assert a == pytest.approx(derivative)


def test_optional_nominal_torque_map_round_trip():
    """Right/left ordering and full separation give the intended acceleration."""
    acceleration = (0.07, -0.2)
    mass, inertia, radius, separation = 1.7, 0.04, 0.033, 0.16
    right, left = nominal_wheel_torques(acceleration, mass, inertia, radius, separation)
    assert (right + left) / (radius * mass) == pytest.approx(acceleration[0])
    assert separation * (right - left) / (2 * radius * inertia) == pytest.approx(acceleration[1])
    with pytest.raises(ValueError):
        nominal_wheel_torques(acceleration, mass, 0, radius, separation)


def test_clipped_target_derivative_and_filter_stamps():
    """Saturated target slopes cannot feed an inconsistent derivative forward."""
    target, rate, limited = clipped_target((0.2, -0.7), (0.1, -0.4))
    assert target == (0.09, -0.45)
    assert rate == (0, 0) and all(limited)
    f = VelocityFilter(0.1)
    assert f.update(0, 1) == 0
    assert f.update(1, 1.1) == pytest.approx(1 - math.exp(-1))
    with pytest.raises(ValueError):
        f.update(2, 1.1)


def test_cascade_reset_and_identified_domain():
    """The composed controller stays within adapter and existing guard bounds."""
    c, p = Cascade(), FiniteTrajectory()
    for k in range(1, 1000):
        ref = p.reference(k * 0.05)
        pose = (ref[0] - 0.05, ref[1] + 0.03, ref[2] - 0.1)
        command, data = c.step(pose, (0.04, 0.1), ref, 0.05)
        assert abs(command[0]) <= 0.1 and abs(command[1]) <= 0.8
        assert (
            max(abs(command[0] - 0.08 * command[1]), abs(command[0] + 0.08 * command[1])) <= 0.15
        )
        assert 0 <= data["reference"][0] <= 0.09 and abs(data["reference"][1]) <= 0.45
    c.reset()
    assert c.interface.command == [0, 0] and c.interface.reference == [0, 0]


def test_imported_interface_preserves_baseline_rounding_and_model_parameters():
    """Prevent a 0.03 -> 0.02 driver step caused only by integration roundoff."""
    a = Adapter("baseline")
    for _ in range(12):
        a.step([0.05, 0], 0.05)
    for _ in range(10):
        out = a.step([0, 0], 0.05)
        assert math.trunc(100 * out["command"][0]) == 3
    assert LINEAR.gain == pytest.approx(0.9778083451)
    assert ANGULAR.time_constant == pytest.approx(0.05108)


def test_odom_wrap_repair_requires_signature_and_independent_agreement():
    """Repair the recorded anomaly, never a generic overspeed or stale IMU."""
    from trajectory_controller.dynamic_control import checked_odom_rate

    old = (0.0, -2.315237645302908, 0.191)
    current = (0.05017709732055664, -2.3088555932044983, -125.09291095527338)
    rate, repaired = checked_odom_rate(old, current, (current[0], 0.144731), 0.7)
    assert repaired and rate == pytest.approx(0.12719054)
    for imu in (None, (-1, 0.145), (current[0], 0.9), (current[0], -0.5)):
        assert checked_odom_rate(old, current, imu, 0.7) == (current[2], False)
    for raw in (0.2, 1.0, 100.0):
        assert checked_odom_rate(old, (current[0], current[1], raw), (current[0], 0.145), 0.7) == (
            raw,
            False,
        )
    # Genuine fast yaw changes must still stop even with a wrap signature.
    fast = (0.05, old[1] + 0.1, 2.0 - 2 * math.pi / 0.05)
    assert checked_odom_rate(old, fast, (0.05, 2.0), 0.7) == (fast[2], False)
    mirrored = (current[0], -current[1], -current[2])
    assert checked_odom_rate((0, -old[1], 0), mirrored, (current[0], -0.145), 0.7)[1]
