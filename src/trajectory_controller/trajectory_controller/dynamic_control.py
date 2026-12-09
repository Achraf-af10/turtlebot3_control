"""Zidani et al. section 7.3, coherent error signs and explicit regularization.

The dynamic law is evaluated in acceleration coordinates f=E_nom*tau_nom.
No physical torque is inferred or commanded. The measured actuator model and
its integrated-reference interface remain an additional, imperfect inner layer.
"""

from dataclasses import dataclass
import math

from trajectory_controller.acceleration_interface import Adapter, LINEAR, ANGULAR, clamp
from trajectory_controller.control import Gains, nominal_command
from trajectory_controller.tracking_error import compute_tracking_error
from trajectory_controller.trajectory import require_finite


@dataclass(frozen=True)
class DynamicGains:
    """Positive magnitudes: a=nu_c_dot-lambda*e-rho*sat(e/phi), e=nu-nu_c."""

    lambda_v: float = 1.0
    lambda_w: float = 1.5
    rho_v: float = 0.006
    rho_w: float = 0.025
    phi_v: float = 0.015
    phi_w: float = 0.06

    def __post_init__(self):
        """Reject nonfinite or nonpositive tuning values."""
        require_finite(*vars(self).values())
        if min(vars(self).values()) <= 0:
            raise ValueError("Les gains dynamiques doivent etre positifs.")


def kinematic_target(errors, reference, measured, gains):
    """Return nominal nu_c and its analytic time derivative.

    reference=(x,y,theta,v,w,a,alpha); measured=(v,w). Derivatives use the
    exact nominal body-error identities, not finite differences of cmd_vel.
    """
    e1, e2, e3 = errors
    v, w = measured
    _, _, _, vr, wr, ar, alphar = reference
    require_finite(*errors, *reference, *measured)
    de1 = -v + w * e2 + vr * math.cos(e3)
    de2 = -w * e1 + vr * math.sin(e3)
    de3 = wr - w
    target = nominal_command(errors, vr, wr, gains)
    derivative = (
        ar * math.cos(e3) - vr * math.sin(e3) * de3 + gains.k1 * de1,
        alphar + gains.k2 * (ar * e2 + vr * de2) + gains.k3 * math.cos(e3) * de3,
    )
    return target, derivative


def clipped_target(target, derivative):
    """Project into the identified reference domain, with one-sided derivatives."""
    result, rate, limited = [], [], []
    for value, slope, model in zip(target, derivative, (LINEAR, ANGULAR)):
        lo, hi = model.reference_min, model.reference_max
        clipped = clamp(value, lo, hi)
        inactive = (
            value < lo or value > hi or (value <= lo and slope < 0) or (value >= hi and slope > 0)
        )
        result.append(clipped)
        rate.append(0.0 if inactive else slope)
        limited.append(clipped != value)
    return tuple(result), tuple(rate), limited


def dynamic_acceleration(target, derivative, measured, gains):
    """Compute the regularized section-7.3 acceleration-equivalent robust law."""
    require_finite(*target, *derivative, *measured)
    error = tuple(v - c for v, c in zip(measured, target))
    damping = (-gains.lambda_v * error[0], -gains.lambda_w * error[1])
    robust = (
        -gains.rho_v * clamp(error[0] / gains.phi_v, -1.0, 1.0),
        -gains.rho_w * clamp(error[1] / gains.phi_w, -1.0, 1.0),
    )
    desired = tuple(a + b + c for a, b, c in zip(derivative, damping, robust))
    return desired, error, damping, robust


def nominal_wheel_torques(acceleration, mass, inertia, radius, separation):
    """Optional nominal (right,left) torques; caller must supply mechanical data.

    This simplified map excludes wheel inertia/friction and uses b=full axle
    separation. It never estimates actual motor torque from velocity alone.
    """
    require_finite(*acceleration, mass, inertia, radius, separation)
    if min(mass, inertia, radius, separation) <= 0:
        raise ValueError("Parametres mecaniques nominaux positifs requis.")
    a, alpha = acceleration
    return (
        radius * mass * a / 2 + radius * inertia * alpha / separation,
        radius * mass * a / 2 - radius * inertia * alpha / separation,
    )


class VelocityFilter:
    """Timestamp-driven first-order filter; applied once per new measurement."""

    def __init__(self, tau):
        """Configure a positive filter time constant."""
        require_finite(tau)
        if tau <= 0:
            raise ValueError("Constante de filtre positive requise.")
        self.tau, self.value, self.stamp = tau, None, None

    def update(self, value, stamp):
        """Use measurement time and reject duplicate/backward stamps."""
        require_finite(value, stamp)
        if self.stamp is not None and stamp <= self.stamp:
            raise ValueError("Horodatage filtre non croissant.")
        if self.stamp is None:
            self.value = value
        else:
            weight = -math.expm1(-(stamp - self.stamp) / self.tau)
            self.value += weight * (value - self.value)
        self.stamp = stamp
        return self.value


class Cascade:
    """Pure kinematic -> dynamic -> identified interface chain."""

    def __init__(self, kinematic=None, dynamic=None):
        """Keep the A/B-tested actuator parameters unchanged."""
        self.kinematic = kinematic or Gains(k1=0.5, k2=8.0, k3=1.0)
        self.dynamic = dynamic or DynamicGains()
        self.interface = Adapter("compensated")

    def reset(self):
        """Clear the virtual velocity reference on every explicit new run."""
        self.interface.reset()

    def step(self, pose, measured, reference, dt):
        """Return a bounded velocity command and all intermediate quantities."""
        require_finite(*pose, *measured, *reference, dt)
        errors = compute_tracking_error(*pose, *reference[:3])
        raw, raw_rate = kinematic_target(errors, reference, measured, self.kinematic)
        target, rate, target_limited = clipped_target(raw, raw_rate)
        acceleration, ev, damping, robust = dynamic_acceleration(
            target, rate, measured, self.dynamic
        )
        inner = self.interface.step(acceleration, dt)
        data = dict(
            errors=list(errors),
            measured_filtered=list(measured),
            kinematic_raw=list(raw),
            kinematic_raw_derivative=list(raw_rate),
            kinematic_target=list(target),
            kinematic_derivative=list(rate),
            kinematic_limited=target_limited,
            velocity_error=list(ev),
            damping=list(damping),
            robust=list(robust),
            **inner,
        )
        return tuple(inner["command"]), data


def checked_odom_rate(previous, current, imu, limit):
    """Repair only a corroborated single-turn differentiation artifact.

    Samples are (stamp, yaw, raw_rate); imu is (stamp, yaw_rate).
    Other anomalies retain their raw value for the existing stop checks.
    """
    stamp, yaw, raw = current
    if previous is None or imu is None or abs(raw) <= limit:
        return raw, False
    old_stamp, old_yaw, _ = previous
    dt = stamp - old_stamp
    if not 0.015 <= dt <= 0.10 or abs(stamp - imu[0]) > 0.075:
        return raw, False
    delta = math.atan2(math.sin(yaw - old_yaw), math.cos(yaw - old_yaw))
    rate = delta / dt
    discrepancy = raw * dt - delta
    signature = abs(abs(discrepancy) - 2 * math.pi) < 0.002
    if signature and abs(rate) <= limit and abs(imu[1]) <= limit and abs(rate - imu[1]) <= 0.20:
        return rate, True
    return raw, False
