"""Identified acceleration interface, ported unchanged from the A/B prototype."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Axis:
    """One identified actuator channel and its experimentally bounded domain."""

    gain: float
    time_constant: float
    delay: float  # Validation/model only; not canceled by this causal interface.
    reference_min: float
    reference_max: float
    max_acceleration: float
    max_command: float
    command_slew: float


LINEAR = Axis(0.9778083451, 0.0670879121, 0.0747534271, 0.0, 0.09, 0.05, 0.12, 0.10)
ANGULAR = Axis(0.97181, 0.05108, 0.10750, -0.45, 0.45, 0.30, 0.55, 0.60)


def clamp(x, lo, hi):
    """Project a scalar onto a closed interval."""
    return min(hi, max(lo, x))


class Adapter:
    """z_dot=a_eff; baseline u=z; compensated u=(z+T*a_eff)/K.

    z is a bounded integrated velocity reference, NOT a measured velocity.
    For the exact continuous delay-free model, e=velocity-z obeys T*e_dot=-e.
    Sampling, quantization, delays, disturbances and limiting break exact matching.
    """

    def __init__(self, mode="compensated"):
        """Select the validated compensation or its original baseline."""
        if mode not in ("baseline", "compensated"):
            raise ValueError("Mode invalide")
        self.mode = mode
        self.reset()

    def reset(self):
        """Clear the integrated reference and previous output."""
        self.reference = [0.0, 0.0]
        self.command = [0.0, 0.0]

    def step(self, acceleration, dt):
        """Bound the requested acceleration, integrate and compensate both axes."""
        if len(acceleration) != 2 or not all(math.isfinite(x) for x in (*acceleration, dt)):
            raise ValueError("Acceleration ou dt invalide")
        if not 0 < dt <= 0.2:
            raise ValueError("dt hors domaine (0, 0.2]")
        effective, requested, limited = [], [], []
        for i, (a, model) in enumerate(zip(acceleration, (LINEAR, ANGULAR))):
            bounded_a = clamp(a, -model.max_acceleration, model.max_acceleration)
            previous = self.reference[i]
            z = clamp(previous + dt * bounded_a, model.reference_min, model.reference_max)
            applied_a = (z - previous) / dt
            raw = (
                z
                if self.mode == "baseline"
                else (z + model.time_constant * applied_a) / model.gain
            )
            bounded = clamp(raw, -model.max_command, model.max_command)
            u = clamp(
                bounded,
                self.command[i] - model.command_slew * dt,
                self.command[i] + model.command_slew * dt,
            )
            # Remove integration roundoff before the driver's int(100*u) conversion.
            # Both modes use the same numerical cleanup (not quantization compensation).
            u = round(u, 12)
            self.reference[i], self.command[i] = z, u
            effective.append(applied_a)
            requested.append(raw)
            limited.append(abs(a - applied_a) > 1e-8 or abs(raw - u) > 1e-8)
        return {
            "reference": self.reference.copy(),
            "command": self.command.copy(),
            "acceleration_requested": list(acceleration),
            "acceleration_effective": effective,
            "command_unlimited": requested,
            "limited": limited,
        }
