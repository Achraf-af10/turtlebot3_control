"""Bounded reproducible command disturbances; never a physical torque claim."""

import math
from trajectory_controller.trajectory import require_finite

MODES = ("none", "linear", "angular", "both")


def inject(command, elapsed, duration, mode="none"):
    """Add smooth sines after the interface, preserving the guard envelope.

    Fixed initial protocol: start at 5 s, 3 s fade-in/out, periods 8/11 s,
    amplitudes 0.003 m/s and 0.02 rad/s. Off throughout final settling.
    Only the added disturbance is scaled if it would exceed the envelope.
    """
    require_finite(*command, elapsed, duration)
    if mode not in MODES or elapsed < 0 or duration <= 0:
        raise ValueError("Protocole de perturbation invalide")
    v, w = command
    base = (v, w, v - 0.08 * w, v + 0.08 * w)
    limits = (0.10, 0.8, 0.15, 0.15)
    if any(abs(x) > limit + 1e-10 for x, limit in zip(base, limits)):
        raise ValueError("Commande nominale hors enveloppe avant perturbation")

    def smooth(x):
        x = max(0.0, min(1.0, x))
        return x * x * (3 - 2 * x)

    envelope = smooth((elapsed - 5) / 3) * smooth((duration - elapsed) / 3)
    phase = max(0.0, elapsed - 5)
    dv = (
        envelope * 0.003 * math.sin(2 * math.pi * phase / 8) if mode in ("linear", "both") else 0.0
    )
    dw = (
        envelope * 0.02 * math.sin(2 * math.pi * phase / 11)
        if mode in ("angular", "both")
        else 0.0
    )
    scale = 1.0
    for b, d, limit in zip(base, (dv, dw, dv - 0.08 * dw, dv + 0.08 * dw), limits):
        if d > 0:
            scale = min(scale, (limit - b) / d)
        elif d < 0:
            scale = min(scale, (-limit - b) / d)
    scale = max(0.0, scale)
    # Do not introduce reverse motion with the disturbance from a nonnegative input.
    if v >= 0 and dv < 0:
        scale = min(scale, v / -dv)
    result = (
        tuple(command) if dv == dw == 0 else (round(v + scale * dv, 12), round(w + scale * dw, 12))
    )
    applied = [result[i] - command[i] for i in range(2)]
    return result, dict(
        disturbance_mode=mode,
        disturbance_envelope=envelope,
        disturbance_requested=[dv, dw],
        disturbance_applied=applied,
        disturbance_scale=scale,
        disturbance_limited=scale < 1 - 1e-9,
        command_before_disturbance=list(command),
        disturbance_quantized_estimate=[
            (math.trunc(100 * result[i]) - math.trunc(100 * command[i])) / 100 for i in range(2)
        ],
    )
