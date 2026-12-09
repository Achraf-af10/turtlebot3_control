"""Offline closed-loop regression on the identified model, not a robot result."""

import argparse
import json
import math
import random

from trajectory_controller.perturbation import inject
from trajectory_controller.acceleration_interface import LINEAR, ANGULAR
from trajectory_controller.dynamic_control import Cascade, VelocityFilter
from trajectory_controller.finite_trajectory import FiniteTrajectory
from trajectory_controller.tracking_error import wrap_angle


def evaluate(kind="circle", noise=False, gain_scale=1.0, lag_scale=1.0, disturbance="none"):
    """Integrate the full sampled cascade, delayed/quantized actuator and pose."""
    path, cascade = FiniteTrajectory(kind), Cascade()
    vf, wf = VelocityFilter(0.10), VelocityFilter(0.06)
    models = (LINEAR, ANGULAR)
    h = 0.002
    delay = [round(m.delay * lag_scale / h) for m in models]
    decay = [math.exp(-h / (m.time_constant * lag_scale)) for m in models]
    velocity, command, pose = [0.0, 0.0], (0.0, 0.0), [0.0, 0.0, 0.0]
    history, errors, headings, limited = [], [], [], 0
    rng = random.Random(2087)
    for k in range(round((path.duration + 3) / h) + 1):
        t = k * h
        if k % 25 == 0:
            measured = (
                velocity[0] + (rng.gauss(0, 0.012) if noise else 0),
                velocity[1] + (rng.gauss(0, 0.02) if noise else 0),
            )
            v, w = vf.update(measured[0], t + 1), wf.update(measured[1], t + 1)
            ref = path.reference(t)
            command, data = cascade.step(pose, (v, w), ref, 0.05)
            command, _ = inject(command, t, path.duration, disturbance)
            errors.append(math.hypot(*data["errors"][:2]))
            headings.append(abs(data["errors"][2]))
            limited += any(data["limited"]) or any(data["kinematic_limited"])
        history.append(tuple(math.trunc(c * 100) / 100 for c in command))
        for i, m in enumerate(models):
            u = history[k - delay[i]][i] if k >= delay[i] else 0.0
            velocity[i] = decay[i] * velocity[i] + (1 - decay[i]) * m.gain * gain_scale * u
        pose[0] += h * velocity[0] * math.cos(pose[2])
        pose[1] += h * velocity[0] * math.sin(pose[2])
        pose[2] = wrap_angle(pose[2] + h * velocity[1])
    return dict(
        kind=kind,
        noise=noise,
        gain_scale=gain_scale,
        lag_scale=lag_scale,
        duration=path.duration + 3,
        position_rmse=math.sqrt(sum(e * e for e in errors) / len(errors)),
        position_peak=max(errors),
        heading_peak=max(headings),
        final_position=errors[-1],
        final_heading=headings[-1],
        limited_fraction=limited / len(errors),
        synthetic=True,
        disturbance=disturbance,
    )


def main():
    """Print repeatable model checks without importing or starting ROS."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trajectory", choices=["circle", "eight"], default="circle")
    args = parser.parse_args()
    for noisy, gain, lag in [(False, 1.0, 1.0), (True, 1.0, 1.0), (True, 0.8, 1.2)]:
        print(json.dumps(evaluate(args.trajectory, noisy, gain, lag), sort_keys=True))
    print("MODELE SEULEMENT : aucune validation materielle ou preuve de robustesse.")


if __name__ == "__main__":
    main()
