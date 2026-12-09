"""One smooth finite circle/eight, anchored at the measured initial pose."""

import math
from trajectory_controller.trajectory import require_finite


class FiniteTrajectory:
    """Analytic pose, velocity and acceleration with smooth start AND stop."""

    def __init__(
        self, kind="circle", origin=(0.0, 0.0, 0.0), speed=0.05, radius=0.4, a=0.6, b=0.3, ramp=3.0
    ):
        """Configure one turn with the requested maximum geometric speed."""
        require_finite(*origin, speed, radius, a, b, ramp)
        if kind not in ("circle", "eight") or min(speed, radius, a, b, ramp) <= 0:
            raise ValueError("Trajectoire ou dimensions invalides.")
        self.kind, self.origin = kind, origin
        self.radius, self.a, self.b, self.ramp = radius, a, b, ramp
        self.rate = speed / (radius if kind == "circle" else math.hypot(a, 2 * b))
        self.period = 2 * math.pi / self.rate
        if ramp >= self.period:
            raise ValueError("Rampe trop longue pour un tour.")
        self.duration = self.period + ramp
        self.rotation = origin[2] if kind == "circle" else origin[2] - math.atan2(2 * b, a)

    def phase(self, t):
        """Integrate rate h(s)=3s^2-2s^3 during each symmetric endpoint ramp."""
        require_finite(t)
        if t < 0:
            raise ValueError("Temps negatif.")
        if t >= self.duration:
            return 2 * math.pi, 0.0, 0.0
        if t < self.ramp:
            u = t / self.ramp
            return (
                self.rate * self.ramp * (u**3 - 0.5 * u**4),
                self.rate * (3 * u * u - 2 * u**3),
                self.rate / self.ramp * (6 * u - 6 * u * u),
            )
        if t > self.duration - self.ramp:
            phase, rate, acceleration = self.phase(self.duration - t)
            return 2 * math.pi - phase, rate, -acceleration
        return self.rate * (t - self.ramp / 2), self.rate, 0.0

    def reference(self, t):
        """Return (x,y,theta,v,w,a,alpha), including well-defined endpoint yaw."""
        phase, rate, acceleration = self.phase(t)
        if self.kind == "circle":
            x, y = self.radius * math.sin(phase), self.radius * (1 - math.cos(phase))
            heading = phase + self.rotation
            speed, omega = self.radius * rate, rate
            av, aw = self.radius * acceleration, acceleration
        else:
            a, b = self.a, self.b
            x, y = a * math.sin(phase), b * math.sin(2 * phase)
            dx, dy = a * math.cos(phase), 2 * b * math.cos(2 * phase)
            ddx, ddy = -a * math.sin(phase), -4 * b * math.sin(2 * phase)
            dddx, dddy = -a * math.cos(phase), -8 * b * math.cos(2 * phase)
            norm2 = dx * dx + dy * dy
            norm = math.sqrt(norm2)
            cross, dot = dx * ddy - dy * ddx, dx * ddx + dy * ddy
            turn = cross / norm2
            turn_prime = (dx * dddy - dy * dddx) / norm2 - 2 * cross * dot / (norm2 * norm2)
            heading = self.rotation + math.atan2(dy, dx)
            speed, omega = norm * rate, turn * rate
            av = dot / norm * rate * rate + norm * acceleration
            aw = turn_prime * rate * rate + turn * acceleration
        c, s = math.cos(self.rotation), math.sin(self.rotation)
        return (
            self.origin[0] + c * x - s * y,
            self.origin[1] + s * x + c * y,
            math.atan2(math.sin(heading), math.cos(heading)),
            speed,
            omega,
            av,
            aw,
        )
