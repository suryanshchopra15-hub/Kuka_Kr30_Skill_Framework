import math
from dataclasses import dataclass
from typing import Tuple


Vector3 = Tuple[float, float, float]


@dataclass(frozen=True)
class CircularSeam:
    frame_id: str
    radius: float
    start_angle: float = 0.0
    end_angle: float = 2.0 * math.pi

    def __post_init__(self):
        if not self.frame_id:
            raise ValueError("frame_id must not be empty.")

        if self.radius <= 0.0:
            raise ValueError("radius must be greater than zero.")

        if self.end_angle <= self.start_angle:
            raise ValueError(
                "end_angle must be greater than start_angle."
            )

    @property
    def angle_span(self):
        return self.end_angle - self.start_angle

    def point_at(self, angle):
        return (
            self.radius * math.cos(angle),
            self.radius * math.sin(angle),
            0.0,
        )

    def tangent_at(self, angle):
        return (
            -math.sin(angle),
            math.cos(angle),
            0.0,
        )

    def sample(self, num_points):
        if num_points < 2:
            raise ValueError(
                "num_points must be at least 2."
            )

        step = self.angle_span / (num_points - 1)

        return [
            self.point_at(
                self.start_angle + index * step
            )
            for index in range(num_points)
        ]
