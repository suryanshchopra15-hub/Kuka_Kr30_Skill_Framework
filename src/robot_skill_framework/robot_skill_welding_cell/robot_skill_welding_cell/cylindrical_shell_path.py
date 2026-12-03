import math
from dataclasses import dataclass

from .circular_seam import CircularSeam


@dataclass(frozen=True)
class CylindricalShellPath:

    frame_id: str = "weld_seam"
    radius: float = 0.20
    first_height: float = 0.105
    layer_height: float = 0.003
    num_layers: int = 10
    points_per_layer: int = 37
    deposition_speed: float = 0.020
    start_angle: float = 3.0 * math.pi / 4.0

    def __post_init__(self):

        if not self.frame_id:
            raise ValueError("Frame must not be empty.")

        for value in (
            self.radius,
            self.first_height,
            self.layer_height,
            self.deposition_speed,
            self.start_angle,
        ):
            if not math.isfinite(value):
                raise ValueError("Parameters must be finite.")

        if self.radius <= 0:
            raise ValueError("Radius must be positive.")

        if self.layer_height <= 0:
            raise ValueError("Layer height must be positive.")

        if type(self.num_layers) is not int or self.num_layers < 1:
            raise ValueError("Invalid number of layers.")

        if type(self.points_per_layer) is not int or self.points_per_layer < 4:
            raise ValueError("At least four points required.")

        if self.deposition_speed <= 0:
            raise ValueError("Speed must be positive.")

    @property
    def orientation_xyzw(self):
        return (1.0, 0.0, 0.0, 0.0)

    @property
    def layer_duration(self):
        return 2.0 * math.pi * self.radius / self.deposition_speed

    @property
    def nominal_build_height(self):
        return self.num_layers * self.layer_height

    def layer(self, index):

        if not 0 <= index < self.num_layers:
            raise IndexError("Layer index out of range.")

        z = self.first_height + index * self.layer_height

        seam = CircularSeam(
            frame_id=self.frame_id,
            radius=self.radius,
            start_angle=self.start_angle,
            end_angle=self.start_angle + 2.0 * math.pi,
        )

        return [
            (x, y, z)
            for x, y, _ in seam.sample(self.points_per_layer)
        ]

    def generate(self):
        return [
            self.layer(index)
            for index in range(self.num_layers)
        ]
