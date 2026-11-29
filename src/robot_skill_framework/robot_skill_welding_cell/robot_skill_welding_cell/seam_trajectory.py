from dataclasses import dataclass
from typing import Tuple

from robot_skill_welding_cell.circular_seam import CircularSeam


Quaternion = Tuple[float, float, float, float]


@dataclass(frozen=True)
class SeamTrajectoryPoint:
    frame_id: str
    x: float
    y: float
    z: float
    qx: float
    qy: float
    qz: float
    qw: float


class SeamTrajectoryGenerator:

    def __init__(self, seam):
        self._seam = seam

    def generate(
        self,
        num_points,
        orientation=(0.0, 0.0, 0.0, 1.0),
    ):
        qx, qy, qz, qw = orientation

        points = self._seam.sample(num_points)

        return [
            SeamTrajectoryPoint(
                frame_id=self._seam.frame_id,
                x=x,
                y=y,
                z=z,
                qx=qx,
                qy=qy,
                qz=qz,
                qw=qw,
            )
            for x, y, z in points
        ]
