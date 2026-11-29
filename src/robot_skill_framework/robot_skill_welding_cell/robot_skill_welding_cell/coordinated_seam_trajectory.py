import math
from dataclasses import dataclass

from robot_skill_welding_cell.circular_seam import CircularSeam
from robot_skill_welding_cell.welding_synchronizer import (
    WeldingSynchronizer,
)


@dataclass(frozen=True)
class CoordinatedSeamTrajectoryPoint:
    time_from_start: float
    frame_id: str
    x: float
    y: float
    z: float
    qx: float
    qy: float
    qz: float
    qw: float
    alpha: float
    table_angle: float
    seam_angle: float


class CoordinatedSeamTrajectoryGenerator:
    """Generate seam points using phi = alpha + theta."""

    def __init__(
        self,
        seam: CircularSeam,
        synchronizer: WeldingSynchronizer,
        center_x: float,
        center_y: float,
        seam_z: float,
        orientation=(0.0, 1.0, 0.0, 0.0),
    ):
        if not isinstance(seam, CircularSeam):
            raise TypeError(
                "seam must be a CircularSeam."
            )

        if not isinstance(
            synchronizer,
            WeldingSynchronizer,
        ):
            raise TypeError(
                "synchronizer must be a WeldingSynchronizer."
            )

        if not math.isclose(
            seam.radius,
            synchronizer.seam_radius,
        ):
            raise ValueError(
                "seam radius must match synchronizer seam radius."
            )

        self._seam = seam
        self._synchronizer = synchronizer
        self._center_x = float(center_x)
        self._center_y = float(center_y)
        self._seam_z = float(seam_z)
        if len(orientation) != 4:
            raise ValueError(
                "orientation must contain four quaternion values."
            )

        self._orientation = tuple(
            float(value) for value in orientation
        )

        orientation_norm = math.sqrt(
            sum(value * value for value in self._orientation)
        )

        if orientation_norm == 0.0:
            raise ValueError(
                "orientation quaternion must have non-zero length."
            )

    def generate(self, num_points: int):
        if num_points < 2:
            raise ValueError(
                "num_points must be at least 2."
            )

        duration = self._synchronizer.revolution_duration
        point_step = duration / (num_points - 1)

        points = []

        for index in range(num_points):
            elapsed_time = index * point_step

            alpha = self._synchronizer.alpha_at_time(
                elapsed_time
            )
            table_angle = (
                self._synchronizer.table_angle_at_time(
                    elapsed_time
                )
            )
            seam_angle = alpha + table_angle

            x = (
                self._center_x
                + self._seam.radius * math.cos(seam_angle)
            )
            y = (
                self._center_y
                + self._seam.radius * math.sin(seam_angle)
            )

            half_table_angle = table_angle / 2.0
            table_q = (
                0.0,
                0.0,
                math.sin(half_table_angle),
                math.cos(half_table_angle),
            )

            ox, oy, oz, ow = self._orientation
            tx, ty, tz, tw = table_q

            qx = tw * ox + tx * ow + ty * oz - tz * oy
            qy = tw * oy - tx * oz + ty * ow + tz * ox
            qz = tw * oz + tx * oy - ty * ox + tz * ow
            qw = tw * ow - tx * ox - ty * oy - tz * oz

            points.append(
                CoordinatedSeamTrajectoryPoint(
                    time_from_start=elapsed_time,
                    frame_id="world",
                    x=x,
                    y=y,
                    z=self._seam_z,
                    qx=qx,
                    qy=qy,
                    qz=qz,
                    qw=qw,
                    alpha=alpha,
                    table_angle=table_angle,
                    seam_angle=seam_angle,
                )
            )

        return points
