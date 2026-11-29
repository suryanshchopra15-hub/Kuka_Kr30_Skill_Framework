import math


class WeldingSynchronizer:
    """Calculate synchronized rotary-table and seam motion parameters."""

    def __init__(
        self,
        seam_radius: float,
        welding_speed: float,
        table_motion_fraction: float = 1.0,
    ):
        if seam_radius <= 0.0:
            raise ValueError(
                "seam_radius must be greater than zero."
            )

        if welding_speed <= 0.0:
            raise ValueError(
                "welding_speed must be greater than zero."
            )

        if not 0.0 <= table_motion_fraction <= 1.0:
            raise ValueError(
                "table_motion_fraction must be between 0.0 and 1.0."
            )

        self._seam_radius = float(seam_radius)
        self._welding_speed = float(welding_speed)
        self._table_motion_fraction = float(
            table_motion_fraction
        )

    @property
    def seam_radius(self) -> float:
        return self._seam_radius

    @property
    def welding_speed(self) -> float:
        return self._welding_speed

    @property
    def table_motion_fraction(self) -> float:
        return self._table_motion_fraction

    @property
    def seam_angular_speed(self) -> float:
        """Return total seam angular speed in rad/s."""
        return self._welding_speed / self._seam_radius

    @property
    def table_angular_speed(self) -> float:
        """Return allocated rotary-table angular speed in rad/s."""
        return (
            -self._table_motion_fraction
            * self.seam_angular_speed
        )

    @property
    def relative_seam_angular_speed(self) -> float:
        """Return angular speed of seam progression relative to the workpiece."""
        return self.seam_angular_speed

    @property
    def revolution_duration(self) -> float:
        """Return duration of one complete seam revolution in seconds."""
        return (
            2.0 * math.pi * self._seam_radius
        ) / self._welding_speed

    def table_angle_at_time(self, elapsed_time: float) -> float:
        """Return rotary-table angle in radians at the given elapsed time."""
        if elapsed_time < 0.0:
            raise ValueError(
                "elapsed_time must not be negative."
            )

        return self.table_angular_speed * elapsed_time

    def alpha_at_time(self, elapsed_time: float) -> float:
        """Return seam progression angle relative to the workpiece."""
        if elapsed_time < 0.0:
            raise ValueError(
                "elapsed_time must not be negative."
            )

        return (
            self.relative_seam_angular_speed
            * elapsed_time
        )

    def seam_angle_at_time(self, elapsed_time: float) -> float:
        """Return resulting world seam angle φ = α + θ."""
        if elapsed_time < 0.0:
            raise ValueError(
                "elapsed_time must not be negative."
            )

        alpha = self.alpha_at_time(elapsed_time)
        theta = self.table_angle_at_time(elapsed_time)

        return alpha + theta
