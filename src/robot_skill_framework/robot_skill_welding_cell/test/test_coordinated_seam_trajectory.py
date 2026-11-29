import math

import pytest

from robot_skill_welding_cell.circular_seam import CircularSeam
from robot_skill_welding_cell.welding_synchronizer import WeldingSynchronizer
from robot_skill_welding_cell.coordinated_seam_trajectory import (
    CoordinatedSeamTrajectoryGenerator,
)


def make_generator(fraction):
    seam = CircularSeam(
        frame_id="weld_seam",
        radius=0.24,
    )
    synchronizer = WeldingSynchronizer(
        seam_radius=0.24,
        welding_speed=0.024,
        table_motion_fraction=fraction,
    )
    return CoordinatedSeamTrajectoryGenerator(
        seam=seam,
        synchronizer=synchronizer,
        center_x=1.60,
        center_y=0.0,
        seam_z=0.92,
    )


def test_half_motion_allocation():
    generator = make_generator(0.5)

    points = generator.generate(num_points=3)

    assert points[0].alpha == pytest.approx(0.0)
    assert points[0].table_angle == pytest.approx(0.0)
    assert points[0].seam_angle == pytest.approx(0.0)

    assert points[1].alpha == pytest.approx(math.pi)
    assert points[1].table_angle == pytest.approx(-math.pi / 2.0)
    assert points[1].seam_angle == pytest.approx(math.pi / 2.0)

    assert points[1].x == pytest.approx(1.60)
    assert points[1].y == pytest.approx(0.24)
    assert points[1].z == pytest.approx(0.92)


def test_table_only_motion():
    generator = make_generator(1.0)

    points = generator.generate(num_points=3)

    assert points[1].alpha == pytest.approx(math.pi)
    assert points[1].table_angle == pytest.approx(-math.pi)
    assert points[1].seam_angle == pytest.approx(0.0)


def test_robot_only_motion():
    generator = make_generator(0.0)

    points = generator.generate(num_points=3)

    assert points[1].alpha == pytest.approx(math.pi)
    assert points[1].table_angle == pytest.approx(0.0)
    assert points[1].seam_angle == pytest.approx(math.pi)


def test_invalid_point_count():
    generator = make_generator(0.5)

    with pytest.raises(ValueError):
        generator.generate(num_points=1)



def test_common_timestamps():
    generator = make_generator(0.5)

    points = generator.generate(num_points=3)

    assert points[0].time_from_start == pytest.approx(0.0)
    assert points[1].time_from_start == pytest.approx(
        generator._synchronizer.revolution_duration / 2.0
    )
    assert points[2].time_from_start == pytest.approx(
        generator._synchronizer.revolution_duration
    )

def test_tcp_orientation_tracks_table_angle():
    generator = make_generator(0.5)

    points = generator.generate(num_points=3)

    expected = math.sqrt(0.5)

    assert points[1].qx == pytest.approx(expected)
    assert points[1].qy == pytest.approx(expected)
    assert points[1].qz == pytest.approx(0.0)
    assert points[1].qw == pytest.approx(0.0)

def test_custom_orientation_tracks_table_angle():
    seam = CircularSeam(
        frame_id="weld_seam",
        radius=0.24,
    )
    synchronizer = WeldingSynchronizer(
        seam_radius=0.24,
        welding_speed=0.024,
        table_motion_fraction=0.5,
    )
    generator = CoordinatedSeamTrajectoryGenerator(
        seam=seam,
        synchronizer=synchronizer,
        center_x=1.60,
        center_y=0.0,
        seam_z=0.92,
        orientation=(0.0, 0.0, 0.0, 1.0),
    )

    points = generator.generate(num_points=3)

    expected = math.sqrt(0.5)

    assert points[1].qx == pytest.approx(0.0)
    assert points[1].qy == pytest.approx(0.0)
    assert points[1].qz == pytest.approx(-expected)
    assert points[1].qw == pytest.approx(expected)

def test_invalid_zero_orientation():
    seam = CircularSeam(
        frame_id="weld_seam",
        radius=0.24,
    )
    synchronizer = WeldingSynchronizer(
        seam_radius=0.24,
        welding_speed=0.024,
        table_motion_fraction=1.0,
    )

    with pytest.raises(ValueError):
        CoordinatedSeamTrajectoryGenerator(
            seam=seam,
            synchronizer=synchronizer,
            center_x=1.60,
            center_y=0.0,
            seam_z=0.92,
            orientation=(0.0, 0.0, 0.0, 0.0),
        )


@pytest.mark.parametrize(
    "fraction",
    [0.0, 0.25, 0.5, 0.75, 1.0],
)
def test_complete_relative_seam_coverage(fraction):
    generator = make_generator(fraction)
    points = generator.generate(num_points=37)

    for index, point in enumerate(points):
        dx = point.x - 1.60
        dy = point.y

        theta = point.table_angle

        # Transform TCP position into the rotating workpiece frame.
        local_x = (
            math.cos(theta) * dx
            + math.sin(theta) * dy
        )

        local_y = (
            -math.sin(theta) * dx
            + math.cos(theta) * dy
        )

        expected_alpha = 2.0 * math.pi * index / 36

        assert local_x == pytest.approx(
            0.24 * math.cos(expected_alpha)
        )

        assert local_y == pytest.approx(
            0.24 * math.sin(expected_alpha)
        )

        assert math.hypot(local_x, local_y) == pytest.approx(
            0.24
        )

    assert points[-1].alpha == pytest.approx(
        2.0 * math.pi
    )
