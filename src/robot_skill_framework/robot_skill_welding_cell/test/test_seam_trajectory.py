import math

import pytest

from robot_skill_welding_cell.circular_seam import CircularSeam
from robot_skill_welding_cell.seam_trajectory import (
    SeamTrajectoryGenerator,
)


def test_generate_circular_trajectory():
    seam = CircularSeam(
        frame_id="weld_seam",
        radius=0.247,
    )

    generator = SeamTrajectoryGenerator(seam)

    trajectory = generator.generate(
        num_points=5,
    )

    assert len(trajectory) == 5

    assert trajectory[0].x == pytest.approx(0.247)
    assert trajectory[0].y == pytest.approx(0.0)
    assert trajectory[0].z == pytest.approx(0.0)

    assert trajectory[2].x == pytest.approx(-0.247)
    assert trajectory[2].y == pytest.approx(0.0)
    assert trajectory[2].z == pytest.approx(0.0)

    assert trajectory[-1].x == pytest.approx(0.247)
    assert trajectory[-1].y == pytest.approx(0.0)
    assert trajectory[-1].z == pytest.approx(0.0)


def test_generate_preserves_orientation():
    seam = CircularSeam(
        frame_id="weld_seam",
        radius=0.247,
    )

    generator = SeamTrajectoryGenerator(seam)

    trajectory = generator.generate(
        num_points=3,
        orientation=(0.0, 1.0, 0.0, 0.0),
    )

    for point in trajectory:
        assert point.qx == pytest.approx(0.0)
        assert point.qy == pytest.approx(1.0)
        assert point.qz == pytest.approx(0.0)
        assert point.qw == pytest.approx(0.0)


def test_generate_quarter_circle():
    seam = CircularSeam(
        frame_id="weld_seam",
        radius=0.247,
        start_angle=0.0,
        end_angle=math.pi / 2.0,
    )

    generator = SeamTrajectoryGenerator(seam)

    trajectory = generator.generate(
        num_points=3,
    )

    assert trajectory[0].x == pytest.approx(0.247)
    assert trajectory[0].y == pytest.approx(0.0)

    assert trajectory[1].x == pytest.approx(
        0.247 / math.sqrt(2.0)
    )
    assert trajectory[1].y == pytest.approx(
        0.247 / math.sqrt(2.0)
    )

    assert trajectory[2].x == pytest.approx(0.0)
    assert trajectory[2].y == pytest.approx(0.247)


def test_invalid_num_points():
    seam = CircularSeam(
        frame_id="weld_seam",
        radius=0.247,
    )

    generator = SeamTrajectoryGenerator(seam)

    with pytest.raises(ValueError):
        generator.generate(num_points=1)
