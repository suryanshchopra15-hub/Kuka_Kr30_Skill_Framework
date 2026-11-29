import math

import pytest

from robot_skill_welding_cell.circular_seam import CircularSeam


def test_circular_seam_point_at_zero():
    seam = CircularSeam(
        frame_id="weld_seam",
        radius=0.247,
    )

    point = seam.point_at(0.0)

    assert point == pytest.approx((0.247, 0.0, 0.0))


def test_circular_seam_point_at_quarter_turn():
    seam = CircularSeam(
        frame_id="weld_seam",
        radius=0.247,
    )

    point = seam.point_at(math.pi / 2.0)

    assert point == pytest.approx((0.0, 0.247, 0.0))


def test_circular_seam_tangent():
    seam = CircularSeam(
        frame_id="weld_seam",
        radius=0.247,
    )

    tangent = seam.tangent_at(0.0)

    assert tangent == pytest.approx((0.0, 1.0, 0.0))


def test_circular_seam_full_circle_span():
    seam = CircularSeam(
        frame_id="weld_seam",
        radius=0.247,
    )

    assert seam.angle_span == pytest.approx(2.0 * math.pi)


def test_circular_seam_sampling():
    seam = CircularSeam(
        frame_id="weld_seam",
        radius=0.247,
    )

    points = seam.sample(5)

    assert len(points) == 5
    assert points[0] == pytest.approx(points[-1])
    assert points[0] == pytest.approx((0.247, 0.0, 0.0))


def test_invalid_radius():
    with pytest.raises(ValueError):
        CircularSeam(
            frame_id="weld_seam",
            radius=0.0,
        )


def test_invalid_angle_range():
    with pytest.raises(ValueError):
        CircularSeam(
            frame_id="weld_seam",
            radius=0.247,
            start_angle=1.0,
            end_angle=1.0,
        )
