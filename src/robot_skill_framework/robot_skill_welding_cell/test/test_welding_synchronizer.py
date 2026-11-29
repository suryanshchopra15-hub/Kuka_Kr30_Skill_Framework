import pytest

from robot_skill_welding_cell.welding_synchronizer import WeldingSynchronizer


def test_table_angular_speed():
    synchronizer = WeldingSynchronizer(
        seam_radius=0.24,
        welding_speed=0.024,
    )

    assert synchronizer.table_angular_speed == pytest.approx(-0.1)


def test_revolution_duration():
    synchronizer = WeldingSynchronizer(
        seam_radius=0.24,
        welding_speed=0.024,
    )

    assert synchronizer.revolution_duration == pytest.approx(62.831853)


def test_table_angle_at_time():
    synchronizer = WeldingSynchronizer(
        seam_radius=0.24,
        welding_speed=0.024,
    )

    elapsed_time = 10.0

    assert synchronizer.table_angle_at_time(elapsed_time) == pytest.approx(-1.0)


def test_invalid_radius():
    with pytest.raises(ValueError):
        WeldingSynchronizer(
            seam_radius=0.0,
            welding_speed=0.024,
        )


def test_invalid_welding_speed():
    with pytest.raises(ValueError):
        WeldingSynchronizer(
            seam_radius=0.24,
            welding_speed=0.0,
        )


def test_negative_elapsed_time():
    synchronizer = WeldingSynchronizer(
        seam_radius=0.24,
        welding_speed=0.024,
    )

    with pytest.raises(ValueError):
        synchronizer.table_angle_at_time(-1.0)


def test_coordinated_motion():
    synchronizer = WeldingSynchronizer(
        seam_radius=0.24,
        welding_speed=0.024,
        table_motion_fraction=0.5,
    )

    elapsed_time = 10.0

    assert synchronizer.table_angle_at_time(elapsed_time) == pytest.approx(-0.5)
    assert synchronizer.alpha_at_time(elapsed_time) == pytest.approx(1.0)
    assert synchronizer.seam_angle_at_time(elapsed_time) == pytest.approx(0.5)


def test_invalid_table_motion_fraction():
    with pytest.raises(ValueError):
        WeldingSynchronizer(
            seam_radius=0.24,
            welding_speed=0.024,
            table_motion_fraction=-0.1,
        )

    with pytest.raises(ValueError):
        WeldingSynchronizer(
            seam_radius=0.24,
            welding_speed=0.024,
            table_motion_fraction=1.1,
        )
