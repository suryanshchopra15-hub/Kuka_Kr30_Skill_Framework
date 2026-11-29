from robot_skill_primitives.welding.approach_weld_point import (
    ApproachWeldPoint,
)


class FakePlanner:
    def __init__(self):
        self.calls = []

    def move_linear(
        self,
        x,
        y,
        z,
        qx,
        qy,
        qz,
        qw,
        velocity_scaling=1.0,
        acceleration_scaling=1.0,
    ):
        self.calls.append(
            (
                x,
                y,
                z,
                qx,
                qy,
                qz,
                qw,
                velocity_scaling,
                acceleration_scaling,
            )
        )
        return True


def test_approach_weld_point_delegates_to_move_linear():
    planner = FakePlanner()
    primitive = ApproachWeldPoint(planner)

    result = primitive.execute(
        1.0,
        2.0,
        3.0,
        0.0,
        1.0,
        0.0,
        0.0,
        velocity_scaling=0.4,
        acceleration_scaling=0.3,
    )

    assert result is True
    assert planner.calls == [
        (
            1.0,
            2.0,
            3.0,
            0.0,
            1.0,
            0.0,
            0.0,
            0.4,
            0.3,
        )
    ]
