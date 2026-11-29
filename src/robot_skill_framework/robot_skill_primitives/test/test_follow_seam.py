import pytest

import robot_skill_primitives.welding.follow_seam as follow_seam_module


class FakePlanner:
    def __init__(self):
        self._node = object()


class FakeTrajectory:
    pass


class FakeExecutor:
    def __init__(self, node):
        self.trajectory = None

    def execute(self, trajectory):
        self.trajectory = trajectory
        return True


def test_follow_seam_executes_synchronized_trajectory(monkeypatch):
    monkeypatch.setattr(
        follow_seam_module,
        "SynchronizedTrajectory",
        FakeTrajectory,
    )
    monkeypatch.setattr(
        follow_seam_module,
        "SynchronizedTrajectoryExecutor",
        FakeExecutor,
    )

    planner = FakePlanner()
    primitive = follow_seam_module.FollowSeam(planner)
    trajectory = FakeTrajectory()

    result = primitive.execute(trajectory)

    assert result is True
    assert primitive._executor.trajectory is trajectory


def test_follow_seam_rejects_invalid_trajectory(monkeypatch):
    monkeypatch.setattr(
        follow_seam_module,
        "SynchronizedTrajectoryExecutor",
        FakeExecutor,
    )

    primitive = follow_seam_module.FollowSeam(FakePlanner())

    with pytest.raises(TypeError):
        primitive.execute(object())
        primitive.execute(object())
