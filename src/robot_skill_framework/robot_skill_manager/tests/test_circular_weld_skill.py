import math

import pytest

import robot_skill_manager.skills.circular_weld_skill as circular_weld_module
from robot_skill_welding_cell.coordinated_seam_trajectory import (
    CoordinatedSeamTrajectoryGenerator as OriginalCoordinatedSeamTrajectoryGenerator,
)


class FakeLogger:
    def info(self, message):
        pass

    def error(self, message):
        pass


class FakeNode:
    def get_logger(self):
        return FakeLogger()


class FakeRobotState:
    def has_state(self):
        return True

    def get_joint_names(self):
        return [
            "joint_1",
            "joint_2",
            "joint_3",
            "joint_4",
            "joint_5",
            "joint_6",
        ]

    def get_joint_positions(self):
        return [0.0] * 6


class FakePlanner:
    def __init__(self):
        self._node = FakeNode()
        self._robot_state = FakeRobotState()


class FakeIKSolver:
    def __init__(self, node):
        self.calls = []

    def compute_ik(
        self,
        x,
        y,
        z,
        qx,
        qy,
        qz,
        qw,
        target_link,
        seed_joint_names,
        seed_joint_positions,
    ):
        self.calls.append(
            {
                "position": (x, y, z),
                "orientation": (qx, qy, qz, qw),
                "target_link": target_link,
            }
        )
        return (
            [
                "joint_1",
                "joint_2",
                "joint_3",
                "joint_4",
                "joint_5",
                "joint_6",
            ],
            [x, y, z, qx, qy, qz],
        )


class FakeTransformUtils:
    def __init__(self, node):
        pass

    def transform_pose(self, pose, target_frame, timeout_sec):
        return pose


class FakeCoordinatedSeamTrajectoryGenerator:
    last_orientation = None

    def __init__(
        self,
        seam,
        synchronizer,
        center_x,
        center_y,
        seam_z,
        orientation,
    ):
        FakeCoordinatedSeamTrajectoryGenerator.last_orientation = orientation
        self._delegate = OriginalCoordinatedSeamTrajectoryGenerator(
            seam=seam,
            synchronizer=synchronizer,
            center_x=center_x,
            center_y=center_y,
            seam_z=seam_z,
            orientation=orientation,
        )

    def generate(self, num_points):
        return self._delegate.generate(num_points)


class FakeSynchronizedTrajectoryExecutor:
    def __init__(self, node):
        self.trajectory = None

    def execute(self, trajectory):
        self.trajectory = trajectory
        return True


class FailingSynchronizedTrajectoryExecutor:
    def __init__(self, node):
        self.trajectory = None

    def execute(self, trajectory):
        self.trajectory = trajectory
        return False


class ExceptionSynchronizedTrajectoryExecutor:
    def __init__(self, node):
        self.trajectory = None

    def execute(self, trajectory):
        self.trajectory = trajectory
        raise RuntimeError("simulated execution failure")


class FakeWeldingProcess:
    def welding_on(self):
        return True

    def welding_off(self):
        return True

    def fault(self):
        pass


class TrackingWeldingProcess:
    def __init__(self):
        self.fault_called = False

    def welding_on(self):
        return True

    def welding_off(self):
        return True

    def fault(self):
        self.fault_called = True


def test_circular_weld_forwards_orientation(monkeypatch):
    monkeypatch.setattr(
        circular_weld_module,
        "IKSolver",
        FakeIKSolver,
    )
    monkeypatch.setattr(
        circular_weld_module,
        "TransformUtils",
        FakeTransformUtils,
    )
    monkeypatch.setattr(
        circular_weld_module,
        "CoordinatedSeamTrajectoryGenerator",
        FakeCoordinatedSeamTrajectoryGenerator,
    )
    monkeypatch.setattr(
        circular_weld_module,
        "SynchronizedTrajectoryExecutor",
        FakeSynchronizedTrajectoryExecutor,
    )

    skill = circular_weld_module.CircularWeldSkill(
        FakePlanner(),
        FakeWeldingProcess(),
    )

    orientation = (0.0, 0.0, 0.0, 1.0)

    result = skill.execute(
        radius=0.24,
        max_angular_step=math.pi / 2.0,
        orientation=orientation,
        table_motion_fraction=1.0,
        point_duration=1.0,
    )

    assert result is True
    assert FakeCoordinatedSeamTrajectoryGenerator.last_orientation == orientation


def test_circular_weld_faults_once_on_executor_exception(monkeypatch):
    monkeypatch.setattr(
        circular_weld_module,
        "IKSolver",
        FakeIKSolver,
    )
    monkeypatch.setattr(
        circular_weld_module,
        "TransformUtils",
        FakeTransformUtils,
    )
    monkeypatch.setattr(
        circular_weld_module,
        "SynchronizedTrajectoryExecutor",
        ExceptionSynchronizedTrajectoryExecutor,
    )

    welding = TrackingWeldingProcess()

    skill = circular_weld_module.CircularWeldSkill(
        FakePlanner(),
        welding,
    )

    result = skill.execute(
        radius=0.24,
        max_angular_step=math.pi / 2.0,
        table_motion_fraction=1.0,
        point_duration=1.0,
    )

    assert result is False
    assert welding.fault_called is True


def test_circular_weld_faults_on_executor_failure(monkeypatch):
    monkeypatch.setattr(
        circular_weld_module,
        "IKSolver",
        FakeIKSolver,
    )
    monkeypatch.setattr(
        circular_weld_module,
        "TransformUtils",
        FakeTransformUtils,
    )
    monkeypatch.setattr(
        circular_weld_module,
        "SynchronizedTrajectoryExecutor",
        FailingSynchronizedTrajectoryExecutor,
    )

    welding = TrackingWeldingProcess()

    skill = circular_weld_module.CircularWeldSkill(
        FakePlanner(),
        welding,
    )

    result = skill.execute(
        radius=0.24,
        max_angular_step=math.pi / 2.0,
        table_motion_fraction=1.0,
        point_duration=1.0,
    )

    assert result is False
    assert welding.fault_called is True


def test_circular_weld_builds_synchronized_trajectory(monkeypatch):
    monkeypatch.setattr(
        circular_weld_module,
        "IKSolver",
        FakeIKSolver,
    )
    monkeypatch.setattr(
        circular_weld_module,
        "TransformUtils",
        FakeTransformUtils,
    )
    monkeypatch.setattr(
        circular_weld_module,
        "SynchronizedTrajectoryExecutor",
        FakeSynchronizedTrajectoryExecutor,
    )

    skill = circular_weld_module.CircularWeldSkill(
        FakePlanner(),
        FakeWeldingProcess(),
    )

    result = skill.execute(
        radius=0.24,
        max_angular_step=math.pi / 2.0,
        table_motion_fraction=0.5,
        point_duration=1.0,
    )

    assert result is True
    assert skill._synchronized_trajectory_executor.trajectory is not None

    trajectory = skill._synchronized_trajectory_executor.trajectory

    assert trajectory.table_joint_name == "rotary_table_joint"
    assert len(trajectory.points) == 5

    assert trajectory.points[0].time_from_start == pytest.approx(0.0)
    assert trajectory.points[-1].time_from_start == pytest.approx(
        4.0
    )

    assert trajectory.points[0].table_position == pytest.approx(0.0)
    assert trajectory.points[-1].table_position == pytest.approx(
        -math.pi
    )

class NoWeldingTrackingProcess:
    def __init__(self):
        self.welding_on_calls = 0
        self.welding_off_calls = 0
        self.fault_calls = 0

    def welding_on(self):
        self.welding_on_calls += 1
        return True

    def welding_off(self):
        self.welding_off_calls += 1
        return True

    def fault(self):
        self.fault_calls += 1


def test_circular_weld_motion_only_skips_welding_process(monkeypatch):
    monkeypatch.setattr(
        circular_weld_module,
        "IKSolver",
        FakeIKSolver,
    )
    monkeypatch.setattr(
        circular_weld_module,
        "TransformUtils",
        FakeTransformUtils,
    )
    monkeypatch.setattr(
        circular_weld_module,
        "SynchronizedTrajectoryExecutor",
        FakeSynchronizedTrajectoryExecutor,
    )

    welding = NoWeldingTrackingProcess()

    skill = circular_weld_module.CircularWeldSkill(
        FakePlanner(),
        welding,
    )

    result = skill.execute(
        radius=0.24,
        max_angular_step=math.pi / 2.0,
        table_motion_fraction=1.0,
        point_duration=1.0,
        welding_enabled=False,
    )

    assert result is True
    assert skill._synchronized_trajectory_executor.trajectory is not None
    assert welding.welding_on_calls == 0
    assert welding.welding_off_calls == 0
    assert welding.fault_calls == 0


def test_circular_weld_plan_only(monkeypatch):
    monkeypatch.setattr(
        circular_weld_module,
        "IKSolver",
        FakeIKSolver,
    )

    monkeypatch.setattr(
        circular_weld_module,
        "TransformUtils",
        FakeTransformUtils,
    )

    monkeypatch.setattr(
        circular_weld_module,
        "SynchronizedTrajectoryExecutor",
        FakeSynchronizedTrajectoryExecutor,
    )

    welding = NoWeldingTrackingProcess()

    skill = circular_weld_module.CircularWeldSkill(
        FakePlanner(),
        welding,
    )

    result = skill.execute(
        radius=0.24,
        table_motion_fraction=0.5,
        plan_only=True,
        welding_enabled=True,
    )

    assert result is True
    assert skill._synchronized_trajectory_executor.trajectory is None
    assert welding.welding_on_calls == 0
    assert welding.welding_off_calls == 0
    assert welding.fault_calls == 0
