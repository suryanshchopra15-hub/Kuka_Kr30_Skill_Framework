import robot_skill_manager.skill_manager as skill_manager_module
from robot_skill_manager.skill_manager import SkillManager
from robot_skill_manager.skills.move_home_skill import MoveHomeSkill
from robot_skill_manager.skills.move_joint_skill import MoveJointSkill
from robot_skill_manager.skills.move_pose_skill import MovePoseSkill
from robot_skill_manager.skills.move_linear_skill import MoveLinearSkill
from robot_skill_manager.skills.approach_and_inspect_skill import (
    ApproachAndInspectSkill,
)
from robot_skill_manager.skills.skill_sequence import SkillSequence


class DummyPlanner:
    _node = None

    def move_to_joint_positions(
        self,
        joint_names,
        joint_positions,
    ):
        return True

    def move_to_pose(
        self,
        x,
        y,
        z,
        qx,
        qy,
        qz,
        qw,
    ):
        return True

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
        return True


def test_skill_classes():
    planner = DummyPlanner()

    assert isinstance(
        MoveHomeSkill(planner),
        MoveHomeSkill,
    )

    assert isinstance(
        MoveJointSkill(planner),
        MoveJointSkill,
    )

    assert isinstance(
        MovePoseSkill(planner),
        MovePoseSkill,
    )

    assert isinstance(
        MoveLinearSkill(planner),
        MoveLinearSkill,
    )

    assert isinstance(
        ApproachAndInspectSkill(planner),
        ApproachAndInspectSkill,
    )


def test_skill_sequence():
    calls = []

    class DummySkill:
        def __init__(self, name):
            self.name = name

        def execute(self):
            calls.append(self.name)
            return True

    sequence = SkillSequence(
        [
            DummySkill("first"),
            DummySkill("second"),
            DummySkill("third"),
        ],
        name="test",
    )

    assert sequence.execute() is True
    assert calls == [
        "first",
        "second",
        "third",
    ]


def test_skill_manager_registry(monkeypatch):
    class DummyCircularWeldSkill:
        def __init__(self, planner, welding_process):
            pass

        def execute(self, **parameters):
            return True

    monkeypatch.setattr(
        skill_manager_module,
        "CircularWeldSkill",
        DummyCircularWeldSkill,
    )

    manager = SkillManager(
        DummyPlanner()
    )

    assert set(manager._skills.keys()) == {
        "move_home",
        "move_joint",
        "move_pose",
        "move_linear",
        "approach_and_inspect",
        "rotate_table",
        "circular_weld",
        "additive_manufacturing",
    }

    assert set(manager._primitives.keys()) == {
        "move_joint",
        "move_pose",
        "move_linear",
        "wait",
        "start_welding",
        "stop_welding",
        "approach_weld_point",
    }
