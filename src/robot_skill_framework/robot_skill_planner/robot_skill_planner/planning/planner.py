from robot_skill_planner.planning.ik_solver import IKSolver
from robot_skill_planner.planning.trajectory_executor import (
    TrajectoryExecutor,
)


class Planner:

    def __init__(self, node):

        self._node = node

        self._ik_solver = IKSolver(node)

        self._trajectory_executor = TrajectoryExecutor(node)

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

        result = self._ik_solver.compute_ik(
            x,
            y,
            z,
            qx,
            qy,
            qz,
            qw,
        )

        if result is None:

            self._node.get_logger().error(
                "IK computation failed."
            )

            return False

        joint_names, joint_positions = result

        success = self._trajectory_executor.execute(
            joint_names,
            joint_positions,
        )

        return success