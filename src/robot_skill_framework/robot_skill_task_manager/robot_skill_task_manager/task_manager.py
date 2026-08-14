import json
import rclpy
from rclpy.action import ActionServer
from rclpy.node import Node

from robot_skill_interfaces.action import ExecuteTask
from robot_skill_manager.skill_manager import SkillManager
from robot_skill_planner.planning.planner import Planner


class TaskManagerNode(Node):
    """Simple action server for the resume demo workflow."""

    def __init__(self):
        super().__init__("task_manager")
        self._planner = Planner(self)
        self._skill_manager = SkillManager(self._planner)
        self._action_server = ActionServer(
            self,
            ExecuteTask,
            "execute_task",
            self._execute_callback,
        )

    def _execute_callback(self, goal_handle):
        """Execute a task request through SkillManager."""
        task_name = goal_handle.request.task_name
        parameter_string = goal_handle.request.parameters

        self.get_logger().info(
            f"Executing task: {task_name}"
        )

        parameters = {}

        if parameter_string:
            try:
                parameters = json.loads(
                    parameter_string
                )
            except json.JSONDecodeError as exc:
                message = (
                    f"Invalid task parameters JSON: {exc}"
                )

                self.get_logger().error(message)

                goal_handle.abort()

                return ExecuteTask.Result(
                    success=False,
                    message=message,
                )

            if not isinstance(parameters, dict):
                message = (
                    "Task parameters JSON must represent "
                    "an object."
                )

                self.get_logger().error(message)

                goal_handle.abort()

                return ExecuteTask.Result(
                    success=False,
                    message=message,
                )

        try:
            success = self._skill_manager.execute(
                task_name,
                parameters,
            )

        except Exception as exc:
            message = (
                f"Task '{task_name}' failed: {exc}"
            )

            self.get_logger().error(message)

            goal_handle.abort()

            return ExecuteTask.Result(
                success=False,
                message=message,
            )

        if success:
            goal_handle.succeed()

            return ExecuteTask.Result(
                success=True,
                message="Task completed",
            )

        message = (
            f"Task '{task_name}' execution failed."
        )

        self.get_logger().error(message)

        goal_handle.abort()

        return ExecuteTask.Result(
            success=False,
            message=message,
        )


def main(args=None):
    rclpy.init(args=args)
    node = TaskManagerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
