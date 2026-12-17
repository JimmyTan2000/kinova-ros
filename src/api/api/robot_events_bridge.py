#!/usr/bin/env python3
import json
from datetime import datetime, timezone
from typing import Optional

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint


def utc_now_iso() -> str:
    return datetime.now(timezone.utc).isoformat()


HOME_POS = [
    0.0956808199323627, -0.6404470989543976, -0.8565876551285747,
    -0.15044303524301217, -1.340576703201907, -1.5252115310482282
]


class RobotEventsBridge:
    def __init__(self, node: Node) -> None:
        self.node = node

        self.node.declare_parameter('arm_duration_sec', 6)
        self.arm_duration_sec = float(self.node.get_parameter('arm_duration_sec').value)

        self.joint_names = [
            "joint_1", "joint_2", "joint_3",
            "joint_4", "joint_5", "joint_6"
        ]

        self.arm_client = ActionClient(
            self.node,
            FollowJointTrajectory,
            '/joint_trajectory_controller/follow_joint_trajectory'
        )

        self.command_sub = self.node.create_subscription(
            String,
            '/api/robot_commands',
            self.command_cb,
            10
        )

        self.event_pub = self.node.create_publisher(String, '/api/robot_events', 10)

        self._busy = False
        self._current_task_id: Optional[str] = None

        self.node.get_logger().info("Robot events bridge ready.")

    def command_cb(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            self.node.get_logger().warn("Received invalid JSON on /api/robot_commands")
            return

        if not isinstance(payload, dict):
            self.node.get_logger().warn("Command is not a JSON object; ignoring.")
            return

        task_id = payload.get('task_id')
        task_type = str(payload.get('task_type', '')).strip().lower()

        if not task_id:
            self.node.get_logger().warn("Command missing task_id; ignoring.")
            return

        if self._busy:
            self._emit_event(task_id, "rejected", status="idle", fault_code="BUSY")
            return

        if task_type in {"go_home", "robot.go_home", "reset", "robot.reset"}:
            self._start_go_home(task_id)
            return

        self._emit_event(task_id, "rejected", status="idle", fault_code="UNSUPPORTED_TASK")

    def _start_go_home(self, task_id: str) -> None:
        self._busy = True
        self._current_task_id = task_id
        self._emit_event(task_id, "running", status="running")

        if not self.arm_client.wait_for_server(timeout_sec=2.0):
            self.node.get_logger().error("Arm action server not available.")
            self._emit_event(task_id, "failed", status="error", fault_code="ARM_SERVER_UNAVAILABLE")
            self._busy = False
            self._current_task_id = None
            return

        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory.joint_names = self.joint_names

        point = JointTrajectoryPoint()
        point.positions = HOME_POS
        point.time_from_start = Duration(sec=int(self.arm_duration_sec))
        goal_msg.trajectory.points.append(point)

        future = self.arm_client.send_goal_async(goal_msg)
        future.add_done_callback(self._goal_response_cb)

    def _goal_response_cb(self, future) -> None:
        goal_handle = future.result()
        if not goal_handle or not goal_handle.accepted:
            self.node.get_logger().error("Go-home goal rejected.")
            self._finalize_task(success=False, fault_code="GOAL_REJECTED")
            return

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._result_cb)

    def _result_cb(self, future) -> None:
        result = future.result()
        if result is None or result.status != GoalStatus.STATUS_SUCCEEDED:
            self.node.get_logger().error("Go-home action failed.")
            self._finalize_task(success=False, fault_code="GOAL_FAILED")
            return

        self._finalize_task(success=True)

    def _finalize_task(self, *, success: bool, fault_code: Optional[str] = None) -> None:
        task_id = self._current_task_id
        if not task_id:
            return

        if success:
            self._emit_event(task_id, "succeeded", status="idle")
        else:
            self._emit_event(task_id, "failed", status="error", fault_code=fault_code)

        self._busy = False
        self._current_task_id = None

    def _emit_event(self, task_id: str, event_type: str, *, status: str, fault_code: Optional[str] = None) -> None:
        payload = {
            "task_id": task_id,
            "event_type": event_type,
            "status": status,
            "fault_code": fault_code,
            "ts": utc_now_iso(),
        }
        msg = String()
        msg.data = json.dumps(payload)
        self.event_pub.publish(msg)

