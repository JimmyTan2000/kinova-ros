import rclpy
import time
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory, GripperCommand
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from std_msgs.msg import Bool

HOME_POS = [0.0956808199323627, -0.6404470989543976, -0.8565876551285747,
            -0.15044303524301217, -1.340576703201907, -1.5252115310482282]

# ======== Spice 1 positions ========
SPICE1_POS = [-0.006556702603774944, 0.43368889259008336, -0.3345707972177827,
              -0.08215958489337982, -0.7933998972087002, -1.5451282475764945]

SPICE1_LIFT = [-0.02845054992531626, 0.21955309750549085, -1.0655850806269402,
               -0.10439058840892645, -0.4008803125674474, -1.468118150966892]

SPICE1_PLACE = [-0.5692757167186846, 0.18417068880259113, -0.6973812220025479,
                -0.17549379372073393, -0.581396295471853, -1.467787386359504]

# ======== Spice 2 positions ========
SPICE2_POS = [
    0.21604052118573083, 0.08232354407036693, -0.4368585536299818,
    0.07894411748273249, -1.2129122173945603, -1.6521090264616314
]
SPICE2_LIFT = [
    0.22525039802549734, -0.1762549251602783, -1.115430934117736,
    0.06526843990647173, -0.7275106286790498, -1.6365790688809438
]
SPICE2_PLACE = [
    -0.31819501967488595, 0.035988311140406334, -0.8085394353735822,
    -1.1460807224712397, -1.080855113685237, -0.8563026968919356
]

# ======== Spice 3 positions ========
SPICE3_POS = [
    -0.18167232744971695, -0.1937204682212359, -0.7336082023108954,
    -0.28588341880117163, -1.067324657450981, -1.459641841849387
]
SPICE3_LIFT = [
    -0.19710747649559934, -0.5133338874926974, -1.5316441303452057,
    -0.4445961018610989, -0.5970503563593388, -1.1603675164550795
]
SPICE3_PLACE = [
    -0.3905302033069633, -0.16163097498243584, -0.9390753414682527,
    -1.2747438936873658, -1.2530471202864906, -0.8411951166601348
]

class HardcodedSequenceNode(Node):
    """
    Trigger logic:
    - Subscribe /kitchen/human_present (Bool): True = human present, False = area clear
    - Only start sequence when area is clear continuously for 5 seconds
    - Only trigger once per "human present -> clear" cycle (re-arm when human becomes present again)
    """
    def __init__(self):
        super().__init__('hardcoded_sequence_node')
        # For testing
        self.test_mode = False

        self.sequence_running = False
        self.ready_to_trigger = True
        self.last_human_state = False
        self.last_clear_time = None
        self.human_present = True  # assume human is present at startup for safety
        self.timer = self.create_timer(0.1, self._tick_clear_area)

        self.create_subscription(Bool, '/kitchen/human_present', self.human_callback, 10)

        self.joint_names = [
            "joint_1", "joint_2", "joint_3",
            "joint_4", "joint_5", "joint_6"
        ]

        self.arm_client = ActionClient(
            self,
            FollowJointTrajectory,
            '/joint_trajectory_controller/follow_joint_trajectory'
        )

        self.gripper_client = ActionClient(
            self,
            GripperCommand,
            '/robotiq_gripper_controller/gripper_cmd'
        )

        self.state = None
        
        self.get_logger().info("Waiting for action servers...")
        self.arm_client.wait_for_server()
        self.gripper_client.wait_for_server()
        self.get_logger().info("Action servers ready.")


    # ==============================
    # Trigger
    # ==============================
    def human_callback(self, msg):
        self.human_present = msg.data # True = human detected, False = area clear

    def _tick_clear_area(self):
        # if sequence is running, ignore human state and clear timer
        if self.sequence_running:
            self.last_clear_time = None
            return

        if self.human_present:
            # human detected, reset clear timer
            if self.last_clear_time is not None:
                self.get_logger().info("Human present → cancel clear timer.")
            self.last_clear_time = None
            self.ready_to_trigger = True
            return

        # area clear detected
        if not self.ready_to_trigger:
            return
        if self.last_clear_time is None:
            self.last_clear_time = time.time()
            self.get_logger().info("Area clear detected. Starting 5-second countdown...")
            return

        elapsed = time.time() - self.last_clear_time
        if elapsed >= 5.0:
            self.get_logger().info("Area clear for 5 seconds → starting robot.")
            self.last_clear_time = None
            self.ready_to_trigger = False
            self.start_sequence()


    def start_sequence(self):
        self.sequence_running = True
        self.last_clear_time = None
        self.state = "MOVE_HOME"
        self.execute_state()

    # ==============================
    # State machine dispatcher
    # ==============================

    def execute_state(self):

        if self.state == "MOVE_HOME":
            self.get_logger().info("State: MOVE_HOME")
            self.send_arm_goal(HOME_POS, 4)

        elif self.state == "SPICE1_APPROACH":
            self.get_logger().info("State: SPICE1_APPROACH")
            self.send_arm_goal(SPICE1_POS, 4)

        elif self.state == "SPICE1_GRIP":
            self.get_logger().info("State: SPICE1_GRIP")
            self.send_gripper_goal(0.65)

        elif self.state == "SPICE1_LIFT":
            self.get_logger().info("State: SPICE1_LIFT")
            self.send_arm_goal(SPICE1_LIFT, 4)

        elif self.state == "SPICE1_PLACE":
            self.get_logger().info("State: SPICE1_PLACE")
            self.send_arm_goal(SPICE1_PLACE, 4)

        elif self.state == "SPICE1_RELEASE":
            self.get_logger().info("State: SPICE1_RELEASE")
            self.send_gripper_goal(0.0)

        elif self.state == "DONE":
            self.get_logger().info("Sequence finished.")
            self.sequence_running = False

    # ==============================
    # Arm Action
    # ==============================

    def send_arm_goal(self, positions, duration):

        if self.test_mode:
            self.get_logger().info(f"[TEST] Arm → {positions}")

            timer = self.create_timer(
                0.5,
                lambda: (
                    timer.cancel(),
                    self.arm_result_callback(None)
                )
            )
            return

        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory.joint_names = self.joint_names

        point = JointTrajectoryPoint()
        point.positions = positions
        point.time_from_start = Duration(sec=duration)
        goal_msg.trajectory.points.append(point)

        future = self.arm_client.send_goal_async(goal_msg)
        future.add_done_callback(self.arm_goal_response)

    def arm_goal_response(self, future):
        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().error("Arm goal rejected")
            self.sequence_running = False
            return

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.arm_result_callback)

    def arm_result_callback(self, future):

        # Advance state machine based on current state
        if self.state == "MOVE_HOME":
            self.state = "SPICE1_APPROACH"

        elif self.state == "SPICE1_APPROACH":
            self.state = "SPICE1_GRIP"

        elif self.state == "SPICE1_LIFT":
            self.state = "SPICE1_PLACE"

        elif self.state == "SPICE1_PLACE":
            self.state = "SPICE1_RELEASE"

        self.execute_state()

    # ==============================
    # Gripper Action
    # ==============================

    def send_gripper_goal(self, position):

        if self.test_mode:
            self.get_logger().info(f"[TEST] Gripper → {position}")

            timer = self.create_timer(
                0.5,
                lambda: (
                    timer.cancel(),
                    self.gripper_result_callback(None)
                )
            )
            return

        goal_msg = GripperCommand.Goal()
        goal_msg.command.position = position
        goal_msg.command.max_effort = 100.0

        future = self.gripper_client.send_goal_async(goal_msg)
        future.add_done_callback(self.gripper_goal_response)

    def gripper_goal_response(self, future):
        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().error("Gripper goal rejected")
            self.sequence_running = False
            return

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.gripper_result_callback)

    def gripper_result_callback(self, future):

        if self.state == "SPICE1_GRIP":
            self.state = "SPICE1_LIFT"

        elif self.state == "SPICE1_RELEASE":
            self.state = "DONE"

        self.execute_state()


# ==============================
# Main
# ==============================

def main(args=None):
    rclpy.init(args=args)
    node = HardcodedSequenceNode()

    node.get_logger().info("System ready. Waiting for human detection...")
    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()