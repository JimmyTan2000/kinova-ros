import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory, GripperCommand
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration
import time
from std_msgs.msg import Bool

# --- INTEGRATION START: MoveIt & TF Imports ---
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, PositionConstraint, OrientationConstraint, BoundingVolume
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import PoseStamped
import tf2_ros
from tf2_geometry_msgs import do_transform_pose

CAMERA_TO_GRIPPER_OFFSET = 0.05 
# --- INTEGRATION END ---

HOME_POS = [0.0956808199323627, -0.6404470989543976, -0.8565876551285747, -0.15044303524301217, -1.340576703201907, -1.5252115310482282]
ACTION_TIME = 5

class HardcodedSequenceNode(Node):
    def __init__(self):
        super().__init__('hardcoded_sequence_node')
        self.reset_requested = False

        self.reset_sub = self.create_subscription(Bool,'/kitchen/reset',self.reset_callback,10)
    
        # 1. Define your joint names
        self.joint_names = [
            "joint_1", "joint_2", "joint_3", 
            "joint_4", "joint_5", "joint_6"
        ]
        
        # 2. Initialize Action Clients
        self.arm_client = ActionClient(
            self, FollowJointTrajectory, '/joint_trajectory_controller/follow_joint_trajectory')
            
        self.gripper_client = ActionClient(
            self, GripperCommand, '/robotiq_gripper_controller/gripper_cmd')

        # --- INTEGRATION START: MoveIt Client & TF setup ---
        self.moveit_client = ActionClient(self, MoveGroup, 'move_action')
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self._current_goal_handle = None
        # --- INTEGRATION END ---

    def reset_callback(self, msg):
        if msg.data:
            self.get_logger().info("RESET signal received!")
            home_pos = HOME_POS
            # Move arm to home
            self.move_arm(home_pos, duration_sec=4)
            self.get_logger().info("Reset complete.")

    def move_arm(self, target_positions, duration_sec):
        """Helper function to send a trajectory goal synchronously."""
        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory.joint_names = self.joint_names
        
        point = JointTrajectoryPoint()
        point.positions = target_positions
        point.time_from_start = Duration(sec=duration_sec, nanosec=0)
        goal_msg.trajectory.points.append(point)

        # Send the goal
        send_goal_future = self.arm_client.send_goal_async(goal_msg)
        
        # Wait for the action server to accept or reject the goal
        rclpy.spin_until_future_complete(self, send_goal_future)
        goal_handle = send_goal_future.result()
        
        if not goal_handle.accepted:
            self.get_logger().error('Arm goal rejected by server.')
            return

        # If accepted, wait for the actual movement to finish
        self.get_logger().info('Arm moving...')
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)

    def move_gripper(self, position, max_effort):
        """Helper function to send a gripper command synchronously."""
        goal_msg = GripperCommand.Goal()
        goal_msg.command.position = position
        goal_msg.command.max_effort = float(max_effort)

        send_goal_future = self.gripper_client.send_goal_async(goal_msg)
        
        rclpy.spin_until_future_complete(self, send_goal_future)
        goal_handle = send_goal_future.result()
        
        if not goal_handle.accepted:
            self.get_logger().error('Gripper goal rejected by server.')
            return
            
        self.get_logger().info('Gripper moving...')
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)

    # --- INTEGRATION START: Added send_relative_goal method ---
    def send_relative_goal(self, cam_x, cam_y, cam_z):
        # Wake up TF
        for _ in range(5): rclpy.spin_once(self, timeout_sec=0.05)
        
        gripper_z = cam_z - CAMERA_TO_GRIPPER_OFFSET
        
        try:
            transform = self.tf_buffer.lookup_transform('base_link', 'end_effector_link', rclpy.time.Time())
        except Exception as e:
            self.get_logger().error(f"TF Lookup failed: {e}")
            return False

        pose_rel = PoseStamped()
        pose_rel.header.frame_id = 'end_effector_link'
        pose_rel.pose.position.x = cam_x
        pose_rel.pose.position.y = cam_y
        pose_rel.pose.position.z = gripper_z
        pose_rel.pose.orientation.w = 1.0 

        pose_global = do_transform_pose(pose_rel.pose, transform)
        target_pt = pose_global.position
        target_ori = pose_global.orientation

        # --- RETRY LOOP (Max 100 Attempts) ---
        for attempt in range(100):
            self.get_logger().info(f"Solving Path... (Attempt {attempt+1}/100)")

            goal = MoveGroup.Goal()
            goal.request.group_name = "manipulator"
            
            # Position Constraint
            box = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[0.05, 0.05, 0.05])
            bv = BoundingVolume(primitives=[box])
            bv.primitive_poses = [PoseStamped().pose]
            bv.primitive_poses[0].position = target_pt
            
            pcm = PositionConstraint()
            pcm.header.frame_id = "base_link"
            pcm.link_name = "end_effector_link"
            pcm.constraint_region = bv
            pcm.weight = 1.0
            
            # Orientation Constraint
            ocm = OrientationConstraint()
            ocm.header.frame_id = "base_link"
            ocm.link_name = "end_effector_link"
            ocm.orientation = target_ori
            ocm.absolute_x_axis_tolerance = 0.3; ocm.absolute_y_axis_tolerance = 0.3; ocm.absolute_z_axis_tolerance = 0.3
            ocm.weight = 1.0

            goal.request.goal_constraints = [
                Constraints(
                    position_constraints=[pcm], 
                    orientation_constraints=[ocm]
                )
            ]

            path_constraints = Constraints()
            path_constraints.orientation_constraints = [ocm] 
            
            goal.request.path_constraints = path_constraints 
            
            goal.planning_options.replan = True
            goal.planning_options.replan_attempts = 2

            future = self.moveit_client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, future)
            goal_handle = future.result()
            self._current_goal_handle = goal_handle

            if not goal_handle.accepted: 
                self.get_logger().warn(f"Goal Rejected on attempt {attempt+1}")
                continue 
            
            res_future = goal_handle.get_result_async()
            rclpy.spin_until_future_complete(self, res_future)
            
            if res_future.result().result.error_code.val == 1:
                return True 
            
            self.get_logger().warn(f"Path Execution Failed on attempt {attempt+1}")

        self.get_logger().error("Failed to reach relative goal after 100 attempts.")
        return False
    # --- INTEGRATION END ---


def return_to_home(node):
    home_pos = HOME_POS
    node.get_logger().info("Returning home...")
    node.move_arm(home_pos, duration_sec=ACTION_TIME)
    node.get_logger().info("Returned to home!")

def start_node(node):
    node.get_logger().info("Waiting for action servers to come online...")
    node.arm_client.wait_for_server()
    node.gripper_client.wait_for_server()
    # --- INTEGRATION START: Wait for MoveIt ---
    node.moveit_client.wait_for_server()
    # --- INTEGRATION END ---

def end_node(node):
    node.get_logger().info("Sequence Complete!")
    node.destroy_node()
    rclpy.shutdown()

def open_gripper(node):
    node.get_logger().info("Opening gripper...")
    node.move_gripper(position=0.0, max_effort=100.0)
    node.get_logger().info("Sleeping for 2 seconds to ensure grip is fully opened...")
    time.sleep(2.0)

def close_gripper(node, position_value):
    node.get_logger().info("Closing gripper...")
    node.move_gripper(position=position_value, max_effort=100.0)
    node.get_logger().info("Sleeping for 2 seconds to ensure firm grip...")
    time.sleep(2.0)

# --- INTEGRATION START: Added cam_x, cam_y, cam_z arguments and replaced approach move ---
def spice_1_loop(node, cam_x, cam_y, cam_z):
    # spice_1_pos = [-0.006556702603774944, 0.43368889259008336, -0.3345707972177827, -0.08215958489337982, -0.7933998972087002, -1.5451282475764945] 
    spice_1_pos_lift = [-0.02845054992531626, 0.21955309750549085, -1.0655850806269402, -0.10439058840892645, -0.4008803125674474, -1.468118150966892]
    spice_1_pos_end = [-0.5692757167186846, 0.18417068880259113, -0.6973812220025479, -0.17549379372073393, -0.581396295471853, -1.467787386359504]
    spice_1_pos_end_raise = [-0.5979323953123723, -0.004968925961870596, -1.3848027541604164, -0.2509885516700816, -0.2933013877014785, -1.3743216173743003]

    # --- Move to spice 1 Position (Replaced with MoveIt) ---
    node.get_logger().info(f"Moving to approach position via MoveIt: ({cam_x}, {cam_y}, {cam_z})...")
    node.send_relative_goal(cam_x, cam_y, cam_z)

    # --- Close Gripper ---
    close_gripper(node, 0.65)

    # --- Lift spice 1 up ---
    node.get_logger().info("Lifting spice...")
    node.move_arm(spice_1_pos_lift, duration_sec=ACTION_TIME)

    # --- Return spice 1 ---
    node.get_logger().info("Returning spice...")
    node.move_arm(spice_1_pos_end, duration_sec=ACTION_TIME)

    # --- Open Gripper ---
    open_gripper(node)

    # --- Lift before return ---
    node.get_logger().info("Raising arm to return home...")
    node.move_arm(spice_1_pos_end_raise, duration_sec=ACTION_TIME)

    node.get_logger().info("Return sequence spice 1 done!")

def spice_2_loop(node, cam_x, cam_y, cam_z):
    # spice_2_pos = [0.21604052118573083, 0.08232354407036693, -0.4368585536299818, 0.07894411748273249, -1.2129122173945603, -1.6521090264616314] 
    spice_2_pos_lift = [0.22525039802549734, -0.1762549251602783, -1.115430934117736, 0.06526843990647173, -0.7275106286790498, -1.6365790688809438]
    spice_2_pos_end = [-0.31819501967488595, 0.035988311140406334, -0.8085394353735822, -1.1460807224712397, -1.080855113685237, -0.8563026968919356]
    spice_2_pos_end_raise = [-0.2218700809433738, 0.027828481267755226, -1.4618554613474615, -1.3928257932603891, -1.2704567369645563, -0.21838133991537045]

    # --- Move to spice 2 Position (Replaced with MoveIt) ---
    node.get_logger().info(f"Moving to approach position via MoveIt: ({cam_x}, {cam_y}, {cam_z})...")
    node.send_relative_goal(cam_x, cam_y, cam_z)

    # --- Close Gripper ---
    close_gripper(node, 0.65)

    # --- Lift spice 2 up ---
    node.get_logger().info("Lifting spice...")
    node.move_arm(spice_2_pos_lift, duration_sec=ACTION_TIME)

    # --- Return spice 2 ---
    node.get_logger().info("Returning spice...")
    node.move_arm(spice_2_pos_end, duration_sec=ACTION_TIME)

    # --- Open Gripper ---
    open_gripper(node)

    # --- Lift before return ---
    node.get_logger().info("Raising arm to return home...")
    node.move_arm(spice_2_pos_end_raise, duration_sec=ACTION_TIME)

    node.get_logger().info("Return sequence spice 2 done!")


def spice_3_loop(node, cam_x, cam_y, cam_z):
    # spice_3_pos = [-0.18167232744971695, -0.1937204682212359, -0.7336082023108954, -0.28588341880117163, -1.067324657450981, -1.459641841849387] 
    spice_3_pos_lift = [-0.19710747649559934, -0.5133338874926974, -1.5316441303452057, -0.4445961018610989, -0.5970503563593388, -1.1603675164550795]
    spice_3_pos_end = [-0.44490609381198354, -0.1441510508515913, -0.6347015952186608, -1.0094610911823931, -1.270071111238713, -1.1905975906207864]
    spice_3_pos_end_raise = [-0.8625153190828732, -0.5606167147503998, -1.633857318246883, -0.7738698716707129, -0.6407911793672358, -0.95787779139643]

    # --- Move to spice 3 Position (Replaced with MoveIt) ---
    node.get_logger().info(f"Moving to approach position via MoveIt: ({cam_x}, {cam_y}, {cam_z})...")
    node.send_relative_goal(cam_x, cam_y, cam_z)

    # --- Close Gripper ---
    close_gripper(node, 0.65)

    # --- Lift spice 3 up ---
    node.get_logger().info("Lifting spice...")
    node.move_arm(spice_3_pos_lift, duration_sec=ACTION_TIME)

    # --- Return spice 3 ---
    node.get_logger().info("Returning spice...")
    node.move_arm(spice_3_pos_end, duration_sec=ACTION_TIME)

    # --- Open Gripper ---
    open_gripper(node)

    # --- Lift before return ---
    node.get_logger().info("Raising arm to return home...")
    node.move_arm(spice_3_pos_end_raise, duration_sec=ACTION_TIME)

    node.get_logger().info("Return sequence spice 3 done!")
# --- INTEGRATION END ---

def coffee_brewing(node):
    coffee_pos = [-0.31819501967488595, 0.035988311140406334, -0.8085394353735822, -1.1460807224712397, -1.080855113685237, -0.8563026968919356] 
    coffee_pos_end = [1.4325102224539326, 0.2363231726925311, -0.8455152965804613, 0.24020692708922092, -0.3120937176175138, -1.7652230653372216] 

    node.get_logger().info("Moving to approach position...")
    node.move_arm(coffee_pos, duration_sec=ACTION_TIME)

    close_gripper(node, 0.5)

    node.get_logger().info("Returning spice...")
    node.move_arm(coffee_pos_end, duration_sec=ACTION_TIME)

    open_gripper(node)

    node.get_logger().info("Return sequence spice 3 done!")

def main(args=None):
    # Initialization
    rclpy.init(args=args)
    node = HardcodedSequenceNode()
    start_node(node)

    # Make sure it always starts at home
    return_to_home(node)
    open_gripper(node)

    # --- INTEGRATION START: Passed your example relative coordinates ---
    # Spice 1 loop (using example 0, 0, 0.3)
    spice_3_loop(node, 0.0, 0.0, 0.3)
    return_to_home(node)

    # Spice 2 loop (using example 0, 0, 0.3)
    spice_2_loop(node, 0.0, 0.0, 0.3)
    return_to_home(node)

    # Spice 3 loop (using example 0, 0, 0.3)
    spice_1_loop(node, 0.0, 0.0, 0.3)
    return_to_home(node)
    # --- INTEGRATION END ---

    # coffee_brewing(node)
    
    # Close node after everything
    end_node(node)
    

if __name__ == '__main__':
    main()