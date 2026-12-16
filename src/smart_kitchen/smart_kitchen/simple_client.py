import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, PositionConstraint, OrientationConstraint, BoundingVolume
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import PoseStamped
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
import tf2_ros
from tf2_geometry_msgs import do_transform_pose
import time

# --- CONFIG ---
CAMERA_TO_GRIPPER_OFFSET = 0.05 
# --------------

class InteractiveRelativeClient(Node):
    def __init__(self):
        super().__init__('kitchen_moveit_client')
        self.client = ActionClient(self, MoveGroup, 'move_action')
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.traj_pub = self.create_publisher(
            JointTrajectory, 
            '/joint_trajectory_controller/joint_trajectory', 
            10
        )

        self.get_logger().info("MoveIt Client Ready.")
        self._current_goal_handle = None

    def stop_motion(self):
        self.get_logger().warn("STOPPING CURRENT MOTION...")

        if self._current_goal_handle is not None:
                cancel_future = self._current_goal_handle.cancel_goal_async()
                rclpy.spin_until_future_complete(self, cancel_future)

        # Clear any residual trajectories to stop the robot immediately
        empty_msg = JointTrajectory()
        empty_msg.joint_names = []
        self.traj_pub.publish(empty_msg)

    # def move_to_home(self):
    #     self.get_logger().info("Moving Home...")
    #     if not self.client.wait_for_server(timeout_sec=5.0):
    #         return False

    #     goal = MoveGroup.Goal()
    #     goal.request.group_name = "manipulator"
        
    #     # [1.0, 0.0, 1.5, 0.0, 0.0, -0.5]
    #     target_joints = [1.0, 0.0, 1.5, 0.0, 0.0, 1.5]
    #     joint_names = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]

    #     constraints = Constraints()
    #     for i, name in enumerate(joint_names):
    #         jc = JointConstraint()
    #         jc.joint_name = name
    #         jc.position = target_joints[i]
    #         jc.tolerance_above = 0.01; jc.tolerance_below = 0.01; jc.weight = 1.0
    #         constraints.joint_constraints.append(jc)
        
    #     goal.request.goal_constraints = [constraints]
        
    #     future = self.client.send_goal_async(goal)
    #     rclpy.spin_until_future_complete(self, future)
    #     goal_handle = future.result()

    #     if not goal_handle.accepted: return False
        
    #     res_future = goal_handle.get_result_async()
    #     rclpy.spin_until_future_complete(self, res_future)
    #     return res_future.result().result.error_code.val == 1

    def move_to_home(self):
        self.get_logger().info("Attempting Home with MoveIt...")
        
        # --- ATTEMPT 1: SMART MOVE (MoveIt) ---
        if self._try_moveit_home():
            self.get_logger().info("MoveIt Reached Home Successfully.")
            return True
        
        # --- ATTEMPT 2: DUMB MOVE (Direct Control Fallback) ---
        self.get_logger().warn("MoveIt Failed! Switching to Direct Joint Control Recovery...")
        return self._force_move_home_direct()

    # ---------------------------------------------------------
    # Helper 1: The Standard MoveIt Logic (Your original code)
    # ---------------------------------------------------------
    def _try_moveit_home(self):
        if not self.client.wait_for_server(timeout_sec=2.0):
            return False

        goal = MoveGroup.Goal()
        goal.request.group_name = "manipulator"
        
        # L-Shape Home
        target_joints = [-0.0015595471343505807, -0.2891820101273437, -1.2996668204327637, -0.08204986265646941, -0.5943845321081689, -1.4519192073203753]
        joint_names = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]

        constraints = Constraints()
        for i, name in enumerate(joint_names):
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = target_joints[i]
            jc.tolerance_above = 0.01; jc.tolerance_below = 0.01; jc.weight = 1.0
            constraints.joint_constraints.append(jc)
        
        goal.request.goal_constraints = [constraints]
        
        # Allow replanning to give MoveIt a fighting chance
        goal.planning_options.replan = True
        goal.planning_options.replan_attempts = 5
        
        future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        goal_handle = future.result()
        self._current_goal_handle = goal_handle

        if not goal_handle.accepted: return False
        
        res_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, res_future)
        return res_future.result().result.error_code.val == 1

    # ---------------------------------------------------------
    # Helper 2: The "Fire and Forget" Direct Publisher
    # ---------------------------------------------------------
    def _force_move_home_direct(self):
        self.get_logger().warn("RECOVERY MODE: Opening Gripper & Forcing Home...")

        # 1. Force Gripper Open FIRST
        # We try to use the standard helper. If it fails, we ignore it and move anyway.
        try:
            # We assume control_gripper is defined in this class
            self.control_gripper("open") 
            # Give it a moment to release the object
            time.sleep(1.0) 
        except Exception as e:
            self.get_logger().error(f"Gripper failed to open: {e}")

        # 2. Construct the Trajectory Message
        msg = JointTrajectory()
        msg.joint_names = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
        
        point = JointTrajectoryPoint()
        # L-Shape Home
        point.positions = [-0.0015595471343505807, -0.2891820101273437, -1.2996668204327637, -0.08204986265646941, -0.5943845321081689, -1.4519192073203753]
        point.velocities = []
        point.accelerations = []
        point.time_from_start = Duration(sec=5, nanosec=0) 
        
        msg.points = [point]
        
        # 3. Publish to Driver
        self.traj_pub.publish(msg)
        
        # 4. Block and Wait
        time.sleep(5.5)
        
        self.get_logger().info("Recovery Complete.")
        return True

    def control_gripper(self, command):
        self.get_logger().info(f"Gripper: {command}")
        goal = MoveGroup.Goal()
        goal.request.group_name = "gripper"
        position = 0.0 if command == "open" else 0.8
        
        jc = JointConstraint()
        jc.joint_name = "robotiq_85_left_knuckle_joint"
        jc.position = position
        jc.tolerance_above = 0.01; jc.tolerance_below = 0.01; jc.weight = 1.0
        
        goal.request.goal_constraints = [Constraints(joint_constraints=[jc])]
        
        future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        goal_handle = future.result()
        self._current_goal_handle = goal_handle
        
        if goal_handle.accepted:
            res_future = goal_handle.get_result_async()
            rclpy.spin_until_future_complete(self, res_future)


    def send_relative_goal(self, cam_x, cam_y, cam_z):
        # Wake up TF
        for _ in range(5): rclpy.spin_once(self, timeout_sec=0.05)
        
        gripper_z = cam_z - CAMERA_TO_GRIPPER_OFFSET
        
        try:
            transform = self.tf_buffer.lookup_transform('base_link', 'end_effector_link', rclpy.time.Time())
        except Exception:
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

            # # Joint 1 Limit (Anti-Swing)
            # jc1 = JointConstraint()
            # jc1.joint_name = "joint_1"
            # jc1.position = 1.0 
            # jc1.tolerance_above = 1.57 
            # jc1.tolerance_below = 1.57
            # jc1.weight = 1.0 



            # Add ALL constraints
            goal.request.goal_constraints = [
                Constraints(
                    position_constraints=[pcm], 
                    orientation_constraints=[ocm]
                    # joint_constraints=[jc1]
                )
            ]

            # 2. PATH CONSTRAINTS (How to travel)
            # This ensures we don't flip or swing wildly DURING the move.
            # We reuse the Orientation Constraint (ocm) and Joint Constraint (jc1).
            # We usually DO NOT include Position Constraints here (because the position changes!).
            
            path_constraints = Constraints()
            path_constraints.orientation_constraints = [ocm] # Keep gripper level entire time
            # path_constraints.joint_constraints = [jc1]       # Keep base facing forward entire time
            
            goal.request.path_constraints = path_constraints # <--- ADD THIS LINE
            
            # Allow replanning within the single attempt as well
            goal.planning_options.replan = True
            goal.planning_options.replan_attempts = 2

            future = self.client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, future)
            goal_handle = future.result()
            self._current_goal_handle = goal_handle

            if not goal_handle.accepted: 
                self.get_logger().warn(f"Goal Rejected on attempt {attempt+1}")
                continue # Try again
            
            res_future = goal_handle.get_result_async()
            rclpy.spin_until_future_complete(self, res_future)
            
            if res_future.result().result.error_code.val == 1:
                return True # Success!
            
            self.get_logger().warn(f"Path Execution Failed on attempt {attempt+1}")
            # Loop continues to next attempt...

        self.get_logger().error("Failed to reach relative goal after 20 attempts.")
        return False

    # def send_relative_goal(self, cam_x, cam_y, cam_z):
    #     # Wake up TF
    #     for _ in range(5): rclpy.spin_once(self, timeout_sec=0.05)
        
    #     gripper_z = cam_z - CAMERA_TO_GRIPPER_OFFSET
        
    #     try:
    #         transform = self.tf_buffer.lookup_transform('base_link', 'end_effector_link', rclpy.time.Time())
    #     except Exception:
    #         return False

    #     pose_rel = PoseStamped()
    #     pose_rel.header.frame_id = 'end_effector_link'
    #     pose_rel.pose.position.x = cam_x
    #     pose_rel.pose.position.y = cam_y
    #     pose_rel.pose.position.z = gripper_z
    #     pose_rel.pose.orientation.w = 1.0 

    #     pose_global = do_transform_pose(pose_rel.pose, transform)
    #     target_pt = pose_global.position
    #     target_ori = pose_global.orientation

    #     goal = MoveGroup.Goal()
    #     goal.request.group_name = "manipulator"
        
    #     # Position Constraint
    #     box = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[0.05, 0.05, 0.05])
    #     bv = BoundingVolume(primitives=[box])
    #     bv.primitive_poses = [PoseStamped().pose]
    #     bv.primitive_poses[0].position = target_pt
        
    #     pcm = PositionConstraint()
    #     pcm.header.frame_id = "base_link"
    #     pcm.link_name = "end_effector_link"
    #     pcm.constraint_region = bv
    #     pcm.weight = 1.0
        
    #     # Orientation Constraint
    #     ocm = OrientationConstraint()
    #     ocm.header.frame_id = "base_link"
    #     ocm.link_name = "end_effector_link"
    #     ocm.orientation = target_ori
    #     ocm.absolute_x_axis_tolerance = 0.1; ocm.absolute_y_axis_tolerance = 0.1; ocm.absolute_z_axis_tolerance = 0.1
    #     ocm.weight = 1.0


    #     # --- 3. NEW: JOINT 1 LIMIT (The "Anti-Swing" Fence) ---
    #     # We constrain Joint 1 to act like a "virtual wall".
        
    #     jc1 = JointConstraint()
    #     jc1.joint_name = "joint_1"
        
    #     # Set this to your approximate HOME angle for Joint 1.
    #     # From your previous code, your home was 1.0 rad.
    #     jc1.position = 1.0 
        
    #     # Define the "Fence Width".
    #     # 0.5 rad (approx 30 degrees) allows it to turn slightly left/right
    #     # to reach the spice, but PREVENTS it from swinging all the way around.
    #     jc1.tolerance_above = 1.0 
    #     jc1.tolerance_below = 1.0
    #     jc1.weight = 1.0 # High importance

    #     # 4. Add ALL constraints to the goal
    #     # Note: We append the joint constraint to the list
    #     goal.request.goal_constraints = [
    #         Constraints(
    #             position_constraints=[pcm], 
    #             orientation_constraints=[ocm],
    #             joint_constraints=[jc1] # <--- ADDED HERE
    #         )
    #     ]

    #     future = self.client.send_goal_async(goal)
    #     rclpy.spin_until_future_complete(self, future)
    #     goal_handle = future.result()

    #     if not goal_handle.accepted: return False
        
    #     res_future = goal_handle.get_result_async()
    #     rclpy.spin_until_future_complete(self, res_future)
    #     return res_future.result().result.error_code.val == 1