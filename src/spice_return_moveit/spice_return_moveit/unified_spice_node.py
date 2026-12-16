import rclpy
import time
import cv2
import cv2.aruco as aruco
import numpy as np

from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory, GripperCommand
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from std_msgs.msg import Bool
from sensor_msgs.msg import Image, CameraInfo

from moveit_msgs.action import MoveGroup
from moveit_msgs.srv import GetCartesianPath
from geometry_msgs.msg import PoseStamped, PointStamped, Pose
import tf2_ros
from tf2_geometry_msgs import do_transform_pose
from cv_bridge import CvBridge

# ==============================
# HARDCODED JOINT POSITIONS
# ==============================
HOME_POS = [0.0956808199323627, -0.6404470989543976, -0.8565876551285747, -0.15044303524301217, -1.340576703201907, -1.5252115310482282]
SPICE1_LIFT = [-0.02845054992531626, 0.21955309750549085, -1.0655850806269402, -0.10439058840892645, -0.4008803125674474, -1.468118150966892]
SPICE1_PLACE = [-0.5692757167186846, 0.18417068880259113, -0.6973812220025479, -0.17549379372073393, -0.581396295471853, -1.467787386359504]
SPICE1_RAISE = [-0.5979323953123723, -0.004968925961870596, -1.3848027541604164, -0.2509885516700816, -0.2933013877014785, -1.3743216173743003]
SPICE2_LIFT = [0.22525039802549734, -0.1762549251602783, -1.115430934117736, 0.06526843990647173, -0.7275106286790498, -1.6365790688809438]
SPICE2_PLACE = [-0.31819501967488595, 0.035988311140406334, -0.8085394353735822, -1.1460807224712397, -1.080855113685237, -0.8563026968919356]
SPICE2_RAISE = [-0.2218700809433738, 0.027828481267755226, -1.4618554613474615, -1.3928257932603891, -1.2704567369645563, -0.21838133991537045]
SPICE3_LIFT = [-0.19710747649559934, -0.5133338874926974, -1.5316441303452057, -0.4445961018610989, -0.5970503563593388, -1.1603675164550795]
SPICE3_PLACE = [-0.44490609381198354, -0.1441510508515913, -0.6347015952186608, -1.0094610911823931, -1.270071111238713, -1.1905975906207864]
SPICE3_RAISE = [-0.8625153190828732, -0.5606167147503998, -1.633857318246883, -0.7738698716707129, -0.6407911793672358, -0.95787779139643]

class UnifiedSpiceReturnNode(Node):

    def __init__(self):
        super().__init__('unified_spice_return_node')

        # --- CONFIGURATION ---
        self.test_mode = False
        self.arm_duration_sec = 4
        self.grip_close = 0.5
        self.grip_open = 0.0
        
        # Stop 3cm short of the ArUco tag to avoid crushing the jar
        self.pre_grasp_backup_distance = 0.13
        
        # --- STATE ---
        self.sequence_running = False
        self.plan_index = 0
        self.waiting_for_aruco = False
        self.current_target_id = None
        self.latest_jar_pose_base = None 
        self.current_arm_goal = None

        # --- VISION SETUP ---
        self.bridge = CvBridge()
        self.aruco_dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.aruco_params = cv2.aruco.DetectorParameters_create() if hasattr(cv2.aruco, 'DetectorParameters_create') else cv2.aruco.DetectorParameters()
        self.camera_matrix = None
        self.dist_coeffs = None

        # --- SUBSCRIBERS ---
        self.create_subscription(Bool, '/kitchen/reset', self.reset_callback, 10)
        self.create_subscription(CameraInfo, '/camera/color/camera_info', self.info_cb, 10)
        self.create_subscription(Image, '/camera/color/image_raw', self.img_cb, 10)
        self.create_subscription(PointStamped, '/kitchen/spice_location_xyz', self.manual_coord_callback, 10)

        # --- ACTION & SERVICE CLIENTS & TF ---
        self.joint_names = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
        self.arm_client = ActionClient(self, FollowJointTrajectory, '/joint_trajectory_controller/follow_joint_trajectory')
        self.gripper_client = ActionClient(self, GripperCommand, '/robotiq_gripper_controller/gripper_cmd')
        
        # The Cartesian Math Service
        self.cartesian_client = self.create_client(GetCartesianPath, '/compute_cartesian_path')
        
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # --- FULL EXECUTION PLAN ---
        self.plan = [
            ("MOVE_HOME", ("arm", HOME_POS)),
            ("OPEN_GRIPPER", ("grip", self.grip_open)),

            # SPICE 3 LOOP
            ("WAIT_ARUCO_3", ("wait_aruco", 3)),
            ("S3_APPROACH", ("moveit", None)),
            ("S3_GRIP", ("grip", self.grip_close)),
            ("S3_CLEAR_TABLE", ("cartesian_lift", 0.20)), 
            ("S3_LIFT", ("arm", SPICE3_LIFT)),
            ("S3_PLACE", ("arm", SPICE3_PLACE)),
            ("S3_RELEASE", ("grip", self.grip_open)),
            ("S3_RAISE", ("arm", SPICE3_RAISE)),
            ("RETURN_HOME3", ("arm", HOME_POS)),

            # SPICE 2 LOOP
            ("WAIT_ARUCO_2", ("wait_aruco", 2)),
            ("S2_APPROACH", ("moveit", None)),
            ("S2_GRIP", ("grip", self.grip_close)),
            ("S2_CLEAR_TABLE", ("cartesian_lift", 0.20)), 
            ("S2_LIFT", ("arm", SPICE2_LIFT)),
            ("S2_PLACE", ("arm", SPICE2_PLACE)),
            ("S2_RELEASE", ("grip", self.grip_open)),
            ("S2_RAISE", ("arm", SPICE2_RAISE)),
            ("RETURN_HOME2", ("arm", HOME_POS)),

            # SPICE 1 LOOP
            ("WAIT_ARUCO_1", ("wait_aruco", 1)),
            ("S1_APPROACH", ("moveit", None)),
            ("S1_GRIP", ("grip", self.grip_close)),
            ("S1_CLEAR_TABLE", ("cartesian_lift", 0.20)), 
            ("S1_LIFT", ("arm", SPICE1_LIFT)),
            ("S1_PLACE", ("arm", SPICE1_PLACE)),
            ("S1_RELEASE", ("grip", self.grip_open)),
            ("S1_RAISE", ("arm", SPICE1_RAISE)),
            ("RETURN_HOME1", ("arm", HOME_POS)),
        ]

        # Auto-start for convenience
        self.get_logger().info("Unified System ready. Auto-starting sequence...")
        self.start_sequence()

    # ==============================
    # VISION & ARUCO
    # ==============================
    def info_cb(self, msg):
        if self.camera_matrix is None:
            self.camera_matrix = np.array(msg.k, dtype=np.float32).reshape((3, 3))
            self.dist_coeffs = np.array(msg.d, dtype=np.float32)

    def img_cb(self, msg):
        if not self.waiting_for_aruco or self.camera_matrix is None or self.current_target_id is None: return

        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            gray = cv2.cvtColor(cv_img, cv2.COLOR_BGR2GRAY)
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self.aruco_dictionary, parameters=self.aruco_params)

            if ids is not None and self.current_target_id in ids.flatten():
                idx = np.where(ids.flatten() == self.current_target_id)[0][0]
                target_corners = corners[idx].reshape((1, 4, 2))
                
                rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(target_corners, 0.03, self.camera_matrix, self.dist_coeffs)
                
                # Create raw pose directly from camera distances
                pose_cam = PoseStamped()
                pose_cam.pose.position.x = float(tvecs[0][0][0])
                pose_cam.pose.position.y = float(tvecs[0][0][1])
                pose_cam.pose.position.z = float(tvecs[0][0][2]) 
                pose_cam.pose.orientation.w = 1.0 

                self.process_found_tag(pose_cam)

        except Exception as e:
            self.get_logger().error(f"Vision Error: {e}")

    def manual_coord_callback(self, msg: PointStamped):
        if self.waiting_for_aruco and self.current_target_id is not None:
            if msg.header.frame_id == str(self.current_target_id):
                pose_cam = PoseStamped()
                pose_cam.pose.position.x = msg.point.x
                pose_cam.pose.position.y = msg.point.y
                pose_cam.pose.position.z = msg.point.z
                pose_cam.pose.orientation.w = 1.0
                
                self.get_logger().info(f"Manual Coordinate Received for ID {self.current_target_id}")
                self.process_found_tag(pose_cam)

    def process_found_tag(self, pose_cam):
        try:
            # LAB TF BYPASS: Treat the camera distances as end_effector distances
            pose_rel = PoseStamped()
            pose_rel.header.frame_id = 'end_effector_link'
            pose_rel.pose.position.x = pose_cam.pose.position.x
            pose_rel.pose.position.y = pose_cam.pose.position.y
            # Apply pre-grasp backup so we don't smash the jar
            pose_rel.pose.position.z = pose_cam.pose.position.z - self.pre_grasp_backup_distance
            pose_rel.pose.orientation.w = 1.0 

            # Transform from end_effector_link to base_link
            transform_ee_to_base = self.tf_buffer.lookup_transform('base_link', 'end_effector_link', rclpy.time.Time())
            self.latest_jar_pose_base = do_transform_pose(pose_rel.pose, transform_ee_to_base)
            
            # --- THE 5CM DROP FIX ---
            # The camera sits ~5cm above the fingers.
            # Because we are ceiling mounted, adding to Z moves the arm DOWN towards the table.
            # Adjust this 0.05 number slightly if it needs to be 4cm or 6cm.
            self.latest_jar_pose_base.position.z += 0.07 
            # ------------------------

            self.waiting_for_aruco = False
            self.current_target_id = None
            self.get_logger().info("Target acquired via EE offset. Advancing to Cartesian Path Math.")
            self._advance()
        except Exception as e:
            self.get_logger().warn(f"TF not ready yet: {e}")

    # ==============================
    # SEQUENCE CONTROL
    # ==============================
    def start_sequence(self):
        self.sequence_running = True
        self.plan_index = 0
        self._execute_current_step()

    def reset_callback(self, msg: Bool):
        if not msg.data: return
        self.get_logger().warn("RESET received. Stopping sequence.")
        self.sequence_running = False
        self.waiting_for_aruco = False
        self.current_target_id = None
        self.plan_index = 0

        if not self.test_mode and self.current_arm_goal is not None:
            self.current_arm_goal.cancel_goal_async()

        self.get_logger().info("Returning arm to HOME.")
        self.send_arm_goal(HOME_POS)

    def _execute_current_step(self):
        if self.plan_index >= len(self.plan):
            self.get_logger().info("Sequence finished completely.")
            self.sequence_running = False
            return

        state_name, (kind, payload) = self.plan[self.plan_index]
        self.get_logger().info(f"State: {state_name}")
        
        if kind == "arm": self.send_arm_goal(payload)
        elif kind == "grip": self.send_gripper_goal(payload)
        elif kind == "wait_aruco": 
            self.current_target_id = payload
            self.waiting_for_aruco = True
        elif kind == "moveit": self.send_moveit_goal()
        elif kind == "cartesian_lift": self.send_cartesian_lift(payload)

    def _advance(self):
        if not self.sequence_running: return
        self.plan_index += 1
        self._execute_current_step()

    # ==============================
    # PERFECTLY STRAIGHT CARTESIAN MATH
    # ==============================
    def send_moveit_goal(self):
        """Calculates a straight line forward to grip the jar."""
        if self.latest_jar_pose_base is None: return

        self.get_logger().info("Requesting Cartesian approach path...")
        
        if not self.cartesian_client.wait_for_service(timeout_sec=3.0):
            self.get_logger().error("Cartesian service not found! Is MoveIt running?")
            self.sequence_running = False
            return

        try:
            # Capture the gripper's current sideways orientation so it stays locked
            transform_ee_to_base = self.tf_buffer.lookup_transform('base_link', 'end_effector_link', rclpy.time.Time())
            current_ee_ori = transform_ee_to_base.transform.rotation
        except Exception as e:
            self.get_logger().error(f"TF Error: {e}")
            self.sequence_running = False
            return

        req = GetCartesianPath.Request()
        req.header.frame_id = "base_link"
        req.group_name = "manipulator"
        req.max_step = 0.01  # Calculate a strict waypoint every 1cm (10mm)
        req.jump_threshold = 0.0  
        req.avoid_collisions = True 

        target_pose = Pose()
        target_pose.position = self.latest_jar_pose_base.position
        target_pose.orientation = current_ee_ori 

        req.waypoints = [target_pose]

        future = self.cartesian_client.call_async(req)
        future.add_done_callback(self._cartesian_response)

    def send_cartesian_lift(self, distance_z):
        """Calculates a straight vertical line upward to clear the table."""
        self.get_logger().info(f"Pulling straight up by {distance_z}m to clear the table...")
        if not self.cartesian_client.wait_for_service(timeout_sec=3.0): return
        
        try:
            transform_ee_to_base = self.tf_buffer.lookup_transform('base_link', 'end_effector_link', rclpy.time.Time())
            
            target_pose = Pose()
            target_pose.position.x = transform_ee_to_base.transform.translation.x
            target_pose.position.y = transform_ee_to_base.transform.translation.y
            
            # FIX 1: Subtract distance to move UP toward the ceiling-mounted base
            target_pose.position.z = transform_ee_to_base.transform.translation.z - distance_z
            target_pose.orientation = transform_ee_to_base.transform.rotation
            
        except Exception as e:
            self.get_logger().error(f"TF Error: {e}")
            self.sequence_running = False
            return
            
        req = GetCartesianPath.Request()
        req.header.frame_id = "base_link"
        req.group_name = "manipulator"
        req.max_step = 0.01  
        req.jump_threshold = 0.0  
        
        # FIX 2: Ignore collisions just for the lift so the robot doesn't panic about the jar in its fingers
        req.avoid_collisions = False 
        
        req.waypoints = [target_pose]

        future = self.cartesian_client.call_async(req)
        future.add_done_callback(self._cartesian_response)

    def _cartesian_response(self, future):
        """Handles the computed trajectory for both approach and lift commands."""
        try:
            result = future.result()
        except Exception as e:
            self.get_logger().error(f"Cartesian Service failed: {e}")
            self.sequence_running = False
            return

        # If it couldn't find a straight line without a collision or singularity
        if result.fraction < 0.9:
            self.get_logger().error(f"Path curved or blocked! Only computed {result.fraction * 100:.1f}% of straight line.")
            self.sequence_running = False
            return

        self.get_logger().info(f"Straight line computed ({result.fraction * 100:.1f}%). Executing on hardware at 50% speed...")

        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory = result.solution.joint_trajectory

        # Scale speed to 50% for lab safety
        scale_factor = 2.0 
        for point in goal_msg.trajectory.points:
            total_nanosec = point.time_from_start.sec * 1e9 + point.time_from_start.nanosec
            new_total_nanosec = total_nanosec * scale_factor
            
            point.time_from_start.sec = int(new_total_nanosec // 1e9)
            point.time_from_start.nanosec = int(new_total_nanosec % 1e9)
            
            if point.velocities:
                point.velocities = [v / scale_factor for v in point.velocities]
            if point.accelerations:
                point.accelerations = [a / (scale_factor * scale_factor) for a in point.accelerations]

        future_exec = self.arm_client.send_goal_async(goal_msg)
        future_exec.add_done_callback(self._arm_goal_response)

    # ==============================
    # DIRECT HARDWARE CONTROL
    # ==============================
    def send_arm_goal(self, positions):
        if self.test_mode:
            self.get_logger().info(f"[TEST] Arm -> {positions}")
            timer = None
            def done():
                nonlocal timer
                timer.cancel()
                self._advance()
            timer = self.create_timer(1.0, done)
            return

        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory.joint_names = self.joint_names
        point = JointTrajectoryPoint()
        point.positions = positions
        point.time_from_start = Duration(sec=int(self.arm_duration_sec), nanosec=0)
        goal_msg.trajectory.points = [point]

        future = self.arm_client.send_goal_async(goal_msg)
        future.add_done_callback(self._arm_goal_response)

    def _arm_goal_response(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("Arm goal rejected.")
            self.sequence_running = False
            return
        self.current_arm_goal = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._arm_result)

    def _arm_result(self, future):
        self._advance()

    def send_gripper_goal(self, position):
        if self.test_mode:
            self.get_logger().info(f"[TEST] Gripper -> {position}")
            timer = None
            def done():
                nonlocal timer
                timer.cancel()
                self._advance()
            timer = self.create_timer(0.5, done)
            return

        goal_msg = GripperCommand.Goal()
        goal_msg.command.position = float(position)
        goal_msg.command.max_effort = 100.0

        future = self.gripper_client.send_goal_async(goal_msg)
        future.add_done_callback(self._gripper_goal_response)

    def _gripper_goal_response(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("Gripper goal rejected.")
            self.sequence_running = False
            return
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._gripper_result)

    def _gripper_result(self, future):
        self._advance()

def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(UnifiedSpiceReturnNode())
    rclpy.shutdown()

if __name__ == '__main__':
    main()