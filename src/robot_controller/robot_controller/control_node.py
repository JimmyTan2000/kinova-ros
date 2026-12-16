import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

class RobotController(Node):
    def __init__(self):
        super().__init__('robot_controller')
        
        self.subscription = self.create_subscription(
            Int32, '/detected_aruco_id', self.listener_callback, 10)
            
        self.publisher_ = self.create_publisher(
            JointTrajectory, '/joint_trajectory_controller/joint_trajectory', 10)
            
        self.last_commanded_id = -1 
        self.get_logger().info("Robot Controller Waiting...")

    def listener_callback(self, msg):
        tag_id = msg.data
        
        # Don't repeat the command if we just sent it
        if tag_id == self.last_commanded_id:
            return

        if tag_id == 0:
            self.get_logger().info("Tag 0 Detected -> Sending HOME trajectory")
            # All zeros
            self.send_trajectory([0.0]*7, 5)
            self.last_commanded_id = 0
            
        elif tag_id == 1:
            self.get_logger().info("Tag 1 Detected -> Sending POSE trajectory")
            # Your specific coordinates
            target = [
                -0.24938852448716187,
                0.17688952315853043,
                0.19167497741173006,
                -1.6844435305207206,
                1.6683766796642718,
                2.0643636311312197,
                0.0
            ]
            self.send_trajectory(target, 10)
            self.last_commanded_id = 1

    def send_trajectory(self, positions, time_sec):
        msg = JointTrajectory()
        msg.joint_names = ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6', 'joint_7']
        
        point = JointTrajectoryPoint()
        point.positions = positions
        point.time_from_start.sec = time_sec
        point.time_from_start.nanosec = 0
        
        msg.points.append(point)
        self.publisher_.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = RobotController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()