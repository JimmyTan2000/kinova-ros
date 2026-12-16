#!/usr/bin/env python3
"""
Basic joint controller node for Kinova robotic arm.

This node provides basic functionality for controlling the joints of a Kinova arm.
It publishes joint commands and subscribes to joint state feedback.
"""

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class JointController(Node):
    """
    A basic joint controller node for controlling Kinova arm joints.
    
    This node subscribes to joint states and publishes joint trajectory commands.
    """

    def __init__(self):
        """Initialise the joint controller node."""
        super().__init__('joint_controller')
        
        # Declare parameters
        self.declare_parameter('joint_names', [
            'joint_1', 'joint_2', 'joint_3', 
            'joint_4', 'joint_5', 'joint_6'
        ])
        self.declare_parameter('publish_rate', 10.0)
        
        # Get parameters
        self.joint_names = self.get_parameter('joint_names').value
        publish_rate = self.get_parameter('publish_rate').value
        
        # Create subscriber for joint states
        self.joint_state_sub = self.create_subscription(
            JointState,
            'joint_states',
            self.joint_state_callback,
            10
        )
        
        # Create publisher for joint trajectory commands
        self.trajectory_pub = self.create_publisher(
            JointTrajectory,
            'joint_trajectory',
            10
        )
        
        # Store current joint states
        self.current_joint_states = None
        
        # Create timer for periodic updates
        self.timer = self.create_timer(
            1.0 / publish_rate,
            self.timer_callback
        )
        
        self.get_logger().info('Joint controller node initialised')
        self.get_logger().info(f'Controlling joints: {self.joint_names}')

    def joint_state_callback(self, msg):
        """
        Callback for joint state messages.
        
        Args:
            msg (JointState): Current joint state message
        """
        self.current_joint_states = msg
        self.get_logger().debug(f'Received joint states: {msg.name}')

    def timer_callback(self):
        """
        Timer callback for periodic controller updates.
        
        This is called at the rate specified by the publish_rate parameter.
        """
        if self.current_joint_states is None:
            self.get_logger().debug('Waiting for joint states...')
            return
        
        # Example: Publish a simple trajectory command
        # NOTE: This is example code that publishes zero positions for demonstration.
        # In a real application, this would contain actual control logic based on
        # desired goals, current state, or trajectory planning algorithms.
        trajectory_msg = JointTrajectory()
        trajectory_msg.header.stamp = self.get_clock().now().to_msg()
        trajectory_msg.joint_names = self.joint_names
        
        # Create a trajectory point (example: hold zero position)
        # TODO: Replace with actual control logic for your application
        point = JointTrajectoryPoint()
        point.positions = [0.0] * len(self.joint_names)
        point.time_from_start = Duration(seconds=1).to_msg()
        
        trajectory_msg.points.append(point)
        
        self.trajectory_pub.publish(trajectory_msg)
        self.get_logger().debug('Published joint trajectory command')


def main(args=None):
    """
    Main function to run the joint controller node.
    
    Args:
        args: Command line arguments (optional)
    """
    rclpy.init(args=args)
    
    joint_controller = JointController()
    
    try:
        rclpy.spin(joint_controller)
    except KeyboardInterrupt:
        pass
    finally:
        joint_controller.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
