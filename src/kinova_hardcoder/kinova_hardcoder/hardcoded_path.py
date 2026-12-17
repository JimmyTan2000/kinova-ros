import os

import requests
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory, GripperCommand
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration
import time
from std_msgs.msg import Bool

HOME_POS = [0.0956808199323627, -0.6404470989543976, -0.8565876551285747, -0.15044303524301217, -1.340576703201907, -1.5252115310482282]
HA_URL = os.environ.get("HA_URL", "http://homeassistant.local:8123")
HA_TOKEN = os.environ.get("HA_TOKEN", "")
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

    def reset_callback(self, msg):
        if msg.data:
            self.get_logger().info("RESET signal received!")

            home_pos = HOME_POS

            # Move arm to home
            self.move_arm(home_pos, duration_sec=4)

            self.get_logger().info("Reset complete.")

    
    def call_ha_service(self, domain, service, data):
        url = f"{HA_URL}/api/services/{domain}/{service}"

        headers = {
            "Authorization": f"Bearer {HA_TOKEN}",
            "Content-Type": "application/json",
        }

        try:
            response = requests.post(url, json=data, headers=headers, timeout=5)

            if response.status_code == 200:
                self.get_logger().info(f"HA call {domain}.{service} success")
            else:
                self.get_logger().error(
                    f"HA call failed: {response.status_code} {response.text}"
                )

        except Exception as e:
            self.get_logger().error(f"HA request exception: {e}")

    def selectEspressoViaHA(self):
        self.call_ha_service(
            "select",
            "select_option",
            {
                "entity_id": "select.coffee_maker_selected_program",
                "option": "consumer_products_coffee_maker_program_beverage_espresso"
            },
        )

    
    """ matches
        curl -X POST \
        -H "Authorization: Bearer $HA_TOKEN" \
        -H "Content-Type: application/json" \
        -d '{"entity_id": "switch.coffee_maker_power"}' \
        $HA_URL/api/services/switch/turn_on"""
    def startBrewingViaHA(self):
        """Turn on the coffee maker via Home Assistant."""
        self.call_ha_service(
            "switch", "turn_on",
            {
                "entity_id": "switch.coffee_maker_power"  # must match HA entity
            },
        )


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


def return_to_home(node):
    home_pos = HOME_POS
    node.get_logger().info("Returning home...")
    node.move_arm(home_pos, duration_sec=20)
    node.get_logger().info("Returned to home!")

def start_node(node):
    node.get_logger().info("Waiting for action servers to come online...")
    node.arm_client.wait_for_server()
    node.gripper_client.wait_for_server()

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

def spice_1_loop(node):
    spice_1_pos = [-0.006556702603774944, 0.43368889259008336, -0.3345707972177827, -0.08215958489337982, -0.7933998972087002, -1.5451282475764945] 
    spice_1_pos_lift = [-0.02845054992531626, 0.21955309750549085, -1.0655850806269402, -0.10439058840892645, -0.4008803125674474, -1.468118150966892]
    spice_1_pos_end = [-0.5692757167186846, 0.18417068880259113, -0.6973812220025479, -0.17549379372073393, -0.581396295471853, -1.467787386359504]
    spice_1_pos_end_raise = [-0.5979323953123723, -0.004968925961870596, -1.3848027541604164, -0.2509885516700816, -0.2933013877014785, -1.3743216173743003]

     # --- Move to spice 1 Position ---
    node.get_logger().info("Moving to approach position...")
    node.move_arm(spice_1_pos, duration_sec=8)

    # --- Close Gripper ---
    close_gripper(node, 0.65)

    # --- Lift spice 1 up ---
    node.get_logger().info("Lifting spice...")
    node.move_arm(spice_1_pos_lift, duration_sec=8)

    # --- Return spice 1 ---
    node.get_logger().info("Returning spice...")
    node.move_arm(spice_1_pos_end, duration_sec=8)

    # --- Open Gripper ---
    open_gripper(node)

    # --- Lift before return ---
    node.get_logger().info("Raising arm to return home...")
    node.move_arm(spice_1_pos_end_raise, duration_sec=8)

    node.get_logger().info("Return sequence spice 1 done!")

def spice_2_loop(node):
    spice_2_pos = [0.21604052118573083, 0.08232354407036693, -0.4368585536299818, 0.07894411748273249, -1.2129122173945603, -1.6521090264616314] 
    spice_2_pos_lift = [0.22525039802549734, -0.1762549251602783, -1.115430934117736, 0.06526843990647173, -0.7275106286790498, -1.6365790688809438]
    spice_2_pos_end = [-0.31819501967488595, 0.035988311140406334, -0.8085394353735822, -1.1460807224712397, -1.080855113685237, -0.8563026968919356]
    spice_2_pos_end_raise = [-0.2218700809433738, 0.027828481267755226, -1.4618554613474615, -1.3928257932603891, -1.2704567369645563, -0.21838133991537045]

    # --- Move to spice 2 Position ---
    node.get_logger().info("Moving to approach position...")
    node.move_arm(spice_2_pos, duration_sec=8)

    # --- Close Gripper ---
    close_gripper(node, 0.65)

    # --- Lift spice 2 up ---
    node.get_logger().info("Lifting spice...")
    node.move_arm(spice_2_pos_lift, duration_sec=8)

    # --- Return spice 2 ---
    node.get_logger().info("Returning spice...")
    node.move_arm(spice_2_pos_end, duration_sec=8)

    # --- Open Gripper ---
    open_gripper(node)

    # --- Lift before return ---
    node.get_logger().info("Raising arm to return home...")
    node.move_arm(spice_2_pos_end_raise, duration_sec=8)

    node.get_logger().info("Return sequence spice 2 done!")


def spice_3_loop(node):
    spice_3_pos = [-0.18167232744971695, -0.1937204682212359, -0.7336082023108954, -0.28588341880117163, -1.067324657450981, -1.459641841849387] 
    spice_3_pos_lift = [-0.19710747649559934, -0.5133338874926974, -1.5316441303452057, -0.4445961018610989, -0.5970503563593388, -1.1603675164550795]
    # spice_3_pos_end = [-0.4448022305294703, -0.14405091599460462, -0.6351010693821726, -0.9870804180135844, -1.3188660813633621, -1.2040918278642172]
    spice_3_pos_end = [-0.44490609381198354, -0.1441510508515913, -0.6347015952186608, -1.0094610911823931, -1.270071111238713, -1.1905975906207864]
    spice_3_pos_end_raise = [-0.8625153190828732, -0.5606167147503998, -1.633857318246883, -0.7738698716707129, -0.6407911793672358, -0.95787779139643]

    # --- Move to spice 3 Position ---
    node.get_logger().info("Moving to approach position...")
    node.move_arm(spice_3_pos, duration_sec=8)

    # --- Close Gripper ---
    close_gripper(node, 0.65)

    # --- Lift spice 3 up ---
    node.get_logger().info("Lifting spice...")
    node.move_arm(spice_3_pos_lift, duration_sec=8)

    # --- Return spice 3 ---
    node.get_logger().info("Returning spice...")
    node.move_arm(spice_3_pos_end, duration_sec=8)

    # --- Open Gripper ---
    open_gripper(node)

    # --- Lift before return ---
    node.get_logger().info("Raising arm to return home...")
    node.move_arm(spice_3_pos_end_raise, duration_sec=8)

    node.get_logger().info("Return sequence spice 3 done!")

def coffee_brewing(node):
    coffee_pos = [-0.31819501967488595, 0.035988311140406334, -0.8085394353735822, -1.1460807224712397, -1.080855113685237, -0.8563026968919356] 
    coffee_pos_end = [1.4325102224539326, 0.2363231726925311, -0.8455152965804613, 0.24020692708922092, -0.3120937176175138, -1.7652230653372216] 
    # coffee_pos_lift = [0.22525039802549734, -0.1762549251602783, -1.115430934117736, 0.06526843990647173, -0.7275106286790498, -1.6365790688809438]

    # --- Move to spice 3 Position ---
    node.get_logger().info("Moving to approach position...")
    node.move_arm(coffee_pos, duration_sec=10)

    # --- Close Gripper ---
    close_gripper(node, 0.5)

    # # --- Lift spice 3 up ---
    # node.get_logger().info("Lifting spice...")
    # node.move_arm(coffee_pos_lift, duration_sec=10)

    # --- Return spice 3 ---
    node.get_logger().info("Returning spice...")
    node.move_arm(coffee_pos_end, duration_sec=10)

    # --- Open Gripper ---
    open_gripper(node)

    # # --- Lift before return ---
    # node.get_logger().info("Raising arm to return home...")
    # node.move_arm(spice_3_pos_end_raise, duration_sec=10)

    node.get_logger().info("Return sequence spice 3 done!")

    # node.get_logger().info("Selecting espresso program via HA...")
    # node.selectEspressoViaHA()
    # node.get_logger().info("Starting brewing via HA...")
    # node.startBrewingViaHA()

def main(args=None):
    # Initialization
    rclpy.init(args=args)
    node = HardcodedSequenceNode()
    start_node(node)

    # Make sure it always starts at home
    return_to_home(node)
    open_gripper(node)

    # Spice 1 loop
    spice_3_loop(node)
    return_to_home(node)

    # Spice 2 loop
    spice_2_loop(node)
    return_to_home(node)

    # Spice 3 loop
    spice_1_loop(node)
    return_to_home(node)

    # coffee_brewing(node)
    
    # Close node after everything
    end_node(node)
    

if __name__ == '__main__':
    main()