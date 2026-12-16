import time
import threading
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import Point
from std_msgs.msg import Bool
import os
print("RUNNING FILE:", os.path.abspath(__file__))
# Import YOUR client class
from smart_kitchen.simple_client import InteractiveRelativeClient

# --- SENSOR LISTENER NODE ---
# This node runs in the background just to update variables
class SensorListener(Node):
    def __init__(self):
        super().__init__('sensor_listener')
        self.latest_spice = None
        self.human_detected = False
        self.reset_requested = False
        
        # Subscribers
        self.create_subscription(Bool, '/kitchen/human_present', self.human_cb, 10)
        self.create_subscription(Point, '/kitchen/spice_location_xyz', self.spice_cb, 10)
        self.create_subscription(Bool, '/kitchen/reset', self.reset_cb, 10)

    def reset_cb(self, msg):
        if msg.data:
            self.reset_requested = True

    def human_cb(self, msg):
        self.human_detected = msg.data

    def spice_cb(self, msg):
        # Only update if we don't have a target yet (to avoid jittering)
        # OR you can always update if you want continuous tracking
        self.latest_spice = msg

# --- MAIN CONTROLLER SCRIPT ---
def main(args=None):
    rclpy.init(args=args)
    
    # 1. Start the Sensor Listener in a background thread
    sensor_node = SensorListener()
    executor = MultiThreadedExecutor()
    executor.add_node(sensor_node)
    
    # We run this in a thread so it doesn't block the movement logic
    sensor_thread = threading.Thread(target=executor.spin, daemon=True)
    sensor_thread.start()
    
    # 2. Start Your Movement Client (The Muscle)
    # We pass 'args=None' because rclpy is already inited
    robot = InteractiveRelativeClient() 
    
    print("--- KITCHEN CONTROLLER STARTED ---")
    print("Waiting for Safety Check...")
    time.sleep(2.0) # Warmup

    # 3. Initial Setup
    robot.move_to_home()
    robot.control_gripper("open")

    # 4. THE AUTOMATION LOOP (Replaces your 'while True' input loop)
    try:
        while rclpy.ok():
        # --- PHASE 0: CHECK FOR RESET ---
            if sensor_node.reset_requested:
                print("\n[RESET TRIGGERED]")

                robot.stop_motion()
                robot.move_to_home()

                sensor_node.latest_spice = None
                sensor_node.reset_requested = False

                print("[RESET COMPLETE]\n")
                continue
            
            # --- PHASE 1: SAFETY CHECK ---
            if sensor_node.human_detected:
                print("[!] HUMAN DETECTED - PAUSING")
                time.sleep(1.0)
                continue # Skip the rest of the loop
            
            # --- PHASE 2: LOOK FOR TARGET ---
            target = sensor_node.latest_spice
            
            if target:
                print(f"[+] Target Confirmed: x={target.x:.2f}, y={target.y:.2f}, z={target.z:.2f}")
                
                # --- PHASE 3: EXECUTE PICK SEQUENCE ---
                # A. Move to Target
                # Note: We use your send_relative_goal which handles the transform!
                success = robot.send_relative_goal(target.x, target.y, target.z)
                
                # if success:
                #     # B. Grab
                #     robot.control_gripper("close")
                #     time.sleep(1.0) # Ensure secure grip
                    
                #     # C. Return Home (Carrying the object)
                #     robot.move_to_home()
                    
                #     # D. Drop it (Optional - demo loop)
                #     print("Mission Complete. Dropping object in 5s...")
                #     time.sleep(5.0)
                #     robot.control_gripper("open")
                    
                #     # Reset target so we don't grab the same ghost immediately
                #     sensor_node.latest_spice = None
                #     print("Waiting for next object...")

                if success:
                    # 1. Grab
                    print("Grabbing spice...")
                    robot.control_gripper("close")
                    time.sleep(1.0) 
                    
                    # 2. Lift up 2cm (Retreat)
                    # Logic: +Z is towards floor. -Z is towards ceiling.
                    # We want -0.02m.
                    # Math: Target(-0.02) + ClientOffset(0.05) = Input(0.03)
                    print("Lifting 2cm...")
                    robot.send_relative_goal(0.0, 0.02, 0.00)
                    time.sleep(1.0)

                    # 3. Move 10cm "Room Right"
                    # Because the robot is upside down (ceiling mount), 
                    # its internal "Right" (+X) points to Room Left.
                    # We use NEGATIVE X (-0.10) to move Room Right.
                    print("Moving 'Room Right' 10cm...")
                    robot.send_relative_goal(-0.2, 0.0, 0.0) # Z=0.05 maintains height
                    time.sleep(1.0)

                    # 4. Lower 2cm (Advance)
                    # Logic: We want +0.02m (towards floor).
                    # Math: Target(0.02) + ClientOffset(0.05) = Input(0.07)
                    print("Lowering 2cm...")
                    robot.send_relative_goal(0.0, -0.02, 0.0)
                    time.sleep(1.0)

                    # 5. Drop
                    print("Releasing...")
                    robot.control_gripper("open")
                    time.sleep(1.0)

                    # 6. Return Home
                    print("Going Home...")
                    robot.move_to_home()
                    
                    # Reset target to avoid re-grabbing the same ghost detection
                    sensor_node.latest_spice = None
                    print("Waiting for next object...")
                    
                else:
                    print("[-] Failed to reach target. Retrying...")
                    robot.move_to_home()
            
            else:
                print("Waiting for spice...", end='\r')
            
            # Slow down the loop slightly
            time.sleep(0.5)

    except KeyboardInterrupt:
        print("\nStopping...")
    finally:
        robot.destroy_node()
        sensor_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()