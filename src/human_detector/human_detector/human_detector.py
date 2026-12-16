import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from cv_bridge import CvBridge
from ultralytics import YOLO
import cv2

class HumanDetector(Node):
    def __init__(self):
        super().__init__('human_detector')
        
        # --- CONFIGURATION ---
        self.declare_parameter('camera_topic', '/rgb/image_raw')
        self.declare_parameter('show_debug_window', True) # Set False on real robot
        
        topic = self.get_parameter('camera_topic').value
        self.show_debug = self.get_parameter('show_debug_window').value
        
        self.bridge = CvBridge()
        self.model = YOLO('yolov8n.pt') 
        
        self.sub = self.create_subscription(Image, topic, self.image_cb, 10)
        self.pub_safety = self.create_publisher(Bool, '/kitchen/human_present', 10)
        
        self.get_logger().info(f"Human Detector Running. Threshold: 0.6")

    def image_cb(self, msg):
        try:
            # 1. Convert ROS -> OpenCV
            img = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            
            # 2. Run YOLO with STRICTER settings
            # conf=0.6 : Ignore anything less than 60% confident
            # classes=[0] : Only look for Class 0 (Person). Ignore cats, bottles, etc.
            results = self.model(img, verbose=False, conf=0.6, classes=[0])
            
            human_detected = False
            
            # 3. Check results
            for r in results:
                if len(r.boxes) > 0:
                    human_detected = True
                    break
            
            # 4. Publish Status
            out = Bool()
            out.data = human_detected
            self.pub_safety.publish(out)

            # 5. Visual Debugging (Pop up a window)
            if self.show_debug:
                # This draws the bounding boxes on the image for you
                annotated_frame = results[0].plot()
                
                # Add text status
                color = (0, 0, 255) if human_detected else (0, 255, 0)
                text = "HUMAN DETECTED" if human_detected else "SAFE"
                cv2.putText(annotated_frame, text, (10, 50), 
                           cv2.FONT_HERSHEY_SIMPLEX, 1, color, 2)
                
                cv2.imshow("YOLO Debug", annotated_frame)
                cv2.waitKey(1)

            if human_detected:
                # Log only once per second to avoid spamming
                self.get_logger().warn("Human Detected!", throttle_duration_sec=1.0)

        except Exception as e:
            self.get_logger().error(f"CV Error: {e}")

def main():
    rclpy.init()
    node = HumanDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()