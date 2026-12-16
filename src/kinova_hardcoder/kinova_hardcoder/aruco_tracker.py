import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
# --- CHANGED: Point to PointStamped ---
from geometry_msgs.msg import PointStamped 
from cv_bridge import CvBridge
import cv2
import cv2.aruco as aruco 
import numpy as np

class ArucoTracker(Node):
    def __init__(self):
        super().__init__('aruco_tracker')
        
        self.declare_parameter('camera_topic', '/image_raw')
        self.declare_parameter('info_topic', '/camera_info')
        
        img_topic = self.get_parameter('camera_topic').value
        info_topic = self.get_parameter('info_topic').value

        self.create_subscription(Image, img_topic, self.img_cb, 10)
        self.create_subscription(CameraInfo, info_topic, self.info_cb, 10)
        
        # --- CHANGED: Publisher now uses PointStamped ---
        self.pub_point = self.create_publisher(PointStamped, '/kitchen/spice_location_xyz', 10)
        
        self.bridge = CvBridge()
        
        self.aruco_dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        try:
            self.aruco_params = cv2.aruco.DetectorParameters_create()
        except AttributeError:
            self.aruco_params = cv2.aruco.DetectorParameters()

        self.camera_matrix = None
        self.dist_coeffs = None
        
        self.get_logger().info(f"Tracker Started. Expecting 30mm 4x4 Tags.")

    def info_cb(self, msg):
        if self.camera_matrix is None:
            self.camera_matrix = np.array(msg.k, dtype=np.float32).reshape((3, 3))
            self.dist_coeffs = np.array(msg.d, dtype=np.float32)
            self.get_logger().info("Intrinsics Loaded.")

    def img_cb(self, msg):
        if self.camera_matrix is None: return

        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            gray = cv2.cvtColor(cv_img, cv2.COLOR_BGR2GRAY)
            
            corners, ids, _ = cv2.aruco.detectMarkers(
                gray, 
                self.aruco_dictionary, 
                parameters=self.aruco_params
            )

            # --- CHANGED: Loop through all detected IDs and publish them ---
            if ids is not None and len(ids) > 0:
                rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(
                    corners, 
                    0.03, 
                    self.camera_matrix, 
                    self.dist_coeffs
                )
                
                # zip allows us to iterate through the IDs and their matching coordinates together
                for marker_id, tvec in zip(ids.flatten(), tvecs):
                    point_stamped = PointStamped()
                    
                    # Hack: Store the ID as a string in the frame_id
                    point_stamped.header.frame_id = str(marker_id)
                    point_stamped.header.stamp = self.get_clock().now().to_msg()
                    
                    # Extract XYZ
                    point_stamped.point.x = float(tvec[0][0])
                    point_stamped.point.y = float(tvec[0][1])
                    point_stamped.point.z = float(tvec[0][2])
                    
                    self.pub_point.publish(point_stamped)
                
        except Exception as e:
            self.get_logger().error(f"Tracker Error: {e}")

def main():
    rclpy.init()
    rclpy.spin(ArucoTracker())
    rclpy.shutdown()