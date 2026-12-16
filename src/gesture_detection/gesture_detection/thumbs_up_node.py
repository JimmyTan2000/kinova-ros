import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from cv_bridge import CvBridge
import cv2
import mediapipe as mp
import math


class ThumbsUpNode(Node):

    def __init__(self):
        super().__init__('thumbs_up_node')

        # --- PARAMETERS ---
        self.declare_parameter('camera_topic', '/camera/color/image_raw')
        topic = self.get_parameter('camera_topic').value

        self.bridge = CvBridge()

        # MediaPipe Hands (slightly more sensitive)
        self.mp_hands = mp.solutions.hands
        self.hands = self.mp_hands.Hands(
            static_image_mode=False,
            max_num_hands=1,
            min_detection_confidence=0.5,
            min_tracking_confidence=0.5
        )

        # Smoothing
        self.consecutive_frames = 0
        self.required_frames = 3   # prevents flickering

        # ROS interfaces
        self.sub = self.create_subscription(
            Image,
            topic,
            self.image_cb,
            10
        )

        self.pub = self.create_publisher(
            Bool,
            '/kitchen/thumbs_up_detected',
            10
        )

        self.get_logger().info(f"Thumbs-up node listening on {topic}")

    # --------------------------------------------------
    # Utility: Euclidean distance between landmarks
    # --------------------------------------------------
    def distance(self, a, b):
        return math.sqrt((a.x - b.x)**2 + (a.y - b.y)**2)

    # --------------------------------------------------
    # Robust thumbs-up detection
    # --------------------------------------------------
    def is_thumbs_up(self, landmarks):

        mp_hands = self.mp_hands

        wrist = landmarks[mp_hands.HandLandmark.WRIST]

        thumb_tip = landmarks[mp_hands.HandLandmark.THUMB_TIP]
        thumb_mcp = landmarks[mp_hands.HandLandmark.THUMB_MCP]

        index_tip  = landmarks[mp_hands.HandLandmark.INDEX_FINGER_TIP]
        middle_tip = landmarks[mp_hands.HandLandmark.MIDDLE_FINGER_TIP]
        ring_tip   = landmarks[mp_hands.HandLandmark.RING_FINGER_TIP]
        pinky_tip  = landmarks[mp_hands.HandLandmark.PINKY_TIP]

        # --- Normalize relative to palm size ---
        palm_size = self.distance(wrist, thumb_mcp)
        if palm_size == 0:
            return False

        # --- Thumb must be extended far from wrist ---
        thumb_extended = self.distance(thumb_tip, wrist) > palm_size * 1.2

        # --- Other fingers should be folded (close to palm) ---
        fingers_folded = (
            self.distance(index_tip, wrist)  < palm_size * 1.1 and
            self.distance(middle_tip, wrist) < palm_size * 1.1 and
            self.distance(ring_tip, wrist)   < palm_size * 1.1 and
            self.distance(pinky_tip, wrist)  < palm_size * 1.1
        )

        # --- Thumb direction: mostly vertical and pointing up ---
        thumb_vector_x = thumb_tip.x - wrist.x
        thumb_vector_y = thumb_tip.y - wrist.y

        vertical_motion = abs(thumb_vector_y) > abs(thumb_vector_x)
        pointing_up = thumb_vector_y < 0  # image y-axis increases downward

        direction_ok = vertical_motion and pointing_up

        return thumb_extended and fingers_folded and direction_ok

    # --------------------------------------------------
    # Image callback
    # --------------------------------------------------
    def image_cb(self, msg):

        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)

        results = self.hands.process(rgb)

        detected = False

        if results.multi_hand_landmarks:
            for hand_landmarks in results.multi_hand_landmarks:
                if self.is_thumbs_up(hand_landmarks.landmark):
                    detected = True
                    break

        # --- Smoothing ---
        if detected:
            self.consecutive_frames += 1
        else:
            self.consecutive_frames = 0

        final_detected = self.consecutive_frames >= self.required_frames

        msg_out = Bool()
        msg_out.data = final_detected
        self.pub.publish(msg_out)

        if final_detected:
            self.get_logger().info("Thumbs up detected!")

# --------------------------------------------------
# Main
# --------------------------------------------------
def main(args=None):
    rclpy.init(args=args)
    node = ThumbsUpNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()