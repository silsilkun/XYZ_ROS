import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, LaserScan
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge
import cv2

class ArucoFollower(Node):
    def __init__(self):
        super().__init__('aruco_follower')

        self.bridge = CvBridge()

        self.image_sub = self.create_subscription(
            Image,
            '/camera/color/image_raw',
            self.image_callback,
            10
        )
        self.image_sub2 = self.create_subscription(
            LaserScan,
            '/scan',
            self.cmd_callback,
            10
        )


        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # Aruco dict & params
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.parameters = cv2.aruco.DetectorParameters()

        # Create detector
        self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.parameters)

        self.detect_flag = False

    def image_callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        # Convert to grayscale for better detection
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        # Detect markers on grayscale
        corners, ids, rejected = self.detector.detectMarkers(gray)

        twist = Twist()

        if ids is not None:
            aruco_id = ids[0][0]
            self.get_logger().info(f"Detected Aruco ID: {aruco_id}")

            if aruco_id == 1:
                if self.detect_flag == False:
                    twist.linear.x = 0.2
                elif self.detect_flag == True:
                    twist.linear.x = 0.0
            elif aruco_id == 2:
                twist.linear.x = -0.2
            elif aruco_id == 3:
                twist.angular.z = 2.0

        else:
            twist.linear.x = 0.0
            twist.angular.z = 0.0
            self.detect_flag = False

        self.cmd_pub.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    node = ArucoFollower()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
