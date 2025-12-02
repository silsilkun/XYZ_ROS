import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, LaserScan
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge
import cv2

class ArucoMover(Node):
    def __init__(self):
        super().__init__('aruco_follower')

        self.bridge = CvBridge()

        self.aruco_sub = self.create_subscription(
            Image,
            '/camera/color/image_raw',
            self.aruco_callback,
            10
        )
        
        self.distance_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.stop_callback,
            10
        )

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # Aruco detector
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.parameters = cv2.aruco.DetectorParameters()
        self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.parameters)

        self.detect_flag = False  # 장애물 감지 여부

    def aruco_callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        corners, ids, _ = self.detector.detectMarkers(gray)
        twist = Twist()

        if self.detect_flag:
            twist.linear.x = 0.0
            twist.angular.z = 0.0
            self.get_logger().info("Obstacle detected, stopping robot")
        elif ids is not None:
            self.aruco_id = ids[0][0]
            self.get_logger().info(f"Detected Aruco ID: {self.aruco_id}")
            self.detect_flag = False

            if self.aruco_id == 1:
                twist.linear.x = 0.2
            elif self.aruco_id == 2:
                self.detect_flag = False
                twist.linear.x = -0.2
            elif self.aruco_id == 3:
                twist.angular.z = 2.0
        else:
            self.detect_flag = False
            self.aruco_id = 0

        self.cmd_pub.publish(twist)

    def stop_callback(self, msg):
        # valid 값 필터링
        valid = [r for r in msg.ranges if 0.1 < r < float('inf')]

        if not valid:
            self.detect_flag = False

        # 안전하게 슬라이싱 (index 초과 방지)
        start_idx = 200
        end_idx = min(400, len(valid))
        front_ranges = valid[start_idx:end_idx]

        if front_ranges and min(front_ranges) < 0.2:
            if self.aruco_id == 1:
                self.detect_flag = True
                self.get_logger().info(f"Obstacle detected, min range: {min(front_ranges):.2f} m")
        else:
            self.detect_flag = False


def main(args=None):
    rclpy.init(args=args)
    node = ArucoMover()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
