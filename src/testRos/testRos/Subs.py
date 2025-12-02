import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge
import mediapipe as mp
import cv2

class HandFollower(Node):
    def __init__(self):
        super().__init__('hand_follower')

        self.subscription = self.create_subscription(
            Image,
            '/camera/image_raw',   # 카메라 토픽 이름
            self.image_callback,
            10)

        self.cmd_pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.bridge = CvBridge()

        self.mp_hands = mp.solutions.hands
        self.hands = self.mp_hands.Hands(max_num_hands=1)

    def image_callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        frame = cv2.flip(frame, 1)
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        result = self.hands.process(rgb)

        if result.multi_hand_landmarks:
            lm = result.multi_hand_landmarks[0].landmark

            # 가위 조건
            scissor = (
                lm[8].y < lm[6].y and          # index UP
                lm[12].y < lm[10].y and        # middle UP
                lm[16].y > lm[14].y and        # ring DOWN
                lm[20].y > lm[18].y            # pinky DOWN
            )

            # 주먹 조건
            fist = (
                lm[8].y > lm[6].y and
                lm[12].y > lm[10].y and
                lm[16].y > lm[14].y and
                lm[20].y > lm[18].y
            )

            cmd = Twist()

            if scissor:
                cv2.putText(frame, "SCISSOR: FOLLOW", (50, 50), cv2.FONT_HERSHEY_SIMPLEX, 1, (255,0,0), 2)
                error = lm[9].x - 0.5   # 손 중심 vs 화면 중심
                cmd.linear.x = 0.15
                cmd.angular.z = -error * 2.0

            elif fist:
                cv2.putText(frame, "FIST: STOP", (50, 50), cv2.FONT_HERSHEY_SIMPLEX, 1, (0,0,255), 2)
                cmd.linear.x = 0.0
                cmd.angular.z = 0.0

            self.cmd_pub.publish(cmd)

        cv2.imshow("frame", frame)
        cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)
    node = HandFollower()
    rclpy.spin(node)
    node.destroy_node()
    cv2.destroyAllWindows()
    rclpy.shutdown()
