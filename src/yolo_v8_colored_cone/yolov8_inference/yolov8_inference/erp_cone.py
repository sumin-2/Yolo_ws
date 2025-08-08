
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import numpy as np
from std_msgs.msg import String

class AvoidanceNode(Node):
    def __init__(self):
        super().__init__('avoidance_node')  # 👈 추가 필요
        self.latest_scan = None  # 거리 데이터 저장용 변수

        self.width = 800 #640
        self.height = 480

        self.sub = self.create_subscription(String, 'cone_detection', self.cone_callback, 10)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)

    def cone_callback(self, msg):
        try:
            cones = msg.data.split(";")
            selected_cone = None
            max_area = 0

            for cone_str in cones:
                color, cx, cy, area = cone_str.strip().split()
                cx = float(cx)
                cy = float(cy)
                area = int(area)

                # 👉 면적이 가장 큰 콘 선택
                if area > max_area:
                    max_area = area
                    selected_cone = (color, cx, cy, area)

            if selected_cone is None:
                self.get_logger().warn("감지된 콘 없음")
                return

            color, cx, cy, area = selected_cone
            print(f"[선택된 콘] color: {color}, cx: {cx}, area: {area}")

            image_center_x = self.width/2  # 이미지 중심
            offset = cx - image_center_x

            twist = Twist()
            print(f"area{area}")
            if area > 50000:  # 콘이 가까움
                if abs(offset) < 50:
                    twist.linear.x = 0.5
                    twist.angular.z = 1.0
                    self.get_logger().info("가장 큰 중앙 콘 → 우회피")
                elif offset < 0:
                    twist.linear.x = 0.5
                    twist.angular.z = -1.0
                    self.get_logger().info("가장 큰 left쪽 콘 → 좌회피")
                elif offset > 0:
                    twist.linear.x = 0.5
                    twist.angular.z = 1.0
                    self.get_logger().info("가장 큰 right쪽 콘 → 우회피")
            else:
                twist.linear.x = 0.8
                twist.angular.z = 0.0
                self.get_logger().info("가장 큰 콘이 멀리 있음 → 직진")

            self.cmd_pub.publish(twist)

        except Exception as e:
            self.get_logger().error(f"[에러] 콘 데이터 파싱 실패: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = AvoidanceNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Ctrl+C 감지됨. 차량 정지 중...")

        # 차량 정지 Twist 명령 전송
        stop_twist = Twist()
        stop_twist.linear.x = 0.0
        stop_twist.angular.z = 0.0
        node.cmd_pub.publish(stop_twist)
    finally:
        node.destroy_node()
        rclpy.shutdown()
        print("[INFO] 회피 노드 정상 종료됨.")

if __name__ == '__main__':
    main()