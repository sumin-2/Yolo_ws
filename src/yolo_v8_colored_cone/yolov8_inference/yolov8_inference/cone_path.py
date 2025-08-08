#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Twist

class ConeAvoidanceNode(Node):
    def __init__(self):
        super().__init__('cone_avoidance')
        # 파라미터 선언
        self.declare_parameter('image_width', 800)        # yolo_node 영상 너비
        self.declare_parameter('max_speed', 1.0)          # 최대 전진 속도 [m/s]
        self.declare_parameter('min_distance', 1.0)       # 안전 거리 [m]
        self.declare_parameter('turn_distance', 2.7)      # 회전 시작 최대 거리(=center일 때)
        self.declare_parameter('turn_distance_min', 1.9)  # 회전 시작 최소 거리(=프레임 가장자리일 때)
        self.declare_parameter('turn_distance_gamma', 1.0)# 중심 가중 곡률(1=선형, >1면 중심 더 강조)
        self.declare_parameter('turn_gain', 0.524)        # 회전 제어 이득
        self.declare_parameter('speed_gain', 0.5)         # 속도 제어 이득

        # Sub/Pub 설정
        self.sub = self.create_subscription(String, 'cone_detection', self.cone_callback, 10)
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)

    def cone_callback(self, msg: String):
        data = msg.data.strip()
        if not data:
            return

        # "color cx cy area depth;..." 형태 파싱
        cones = []
        for part in data.split(';'):
            part = part.strip()
            if not part:
                continue
            color, cx, cy, area, depth = part.split()
            cones.append({
                'color': color,
                'cx':    float(cx),
                'cy':    float(cy),
                'area':  float(area),
                'depth': float(depth) if depth != 'inf' else float('inf')
            })

        if not cones:
            return

        # 가장 가까운 콘 선택
        nearest = min(cones, key=lambda c: c['depth'])
        dist = nearest['depth']
        cx = nearest['cx']
        color = nearest['color']
        w = self.get_parameter('image_width').value

        # 화면 중심 오프셋 [-1,1], 중심일수록 0
        error_x = (cx - w/2) / (w/2)
        abs_err = min(1.0, max(0.0, abs(error_x)))

        # 동적 회전 시작 거리: 중심일수록 크게(더 멀리서 회전 시작)
        td_max = float(self.get_parameter('turn_distance').value)
        td_min = float(self.get_parameter('turn_distance_min').value)
        gamma  = float(self.get_parameter('turn_distance_gamma').value)
        alpha  = (1.0 - abs_err) ** gamma                  # 중심 1.0, 가장자리 0.0
        dyn_turn_dist = td_min + (td_max - td_min) * alpha # [td_min, td_max]

        turn_gain = float(self.get_parameter('turn_gain').value)

        if dist < dyn_turn_dist:
            # 거리 기반 회전 크기 램프(0~1): dyn_turn_dist에 가까울수록 작고, 가까워질수록 크게
            progress = max(0.0, min(1.0, (dyn_turn_dist - dist) / max(1e-6, dyn_turn_dist)))

            # 색상으로 방향 고정
            if color == 'yellow':
                sign = -1.0  # 우회전(시계)
            elif color == 'blue':
                sign =  1.0  # 좌회전(반시계)
            else:
                sign =  0.0  # 기타 색은 오프셋 기반

            if sign != 0.0:
                # 기본 회전 크기: (0.25~1.0) * turn_gain 범위로 램프업
                base_turn = (0.5 + 0.5 * progress) * turn_gain
                # 선택 보정: 프레임 중심에서 벗어나면 살짝 추가 회전(색 방향 유지)
                bias = 0.2 * abs(error_x) * turn_gain
                angular_z = sign * (base_turn + bias)
            else:
                angular_z = -turn_gain * error_x

            # 회전 중엔 속도 낮춤(원하면 상수 0.2로 고정해도 OK)
            linear_x = 0.5 * (1.0 - 0.5 * progress)
        else:
            # 충분히 멀면 직진만 (기존 거리 기반)
            min_d = float(self.get_parameter('min_distance').value)
            max_speed = float(self.get_parameter('max_speed').value)
            raw_speed = float(self.get_parameter('speed_gain').value) * (dist - min_d)
            linear_x = max(0.0, min(max_speed, raw_speed))
            angular_z = 0.0

        # Twist 메시지 발행
        cmd = Twist()
        cmd.linear.x = float(linear_x)
        cmd.angular.z = float(angular_z)
        self.pub.publish(cmd)

def main():
    rclpy.init()
    node = ConeAvoidanceNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
