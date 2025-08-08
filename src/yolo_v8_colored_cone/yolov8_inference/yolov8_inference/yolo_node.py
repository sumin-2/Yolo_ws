
# 필요한 패키지들을 임포트합니다.
import rclpy  # ROS 2 파이썬 라이브러리
from rclpy.node import Node  # ROS 2 노드 클래스
from sensor_msgs.msg import Image  # 이미지 메시지 타입
from cv_bridge import CvBridge  # ROS Image ↔ OpenCV 변환 유틸리티
from ultralytics import YOLO  # Ultralytics YOLO 모델 로드용
import cv2  # OpenCV: 컴퓨터 비전 라이브러리
import numpy as np  # 수치 계산 라이브러리 (행렬 연산 등)
from std_msgs.msg import String  # 문자열 메시지 타입
from message_filters import Subscriber, ApproximateTimeSynchronizer  # 복수 토픽 동기화용

class YoloDepthDetector(Node):  # Node 클래스를 상속하여 커스텀 노드 정의
    def __init__(self):
        super().__init__('yolo_depth_detector')  # 노드 이름 설정
        self.bridge = CvBridge()  # CvBridge 인스턴스 생성

        # RGB 이미지 토픽 구독 설정
        rgb_sub = Subscriber(self, Image, '/middle_camera3/image_raw')
        # Depth (깊이) 이미지 토픽 구독 설정
        depth_sub = Subscriber(self, Image, '/middle_native_depth/depth/image_raw')

        # RGB와 Depth 이미지를 시간 동기화
        ts = ApproximateTimeSynchronizer(
            [rgb_sub, depth_sub],  # 구독할 Subscriber 리스트
            queue_size=10,          # 버퍼 크기
            slop=0.1                # 허용 시간 차이 (초)
        )
        ts.registerCallback(self.synced_callback)  # 동기화 콜백 등록

        # 콘 탐지 결과를 퍼블리시할 퍼블리셔 생성
        self.detection_pub = self.create_publisher(String, 'cone_detection', 10)
        # YOLO 모델 로드 (학습된 가중치 경로 지정)
        self.model = YOLO(
            '/home/sumin/Yolo_ws/src/yolo_v8_colored_cone/yolov8_inference/weights/best.pt'
        )

    def synced_callback(self, rgb_msg: Image, depth_msg: Image):
        # 콜백으로 들어온 ROS 이미지 메시지를 OpenCV 이미지로 변환
        frame = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding='bgr8')
        depth_frame = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough')

        # YOLO 모델로 객체(콘) 탐지 수행
        results = self.model(frame)[0]  # 첫 번째 결과만 사용
        detections = []  # 탐지 결과 저장 리스트

        # 각 바운딩 박스별로 처리
        for box in results.boxes:
            # 바운딩 박스 좌표 추출 (x1, y1, x2, y2)
            x1, y1, x2, y2 = box.xyxy[0].cpu().numpy().astype(int)
            # 중앙점 좌표 계산
            cx = (x1 + x2) // 2
            cy = (y1 + y2) // 2
            # 바운딩 박스 면적 계산
            area = abs(x2 - x1) * abs(y2 - y1)

            # 원본 이미지에 박스 그리기 (디버깅용)
            cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)

            # 바운딩 박스 내부 색상 분석 (HSV 기반)
            cropped = frame[y1:y2, x1:x2]
            hsv = cv2.cvtColor(cropped, cv2.COLOR_BGR2HSV)
            color_ranges = {
                'yellow': ([21, 100, 100], [35, 255, 255]),
                'orange': ([0, 30, 30], [20, 255, 255]),
                'blue':   ([85, 30, 30], [135, 255, 255]),
            }
            color_name = 'unknown'
            for name, (low, high) in color_ranges.items():
                # 특정 색상 범위에 해당하는 픽셀 마스크 생성
                mask = cv2.inRange(hsv, np.array(low, np.uint8), np.array(high, np.uint8))
                ratio = cv2.countNonZero(mask) / mask.size  # 색상 비율 계산
                if ratio > 0.1:  # 20% 이상이면 해당 색상으로 판정
                    color_name = name
                    break
            # 이미지 위에 색상 이름 표시
            cv2.putText(
                frame, color_name,
                (x1, y1 - 10), cv2.FONT_HERSHEY_SIMPLEX,
                0.8, (0, 255, 0), 2
            )

            # Depth 이미지에서 중앙 픽셀(거리) 값 추출 (미터 단위 예상)
            depth_value = float(depth_frame[cy, cx])
            # 유효하지 않은 값(NaN 혹은 0 이하) 처리
            if np.isnan(depth_value) or depth_value <= 0.0:
                depth_str = 'inf'
            else:
                depth_str = f"{depth_value:.2f}"  # 소수점 둘째 자리까지 포맷팅

            # 퍼블리시할 메시지 조립: "색상 cx cy area depth"
            part = f"{color_name} {cx} {cy} {area} {depth_str}"
            detections.append(part)

        # 탐지 결과가 있다면 문자열 메시지로 퍼블리시
        if detections:
            msg = String()
            msg.data = ';'.join(detections)
            self.detection_pub.publish(msg)
            print(detections)
            #print(detections)

        # 디버깅을 위한 윈도우 출력 (실시간 확인용)
        cv2.imshow('YOLOv8 + Color + Depth', frame)
        cv2.waitKey(1)


def main(args=None):
    # ROS 초기화
    rclpy.init(args=args)
    # 노드 인스턴스 생성 및 실행
    node = YoloDepthDetector()
    rclpy.spin(node)
    # 종료 및 정리
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()