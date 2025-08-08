# cone_avoidance.launch.py
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        # YOLO 검출 노드
        Node(
            package='yolov8_inference',
            executable='yolo_node',
            name='yolo_node',
            output='screen',
            parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}]
        ),
        # 콘 회피 계획 및 제어 노드
        Node(
            package='yolov8_inference',
            executable='cone_path',
            name='cone_path_planner',
            output='screen',
            parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}]
        ),
    ])