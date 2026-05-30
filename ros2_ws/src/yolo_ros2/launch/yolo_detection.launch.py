from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # Node(
        #     package='yolo_ros2',
        #     executable='camera_publisher',
        #     name='camera_publisher',
        #     output='screen'
        # ),
        Node(
            package='yolo_ros2',

            # executable='yolo_detector',
            # name='yolo_detector',

            # executable='yolo_detector_speed',       #速度检测对应
            # name='yolo_detector_speed',

            # executable='yolo_detector_location',       #运动至图像中心
            # name='yolo_detector_location',

            executable='yolo_detector_location_1',       #运动至图像中心
            name='yolo_detector_location_1',

            # executable='yolo_detector_depth',       #新增深度信息
            # name='yolo_detector_depth',

            # executable='my_detector',       #新增深度信息
            # name='my_detector',



            output='screen',
            parameters=[{
                'model_path': '~/下载/best.pt',  # 支持 ~ 路径展开
                'conf_threshold': 0.5  # 置信度阈值
            }]
        )
    ])