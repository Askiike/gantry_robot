from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'yolo_ros2'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
         glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jie',
    maintainer_email='jie@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    #tests_require=['pytest'],
    extras_require={
        'test': ['pytest', 'pytest-cov'],  # 测试依赖移到这里
    },
    entry_points={
        'console_scripts': [
            'camera_publisher = yolo_ros2.camera_publisher:main',
            'yolo_detector = yolo_ros2.yolo_detector:main',
            'yolo_detector_speed = yolo_ros2.yolo_detector_speed:main',
            'yolo_detector_location = yolo_ros2.yolo_detector_location:main',
            'yolo_detector_location_1 = yolo_ros2.yolo_detector_location_1:main',
            'yolo_detector_depth = yolo_ros2.yolo_detector_depth:main',
            'yolo_detector_depth_claude = yolo_ros2.yolo_detector_depth_claude:main',
            'yolo_detector_world = yolo_ros2.yolo_detector_world:main',
            'my_detector = yolo_ros2.my_detector:main',
        ],
    },
)
