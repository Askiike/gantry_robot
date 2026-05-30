import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def _launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory('railway_with_fasteren_2')
    scene_file = os.path.join(pkg_share, 'urdf', 'scenes', 'mycar_gantry_entity.xacro')
    controller_config = os.path.join(pkg_share, 'config', 'simulation_controllers.yaml')

    mappings = {
        'controller_config': controller_config,
        'package_path': pkg_share,
    }

    robot_description = xacro.process_file(scene_file, mappings=mappings).toxml()
    rviz_config = LaunchConfiguration('rviz_config')

    return [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_config],
            output='screen',
        ),
    ]


def generate_launch_description():
    pkg_share = get_package_share_directory('railway_with_fasteren_2')

    return LaunchDescription([
        DeclareLaunchArgument('rviz_config', default_value=os.path.join(pkg_share, 'rviz', 'view.rviz')),
        OpaqueFunction(function=_launch_setup),
    ])
