import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def _launch_setup(context, *args, **kwargs):
    package_name = 'railway_with_fasteren_2'
    pkg_share = get_package_share_directory(package_name)

    world = LaunchConfiguration('world').perform(context)
    headless = LaunchConfiguration('headless').perform(context).lower() in ('1', 'true', 'yes', 'on')
    use_rviz = LaunchConfiguration('use_rviz')
    rviz_config = LaunchConfiguration('rviz_config')

    rail_scene_file = os.path.join(pkg_share, 'urdf', 'scenes', 'railway_track_entity.xacro')
    vehicle_scene_file = os.path.join(pkg_share, 'urdf', 'scenes', 'rail_cart_entity.xacro')
    controller_config = os.path.join(pkg_share, 'config', 'simulation_controllers.yaml')

    rail_mappings = {
        'package_path': pkg_share,
    }
    vehicle_mappings = {
        'controller_config': controller_config,
        'package_path': pkg_share,
    }

    rail_description = xacro.process_file(rail_scene_file, mappings=rail_mappings).toxml()
    vehicle_description = xacro.process_file(vehicle_scene_file, mappings=vehicle_mappings).toxml()

    rail_urdf = tempfile.NamedTemporaryFile(mode='w', suffix='_rail.urdf', delete=False)
    rail_urdf.write(rail_description)
    rail_urdf.close()

    vehicle_urdf = tempfile.NamedTemporaryFile(mode='w', suffix='_vehicle.urdf', delete=False)
    vehicle_urdf.write(vehicle_description)
    vehicle_urdf.close()

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': vehicle_description, 'use_sim_time': True}],
    )

    gazebo = ExecuteProcess(
        cmd=[
            'gzserver' if headless else 'gazebo',
            '--verbose',
            '-s', 'libgazebo_ros_init.so',
            '-s', 'libgazebo_ros_factory.so',
            world,
        ],
        output='screen',
    )

    spawn_rail = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-entity', 'railway_track',
            '-file', rail_urdf.name,
        ],
        output='screen',
    )

    spawn_vehicle = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-entity', 'rail_cart',
            '-file', vehicle_urdf.name,
        ],
        output='screen',
    )

    # 等铁轨加载完成后再加载小车，避免小车先落地穿透铁轨
    spawn_vehicle_after_rail = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_rail,
            on_exit=[
                TimerAction(
                    period=1.0,
                    actions=[spawn_vehicle],
                )
            ],
        )
    )

    joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager', '/controller_manager',
            '--switch-timeout', '30',
        ],
        output='screen',
    )

    cart_drive_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'cart_drive_controller',
            '--controller-manager', '/controller_manager',
            '--switch-timeout', '30',
        ],
        output='screen',
    )

    gantry_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'gantry_controller',
            '--controller-manager', '/controller_manager',
            '--switch-timeout', '30',
        ],
        output='screen',
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        output='screen',
        condition=IfCondition(use_rviz),
    )

    return [
        gazebo,
        robot_state_publisher,
        spawn_rail,
        spawn_vehicle_after_rail,
        joint_state_broadcaster,
        cart_drive_controller,
        gantry_controller,
        rviz,
    ]


def generate_launch_description():
    package_name = 'railway_with_fasteren_2'
    pkg_share = get_package_share_directory(package_name)

    ld = LaunchDescription()
    ld.add_action(DeclareLaunchArgument(
        'world',
        default_value=os.path.join(pkg_share, 'urdf', 'worlds', 'railway_with_depth.world'),
        description='Gazebo world file',
    ))
    ld.add_action(DeclareLaunchArgument(
        'headless',
        default_value='false',
        description='Run Gazebo server only, without the GUI client',
    ))
    ld.add_action(DeclareLaunchArgument('use_rviz', default_value='false'))
    ld.add_action(DeclareLaunchArgument(
        'rviz_config',
        default_value=os.path.join(pkg_share, 'rviz', 'view.rviz'),
        description='RViz config file',
    ))
    ld.add_action(OpaqueFunction(function=_launch_setup))
    return ld

