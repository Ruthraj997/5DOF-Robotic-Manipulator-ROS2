from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    gui_arg = DeclareLaunchArgument(
        'gui',
        default_value='false',
        description='Launch Tkinter operator control panel GUI',
    )

    config_file = PathJoinSubstitution(
        [FindPackageShare('fully_manipulation'), 'config', 'manipulation.yaml']
    )

    object_tracker_node = Node(
        package='fully_manipulation',
        executable='object_tracker',
        name='object_tracker',
        output='screen',
        parameters=[config_file],
    )

    pick_and_place_node = Node(
        package='fully_manipulation',
        executable='pick_and_place',
        name='pick_and_place_node',
        output='screen',
        parameters=[config_file],
    )

    control_panel_node = Node(
        package='fully_manipulation',
        executable='control_panel',
        name='manipulator_control_panel',
        output='screen',
        condition=IfCondition(LaunchConfiguration('gui')),
    )

    return LaunchDescription([
        gui_arg,
        object_tracker_node,
        pick_and_place_node,
        control_panel_node,
    ])
