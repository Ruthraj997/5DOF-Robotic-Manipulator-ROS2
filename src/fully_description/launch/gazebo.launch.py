import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare('fully_description')
    ros_gz_sim_share = FindPackageShare('ros_gz_sim')
    pkg_share_dir = get_package_share_directory('fully_description')
    ws_models_dir = os.path.abspath(os.path.join(pkg_share_dir, '..', '..', '..', '..', 'models'))
    cube_sdf_path = os.path.join(ws_models_dir, 'test_cube', 'model.sdf')
    if not os.path.exists(cube_sdf_path):
        cube_sdf_path = os.path.expanduser('~/arm_ws/models/test_cube/model.sdf')

    headless_arg = DeclareLaunchArgument(
        'headless',
        default_value='false',
        description='Run Gazebo server headless (-s) without GUI',
    )
    spawn_cube_arg = DeclareLaunchArgument(
        'spawn_cube',
        default_value='true',
        description='Spawn test_cube in Gazebo if true',
    )
    cube_x_arg = DeclareLaunchArgument('cube_x', default_value='0.22')
    cube_y_arg = DeclareLaunchArgument('cube_y', default_value='0.0')
    cube_z_arg = DeclareLaunchArgument('cube_z', default_value='0.02')

    set_gz_resource_path = AppendEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=os.path.dirname(pkg_share_dir),
    )

    default_model_path = PathJoinSubstitution([pkg_share, 'urdf', 'robot.urdf.xacro'])

    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name='xacro')]),
            ' ',
            default_model_path,
        ]
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': ParameterValue(robot_description_content, value_type=str),
            'use_sim_time': True,
        }],
    )

    gz_args = PythonExpression([
        "'-s -r -v 4 empty.sdf' if '",
        LaunchConfiguration('headless'),
        "'.lower() == 'true' else '-r -v 4 empty.sdf'",
    ])

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([ros_gz_sim_share, 'launch', 'gz_sim.launch.py'])
        ),
        launch_arguments={'gz_args': gz_args}.items(),
    )

    gz_bridge_config = PathJoinSubstitution([pkg_share, 'config', 'gz_bridge.yaml'])

    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': gz_bridge_config}],
        output='screen',
    )

    gripper_mimic_bridge = Node(
        package='fully_description',
        executable='gripper_mimic_bridge.py',
        name='gripper_mimic_bridge',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    gz_spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'fully_manipulator',
            '-allow_renaming', 'true',
        ],
    )

    gz_spawn_cube = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        condition=IfCondition(LaunchConfiguration('spawn_cube')),
        arguments=[
            '-file', cube_sdf_path,
            '-name', 'test_cube',
            '-x', LaunchConfiguration('cube_x'),
            '-y', LaunchConfiguration('cube_y'),
            '-z', LaunchConfiguration('cube_z'),
        ],
    )

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    arm_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['arm_controller', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    gripper_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['gripper_controller', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    spawn_jsb_after_entity = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=gz_spawn_entity,
            on_exit=[joint_state_broadcaster_spawner],
        )
    )

    spawn_controllers_after_jsb = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[arm_controller_spawner, gripper_controller_spawner],
        )
    )

    return LaunchDescription([
        headless_arg,
        spawn_cube_arg,
        cube_x_arg,
        cube_y_arg,
        cube_z_arg,
        set_gz_resource_path,
        robot_state_publisher_node,
        gz_sim,
        gz_bridge,
        gripper_mimic_bridge,
        gz_spawn_entity,
        gz_spawn_cube,
        spawn_jsb_after_entity,
        spawn_controllers_after_jsb,
    ])
