from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz",
        default_value="true",
        description="Launch RViz2 with MotionPlanning plugin",
    )
    headless_arg = DeclareLaunchArgument(
        "headless",
        default_value="false",
        description="Run Gazebo server headless without GUI",
    )

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("fully_description"), "launch", "gazebo.launch.py"]
            )
        ),
        launch_arguments={"headless": LaunchConfiguration("headless")}.items(),
    )

    move_group_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("fully_moveit_config"), "launch", "move_group.launch.py"]
            )
        ),
        launch_arguments={"use_sim_time": "true"}.items(),
    )

    rviz_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("fully_moveit_config"), "launch", "moveit_rviz.launch.py"]
            )
        ),
        launch_arguments={"use_sim_time": "true"}.items(),
        condition=IfCondition(LaunchConfiguration("use_rviz")),
    )

    # Delay MoveGroup and RViz slightly so Gazebo, /clock, and controllers are ready
    delayed_moveit = TimerAction(
        period=4.0,
        actions=[move_group_launch, rviz_launch],
    )

    return LaunchDescription(
        [
            use_rviz_arg,
            headless_arg,
            gazebo_launch,
            delayed_moveit,
        ]
    )
