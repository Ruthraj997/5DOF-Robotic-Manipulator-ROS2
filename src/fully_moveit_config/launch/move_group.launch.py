from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetParameter
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_move_group_launch


def generate_launch_description():
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="true",
        description="Use simulation clock (/clock) when running with Gazebo",
    )

    moveit_config = MoveItConfigsBuilder(
        "fully_manipulator", package_name="fully_moveit_config"
    ).to_moveit_configs()

    move_group_ld = generate_move_group_launch(moveit_config)

    return LaunchDescription(
        [
            use_sim_time_arg,
            GroupAction(
                actions=[
                    SetParameter(
                        name="use_sim_time",
                        value=LaunchConfiguration("use_sim_time"),
                    ),
                    *move_group_ld.entities,
                ]
            ),
        ]
    )
