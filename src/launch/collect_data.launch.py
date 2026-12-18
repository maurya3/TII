"""Record informative GEM transitions for system identification."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("output_csv", default_value="/tmp/gem_training.csv"),
        DeclareLaunchArgument("duration", default_value="120.0"),
        DeclareLaunchArgument("automatic_commands", default_value="true"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        Node(
            package="gem_learned_mpc",
            executable="data_collector_node",
            name="gem_data_collector",
            output="screen",
            parameters=[{
                "output_csv": LaunchConfiguration("output_csv"),
                "duration": ParameterValue(LaunchConfiguration("duration"), value_type=float),
                "publish_excitation": ParameterValue(
                    LaunchConfiguration("automatic_commands"), value_type=bool
                ),
                "use_sim_time": ParameterValue(
                    LaunchConfiguration("use_sim_time"), value_type=bool
                ),
                "record_period": 0.09,
                # Cover the complete command envelope later available to MPC.
                "maximum_training_speed": 5.555555556,
                "maximum_steering": 0.48,
            }],
        ),
    ])
