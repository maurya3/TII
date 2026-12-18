"""Track a CSV path using the learned-model MPC controller."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare("gem_learned_mpc")
    return LaunchDescription([
        DeclareLaunchArgument(
            "path_csv",
            default_value=PathJoinSubstitution([share, "data", "example_path.csv"]),
        ),
        DeclareLaunchArgument(
            "model_file",
            default_value=PathJoinSubstitution([share, "config", "learned_model.yaml"]),
        ),
        DeclareLaunchArgument("evaluation_csv", default_value="/tmp/mpc_tracking.csv"),
        DeclareLaunchArgument("target_speed", default_value="3.0"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        Node(
            package="gem_learned_mpc",
            executable="mpc_controller_node",
            name="gem_learned_mpc_controller",
            output="screen",
            parameters=[{
                "path_csv": LaunchConfiguration("path_csv"),
                "model_file": LaunchConfiguration("model_file"),
                "evaluation_csv": LaunchConfiguration("evaluation_csv"),
                "target_speed": ParameterValue(
                    LaunchConfiguration("target_speed"), value_type=float
                ),
                "use_sim_time": ParameterValue(
                    LaunchConfiguration("use_sim_time"), value_type=bool
                ),
                "maximum_speed": 5.555555556,
                "maximum_steering": 0.48,
                "control_rate": 10.0,
                "horizon_steps": 25,
                "candidate_count": 800,
                "maximum_lateral_acceleration": 2.5,
                "goal_tolerance": 1.0,
            }],
        ),
    ])
