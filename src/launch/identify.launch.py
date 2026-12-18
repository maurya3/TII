"""Fit and validate the learned GEM dynamics model."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_model = PathJoinSubstitution([
        FindPackageShare("gem_learned_mpc"), "config", "learned_model.yaml"
    ])
    return LaunchDescription([
        DeclareLaunchArgument("input_csv", default_value="/tmp/gem_training.csv"),
        DeclareLaunchArgument("model_file", default_value=default_model),
        DeclareLaunchArgument("validation_csv", default_value="/tmp/model_validation.csv"),
        Node(
            package="gem_learned_mpc",
            executable="system_identifier_node",
            name="gem_system_identifier",
            output="screen",
            parameters=[{
                "input_csv": LaunchConfiguration("input_csv"),
                "model_file": LaunchConfiguration("model_file"),
                "validation_csv": LaunchConfiguration("validation_csv"),
                "training_fraction": 0.8,
            }],
        ),
    ])
