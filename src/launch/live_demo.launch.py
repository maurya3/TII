"""Run Gazebo, learned-model MPC, and a preconfigured RViz view together."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Create the complete live assignment demonstration."""

    package_share = FindPackageShare("gem_learned_mpc")
    simulator_launch = PathJoinSubstitution(
        [package_share, "launch", "simulator.launch.py"]
    )
    controller_launch = PathJoinSubstitution(
        [package_share, "launch", "track_path.launch.py"]
    )

    simulator = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(simulator_launch),
        launch_arguments={
            "world_name": LaunchConfiguration("world_name"),
            "x": "0.0",
            "y": "-3.0",
            "yaw": "0.0",
            # Use the assignment-specific RViz process below.
            "start_rviz": "false",
            "start_gazebo_gui": "true",
        }.items(),
    )

    # Gazebo starts its server, GUI, and vehicle in stages. RViz can start
    # before the controller, while the controller waits until the car has
    # spawned and odometry is available.
    rviz = TimerAction(
        period=5.0,
        actions=[
            Node(
                package="rviz2",
                executable="rviz2",
                name="gem_mpc_rviz",
                arguments=[
                    "-d",
                    PathJoinSubstitution(
                        [package_share, "config", "mpc_visualization.rviz"]
                    ),
                ],
                parameters=[{"use_sim_time": True}],
                output="screen",
            )
        ],
    )

    controller = TimerAction(
        period=8.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(controller_launch),
                launch_arguments={
                    "path_csv": LaunchConfiguration("path_csv"),
                    "model_file": LaunchConfiguration("model_file"),
                    "evaluation_csv": LaunchConfiguration("evaluation_csv"),
                    "target_speed": LaunchConfiguration("target_speed"),
                    "use_sim_time": "true",
                }.items(),
            )
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument("world_name", default_value="smaller_track.world"),
        DeclareLaunchArgument(
            "path_csv",
            default_value=PathJoinSubstitution(
                [package_share, "data", "example_path.csv"]
            ),
        ),
        DeclareLaunchArgument(
            "model_file",
            default_value=PathJoinSubstitution(
                [package_share, "config", "learned_model.yaml"]
            ),
        ),
        DeclareLaunchArgument(
            "evaluation_csv", default_value="/tmp/mpc_tracking.csv"
        ),
        DeclareLaunchArgument("target_speed", default_value="3.0"),
        simulator,
        rviz,
        controller,
    ])
