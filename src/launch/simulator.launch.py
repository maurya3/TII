"""Launch the GEM simulator reliably on ROS 2 Jazzy / Gazebo Harmonic.

Gazebo normally starts its server (the physics simulation) and GUI through one
command. On some Harmonic installations that combined command starts the GUI
but never starts the server. The symptom is an endless message saying
"Requesting list of world names".

This launch file deliberately starts the server and GUI as two processes. The
server owns the world and physics; the GUI is only a viewer for that server.
"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Build and return all processes needed by the simulator."""

    world_name = LaunchConfiguration("world_name")
    x = LaunchConfiguration("x")
    y = LaunchConfiguration("y")
    yaw = LaunchConfiguration("yaw")
    start_rviz = LaunchConfiguration("start_rviz")
    start_gazebo_gui = LaunchConfiguration("start_gazebo_gui")

    gazebo_models = PathJoinSubstitution(
        [FindPackageShare("gem_gazebo"), "models"]
    )
    world_path = PathJoinSubstitution(
        [FindPackageShare("gem_gazebo"), "worlds", world_name]
    )
    ros_gz_launch = PathJoinSubstitution(
        [FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"]
    )

    # Start physics first. The important flag is -s (server only). This is the
    # process that creates /gazebo/worlds and lets the car be spawned.
    gazebo_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(ros_gz_launch),
        launch_arguments={
            "gz_args": ["-s -r -v2 ", world_path],
            "gz_version": "8",
            "on_exit_shutdown": "true",
        }.items(),
    )

    # Start only the visual window (-g). A short delay gives the server time
    # to load the track before the window asks for world information.
    gazebo_gui = TimerAction(
        period=2.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(ros_gz_launch),
                launch_arguments={
                    "gz_args": "-g -v2",
                    "gz_version": "8",
                    "on_exit_shutdown": "false",
                }.items(),
                condition=IfCondition(start_gazebo_gui),
            )
        ],
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="bridge_node",
        name="gz_bridge",
        parameters=[{
            "config_file": PathJoinSubstitution(
                [FindPackageShare("gem_gazebo"), "config", "gz_bridge.yaml"]
            )
        }],
        output="screen",
    )
    # This publishes robot_description, inserts the car, loads ros2_control,
    # and starts the steering and wheel controllers.
    vehicle = TimerAction(
        period=4.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([
                        FindPackageShare("gem_gazebo"),
                        "launch",
                        "gem_vehicle.launch.py",
                    ])
                ),
                launch_arguments={
                    "x": x,
                    "y": y,
                    "yaw": yaw,
                    "use_sim_time": "true",
                }.items(),
            )
        ],
    )

    world_to_odom = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="world_to_odom",
        arguments=[
            "--x", "0", "--y", "0", "--z", "0",
            "--yaw", "0", "--pitch", "0", "--roll", "0",
            "--frame-id", "world", "--child-frame-id", "odom",
        ],
        parameters=[{"use_sim_time": True}],
    )
    odom_to_tf = Node(
        package="gem_gazebo",
        executable="odom_to_tf.py",
        name="odom_to_tf",
        parameters=[{"use_sim_time": True}],
        output="screen",
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=[
            "-d",
            PathJoinSubstitution([
                FindPackageShare("gem_launch"), "config_rviz", "gem_ros2.rviz"
            ]),
        ],
        parameters=[{"use_sim_time": True}],
        output="screen",
        condition=IfCondition(start_rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument("world_name", default_value="smaller_track.world"),
        DeclareLaunchArgument("x", default_value="0.0"),
        DeclareLaunchArgument("y", default_value="-3.0"),
        DeclareLaunchArgument("yaw", default_value="0.0"),
        DeclareLaunchArgument("start_rviz", default_value="true"),
        DeclareLaunchArgument("start_gazebo_gui", default_value="true"),
        # Keep Gazebo Transport on this machine. Without this, a laptop with
        # Wi-Fi plus VPN / virtual adapters may choose an interface on which
        # the server, GUI, and model-spawner cannot discover one another.
        SetEnvironmentVariable("GZ_IP", "127.0.0.1"),
        # Use a private discovery namespace. This prevents stale or unrelated
        # Gazebo sessions on the same computer from supplying a second /clock
        # or receiving this launch file's model-spawn request.
        SetEnvironmentVariable("GZ_PARTITION", "gem_learned_mpc"),
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", gazebo_models),
        SetEnvironmentVariable("GZ_SIM_VERSION", "8"),
        gazebo_server,
        gazebo_gui,
        bridge,
        world_to_odom,
        odom_to_tf,
        vehicle,
        rviz,
    ])
