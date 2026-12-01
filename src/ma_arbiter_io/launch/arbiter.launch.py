"""Start the whole arbitration chain with one command

Usage:
    ros2 launch ma_arbiter_io arbiter.launch.py
    ros2 launch ma_arbiter_io arbiter.launch.py simulate:=true

Note that the launch file cannot reference ma_arbiter_core's yaml directly:
that side is installed by ament_cmake and lands on a different path. Using
IncludeLaunchDescription here is too heavy, so the parameters live in io.yaml
and the core node's parameters are configured separately in core's launch file.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_io = get_package_share_directory("ma_arbiter_io")

    simulate_arg = DeclareLaunchArgument(
        "simulate",
        default_value="false",
        description="when true no microphone is read, only the pipeline runs; for local debugging",
    )

    backend_arg = DeclareLaunchArgument(
        "backend",
        default_value="log",
        description="vibration backend: log only writes logs, robot drives the real motor",
    )

    iface_arg = DeclareLaunchArgument(
        "iface",
        default_value="eth0",
        description="network interface used by the robot backend",
    )

    listener = Node(
        package="ma_arbiter_io",
        executable="multi_lang_listener",
        name="multi_lang_listener",
        parameters=[
            os.path.join(pkg_io, "config", "io.yaml"),
            {"simulate": LaunchConfiguration("simulate")},
        ],
        output="screen",
        emulate_tty=True,
    )

    announcer = Node(
        package="ma_arbiter_io",
        executable="degrade_announcer",
        name="degrade_announcer",
        parameters=[os.path.join(pkg_io, "config", "io.yaml")],
        output="screen",
        emulate_tty=True,
    )

    # Vibration driver. backend defaults to log; switch to the real robot with
    # backend:=robot.
    haptic = Node(
        package="ma_arbiter_io",
        executable="haptic_driver",
        name="haptic_driver",
        parameters=[
            {"backend": LaunchConfiguration("backend")},
            {"iface": LaunchConfiguration("iface")},
        ],
        output="screen",
        emulate_tty=True,
    )

    # The core node is provided by ma_arbiter_core; say so when it is missing
    # rather than failing silently.
    try:
        core_available = bool(get_package_share_directory("ma_arbiter_core"))
    except Exception:
        core_available = False

    nodes = [listener, announcer, haptic]

    if core_available:
        arbiter = Node(
            package="ma_arbiter_core",
            executable="arbiter_node",
            name="ma_arbiter",
            output="screen",
            emulate_tty=True,
        )
        nodes.append(arbiter)
    else:
        nodes.append(LogInfo(msg="[launch] ma_arbiter_core is not installed, only the audio side was started"))

    return LaunchDescription([simulate_arg, backend_arg, iface_arg] + nodes)
