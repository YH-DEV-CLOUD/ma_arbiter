"""Launch file for the core node

All parameters are read from config/arbiter.yaml. To change a threshold edit
that file, not this one.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory("ma_arbiter_core")
    cfg = os.path.join(pkg, "config", "arbiter.yaml")

    return LaunchDescription([
        Node(
            package="ma_arbiter_core",
            executable="arbiter_node",
            name="ma_arbiter",
            parameters=[cfg],
            output="screen",
            emulate_tty=True,
            # Restart once automatically after a crash. The edge compute board
            # occasionally gets the process killed by the system OOM killer.
            respawn=True,
            respawn_delay=2.0,
        ),
    ])
