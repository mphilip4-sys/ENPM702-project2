"""Starts the GP2 patrol in Gazebo: the simulation, then the five nodes of gp2_patrol.

Arguments: world (patrol or patrol_doors_swapped), gui (true opens the Gazebo window),
params_file (the YAML file of the parameters, params_gazebo.yaml by default).

No stand-in robot is started: gp2_bringup starts the ROSbot, and the patrol starts
paused until the operator resumes it.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    ld = LaunchDescription()

    default_params_file = os.path.join(
        get_package_share_directory("gp2_patrol"), "config", "params_gazebo.yaml")

    ld.add_action(DeclareLaunchArgument(
        "world", default_value="patrol",
        description="patrol or patrol_doors_swapped."))
    ld.add_action(DeclareLaunchArgument(
        "gui", default_value="true", choices=["true", "false"],
        description="Open the Gazebo window (false: server only)."))
    ld.add_action(DeclareLaunchArgument(
        "params_file", default_value=default_params_file,
        description="The YAML file with the parameters of every node."))

    # Gazebo, the ROSbot, the lidar and the logical camera, in the world chosen above.
    ld.add_action(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("gp2_bringup"), "launch", "gp2_sim.launch.py")),
        launch_arguments={
            "world": LaunchConfiguration("world"),
            "gui": LaunchConfiguration("gui"),
        }.items()))

    # Every node uses Gazebo's clock and reads the same YAML file.
    sim_time = {"use_sim_time": True}
    for executable in ["patrol_status_exe", "checkpoint_frames_exe", "controller_exe",
                       "mission_exe", "operator_exe"]:
        ld.add_action(Node(
            package="gp2_patrol",
            executable=executable,
            parameters=[LaunchConfiguration("params_file"), sim_time],
            output="screen",
        ))
    return ld
