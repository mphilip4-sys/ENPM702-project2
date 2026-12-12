import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    ld = LaunchDescription()

    world = DeclareLaunchArgument(
        "world",
        default_value="patrol",
        description="Which world would you like to load into: patrol or patrol_swapped_doors",
    )

    params_file = DeclareLaunchArgument(
        "params_file",
        default_value=os.path.join(
            get_package_share_directory("gp2_patrol"), "config", "params_gazebo.yaml"
        ),
        description="The YAML file with the parameters",
    )

    gui = DeclareLaunchArgument(
        "gui",
        default_value="true",
        choices=["true", "false"],
        description="Open the Gazebo window",
    )

    # This starts Gazebo, the ROSbot, the lidar and the logical camera in the world chosen above.
    simulation_file = os.path.join(
        get_package_share_directory("gp2_bringup"), "launch", "gp2_sim.launch.py"
    )
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(simulation_file),
        launch_arguments={
            "world": LaunchConfiguration("world"),
            "params_file": LaunchConfiguration("params_file"),
            "gui": LaunchConfiguration("gui"),
        }.items(),
    )

    ld.add_action(world)
    ld.add_action(gui)
    ld.add_action(params_file)
    ld.add_action(simulation)

    # Every node uses the clock of Gazebo and reads the same YAML file.
    use_sim_time = {"use_sim_time": True}
    executables = [
        "patrol_status_exe",
        "checkpoint_frames_exe",
        "controller_exe",
        "mission_exe",
        "operator_exe",
    ]
    for executable in executables:
        node = Node(
            package="gp2_patrol",
            executable=executable,
            parameters=[LaunchConfiguration("params_file"), use_sim_time],
            output="screen",
        )
        ld.add_action(node)

    log_value = LogInfo(
        msg=[
            "world = ",
            LaunchConfiguration("world"),
            ", gui = ",
            LaunchConfiguration("gui"),
        ]
    )

    ld.add_action(log_value)

    return ld
