#!/bin/bash

cd "$HOME/enpm662_project2_ws"

source /opt/ros/jazzy/setup.bash
source install/setup.bash

export GZ_SIM_RESOURCE_PATH="/opt/ros/jazzy/share:$PWD/install/enme480_description/share:$PWD/install/enme480_gazebo/share/enme480_gazebo/models:$GZ_SIM_RESOURCE_PATH"

export GZ_SIM_SYSTEM_PLUGIN_PATH="$PWD/install/mrc_gazebo_plugins/lib:$GZ_SIM_SYSTEM_PLUGIN_PATH"

ros2 launch enme480_gazebo enpm662_project2.launch.py
