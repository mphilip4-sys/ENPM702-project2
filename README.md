# GP2 starter: Patrol and Inspect in Gazebo

## Project Overview

This project uses ROS2 Jazzy and Gazebo to control a simulated
ROSbot that travels to four checkpoints and performs inspections.

## Project Overview

This project uses ROS2 Jazzy and Gazebo to control a simulated
ROSbot that travels to four checkpoints and performs inspections.


## AI Usage

Melvin Philip - ChatGPT was used to understand node communication,debuuging the code, identify parameter mismatches, and improve code formatting and consistency. It also provided implementation guidance and assistance with terminal commands for building and testing the packages.

Mubarek Mohammed - ChatGPT was used to understand errors while running controller node and ros2 launch gp2 sim file. Initial build found duplicate package names from ENPM702-fall-2026 repo and gp2 repo. I added COLCON_IGNORE file in local ENPM702_fall-2026 to complete the build. During debugging I ran ros2 daemon stop due to executable no found and that crashed my gazebo. Utilized Gemini to troubleshoot the issue.
## Part A Implementation

### R1: Interfaces

Seven custom message files were implemented:

- CheckpointFeedback.msg
- CheckpointGoal.msg
- CheckpointResult.msg
- DetectedObject.msg
- InspectionReport.msg
- PatrolCommand.msg
- PatrolStatus.msg

### R2: Parameters

Two YAML configuration files were created:

- params_gazebo.yaml
- params_stand_in.yaml

These files contain checkpoint locations, headings, controller
gains, velocity limits, tolerances and inspection parameters.

### R3: Patrol Status and Operator

The patrol status node maintains the paused state of the robot
and publishes the current status at 2 Hz.

The operator node publishes timed PAUSE and RESUME commands.

### R4, R5 and R8: controller_node

Drives the robot to one checkpoint at a time with a 20 Hz proportional controller.
Checkpoints and gains come from config/params_gazebo.yaml.

- Subscribes: checkpoint_goal, cancel_goal, odometry/filtered, scan
- Publishes: cmd_vel, checkpoint_feedback (2 Hz), checkpoint_result (once per goal)

It turns toward the checkpoint while driving forward, then turns on the spot to the
checkpoint's heading. A goal ends as reached, obstacle (lidar range ahead below
stop_range_m), cancelled, timed out or rejected. In Gazebo, cmd_vel is TwistStamped
and lidar straight ahead is at pi.

Gains used in Gazebo: kp_linear 0.8, kp_angular 1.5, max_linear_mps 0.5,
max_angular_rps 1.0, distance_tolerance_m 0.04, yaw_tolerance_rad 0.025.

### R7: Checkpoint Frames

The checkpoint frames node reads the checkpoint parameters
and publishes four static transforms relative to the odom frame.

## Build Instructions

From the workspace root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to gp2_patrol
source install/setup.bash
```

## Part A Testing

The following executables were compiled successfully:

- patrol_status_exe
- operator_exe
- checkpoint_frames_exe
- controller_exe

The four checkpoint transforms were checked against the
Gazebo YAML configuration.

## Part C Testing and Evidence
- evedence/week1_stand_in.log: The group1 stand-in robot. Includes all four decisions, with a pause and resume as well.
- evidence/gazebo_patrol_world.log: Robot patrols world and looks for objectives above and then results.
- evidence/gazebo_swapped_world.log: The new world with doors open.
- evidence/demo.log: The patrol of the world with the demo.sh running.
- All clean builds -Wall_Wextra printed no warnings.

## Remaining Team Documentation

The controller, mission, launch instructions, integrated demo,
evidence and contributions will be documented after integration.
