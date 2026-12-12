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

Austin Crawley - Claude and ChatGPT was used to help me understand node communication, debugging code, identify how to more efficiently work with ROS without it crashing, and understand the theory behind what makes an executable run without crashing. I had a particular issue with mission_node with multiple crashes initially which ChatGPT helped me identify. I also used AI to help me work in the terminal as I struggle with working in the terminal without seeing the code in VStudio. I also initially missed a compile fail which propogated into later issues that I needed help Identifying. 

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

### R6: mission_node
This runs the patrols one checkpoint at a time. The code also makes sure to never block the checkpoint and when told to perform a call back it will run every step. The thresholds and kinds for this node were set in config/params_gazebo.yaml.
-Things subscribed: patrol_status, checkpoint_result, scan, and logical_camera.
-Things published: checkpoint_goal, cancel_goal, and inspection report.
On a given patrol, it starts paused and then when resumed, it will send the goal for the current checkpoint. When a goal ends, the node will average the lidar ranges in a straight cone and then calculate the results. A door is determined as closed if the given average is at most doorway_distance_m added with door_tolerance_m. If this is not the case then the door is determined to be open. 

The values used in Gazebo are as followed:
- doorway_distance_m is 1.55 for the two doors
- door_tolerance_m is 0.4
- blocked_range_m is 1.0
- cone_half_angle_deg is 10.0
- scan_forward_angle_rad is 3.14159265

These values were measured:
- door is 1.5 m
- open door is 6.6 m
- blocked room is 0.6 m
- clear room is 12.0 m

### R10: Object Detection
Each decision is ran. mission_node will read the latest image of the camera and will skip each wall, pad, door, floor. Every other model moved towards in frame is added to the inspection report. If an image is older than 1.0s (the value of camera_max_age_s) then it is not used.

### R9: File Launch
The file gp2_launch.py will launch gazebo with the ROSbot and camera through gp2_bringup. The five nodes associated with gp2_patrol along with params_gazebo.yaml are also launched. Run_demo.sh runs one world without the window and will also the long in evidence/demo.log.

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
