TEAM CONTRIBUTIONS

Member A - Melvin Philip - mphilip4@umd.edu
Created the message interfaces and YAML files, and worked on the patrol
status and operator nodes. Also set up the checkpoint frames and helped 
with testing and debugging the project.

Member B - Mubarek Mohammed - mmm9b@umd.edu
Implementation
R4,R5 and R8: Controller Node to control ROSbot in gazebo 
Add Executables to CMakeLists.txt
Updated the params_gazebo.yaml to include stamped_cmd_vel is true value. 
README: Explains the Controller Node

Member C - Austin Crawley - crawla@umd.edu
Implementation
R6, R9, R10: mission_node and patrol_log_node to run the patrol, object detection, set up launch py and start in gazebo
Add mission_exe to CMakeLists.txt
Add run_demo.sh to run one world and save the log in evidence/
Filled in the package.xml files
Ran the patrol with the GP1 stand-in robot, then in Gazebo in the patrol world and the swapped world, and saved the logs in evidence/
Checked the object positions against the world file, within 0.03 m
Reviewed the controller_node, operator_node and params files by running them together with mission_node in Gazebo
