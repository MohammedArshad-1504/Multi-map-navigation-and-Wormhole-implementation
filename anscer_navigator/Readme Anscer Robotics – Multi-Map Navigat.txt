Anscer Robotics – Multi-Map Navigation

1. Project Overview:

This project implements a multi-map navigation system for a TurtleBot3. 
It allows the robot to navigate seamlessly between two rooms (room1 and room2) 
using a wormhole mechanism that handles map switching and relocalization automatically.

The robot can receive a navigation goal for a target map, check if it is already in that map, 
or move through a wormhole to the target map while updating its position and localization.

2. Folder Structure

  anscer_navigator:

 action           # Action definitions (NavigateToMap.action)
 include          # Header files (if any)
 maps             # Map YAML files for room1, room2, etc.
 src              # C++ source code (multi_map_navigator.cpp, trajectory_logger.cpp)
 launch           # Launch files to start navigation and map switching
 CMakeLists.txt   # Build instructions for ROS
 package.xml      # ROS package manifest
 wormholes.db     # SQLite database storing wormhole coordinates

3. Features:

- Multi-map navigation using ROS action servers
- Automatic map switching using "wormholes" stored in an SQLite database
- AMCL localization updates after switching maps
- Supports navigation within the current map using move_base
- Modular C++ node design with clear functions:
  - navigateTo() → sends a goal to move_base  
  - getWormhole() → retrieves coordinates from database  
  - publishInitialPose() → publishes robot pose after map switch  
  - waitForAMCLStable() → waits until localization is stable  

4. Dependencies:

- ROS (tested with ROS Noetic / Ubuntu 20.04)
- TurtleBot3 packages
- SQLite3




How to Run :

1. Build the package:
   cd ~/catkin_ws
   catkin_make
   source devel/setup.bash

2. roscore

3. roslaunch turtlebot3_gazebo turtlebot3_world.launch    //#gazebo to open


4. roslaunch turtlebot3_navigation turtlebot3_navigation.launch map_file:=$HOME/catkin_ws/src/anscer_navigator/maps/room1.yaml     // #to open riviz room1 or two

5. rosrun anscer_navigator multi_map_server   //#multi map sever

6. rostopic pub -1 /multi_map_navigator/goal anscer_navigator/NavigateToMapActionGoal "header:
  seq: 1
  stamp: {secs: 0, nsecs: 0}
  frame_id: 'map'
goal_id:
  stamp: {secs: 0, nsecs: 0}
  id: 'goal_room1'
goal:
  target_map: 'room1'
  target_pose:
    header:
      frame_id: 'map'
    pose:
      position: {x: -1.0, y: 0.5, z: 0.0}
      orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}"      #command coordination

catkin_make                 #compile

rostopic echo /amcl_pose    #we can select coordination



Notes

- The wormholes.db contains all transition points between maps.
- package.xml tells ROS how to build your package and what it needs. Without it, catkin_make won’t know your package exists or what dependencies to install.



7. Pseudocode:


1.Start 
  1.1 initialize ros node
  1.2 Set current map (default is room1)
  1.3 Start action server to listen for navigation goals

2.When a new goal comes in:
  2.1 If target map is same as current map:
        → just send goal directly to move_base
  2.2 Else (target map is different):
        → check wormhole database for entry between current map and target map
    2.21    If wormhole found:
            → navigate to wormhole entrance in current map
    2.22        If success:
                → kill old map nodes (map_server, amcl, move_base)
                → launch new map nodes for target map
                → publish initial pose at wormhole exit so robot knows where it is
                → wait a bit for AMCL to stabilize
                → update current_map = target_map
                → send final navigation goal in new map
    2.23        Else:
                → print error (couldn’t reach wormhole)
  2.4   Else:
            → print error (no wormhole found in database)

3. Helper functions:
  3.1 navigateTo(x, y, w) → send goal to move_base, wait, return success/fail
  3.2 getWormhole(db_path, from_map, to_map) → query SQLite, return wormhole or fail
  3.3 publishInitialPose(x, y, w) → publish pose multiple times for AMCL
  3.4 waitForAMCLStable(timeout) → check /amcl_pose covariance until stable or timeout

4. Main program:
   4.1 - ros::init(...)
   4.2 - create MultiMapNavigator instance
   4.3 - ros::spin()

