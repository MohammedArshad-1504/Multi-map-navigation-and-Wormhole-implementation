cmake_minimum_required(VERSION 3.0.2)
project(anscer_navigator)

find_package(catkin REQUIRED COMPONENTS
  actionlib
  actionlib_msgs
  geometry_msgs
  move_base_msgs
  roscpp
  rospack
  std_msgs
  roslib
)

find_package(PkgConfig REQUIRED)
pkg_check_modules(sqlite3 REQUIRED sqlite3)

add_action_files(
  FILES
  NavigateToMap.action
)

generate_messages(
  DEPENDENCIES
  actionlib_msgs
  geometry_msgs
  std_msgs
)

catkin_package(
  # Added the executable name here so the build system knows what to install.
  LIBRARIES multi_map_server
  CATKIN_DEPENDS actionlib_msgs message_runtime
  # Added sqlite3 as a dependency so other packages that depend on this one
  # can find its libraries.
  DEPENDS sqlite3
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

add_executable(multi_map_server src/multi_map_server.cpp)
add_dependencies(multi_map_server ${${PROJECT_NAME}_EXPORTED_TARGETS})
target_link_libraries(multi_map_server
  ${catkin_LIBRARIES}
  ${sqlite3_LIBRARIES}
)

# Added "action" and "db" to the install commands. This is crucial!
# The `wormholes.db` and the generated action files won't be in the
# right place at runtime unless they are installed with this command.
install(DIRECTORY launch maps action db
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

