cmake_minimum_required(VERSION 3.0.2)
project(mission_planner)

add_compile_options(-std=c++14 -Wall -Wextra)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  geometry_msgs
  mavros_msgs
  sensor_msgs
  std_msgs
  std_srvs
)

catkin_package(
  CATKIN_DEPENDS roscpp geometry_msgs mavros_msgs sensor_msgs std_msgs std_srvs
)

include_directories(include ${catkin_INCLUDE_DIRS})

add_executable(mission_manager_node src/mission_manager_node.cpp)
add_dependencies(mission_manager_node ${catkin_EXPORTED_TARGETS})
target_link_libraries(mission_manager_node ${catkin_LIBRARIES})

add_executable(waypoint_sim_node src/waypoint_sim_node.cpp)
add_dependencies(waypoint_sim_node ${catkin_EXPORTED_TARGETS})
target_link_libraries(waypoint_sim_node ${catkin_LIBRARIES})

if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)
  catkin_add_gtest(test_relative_waypoints test/test_relative_waypoints.cpp)
  catkin_add_gtest(test_waypoint_mission test/test_waypoint_mission.cpp)
  add_rostest(test/waypoint_sim.test)
  add_rostest(test/waypoint_sim_takeover.test)
endif()

install(TARGETS mission_manager_node waypoint_sim_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)