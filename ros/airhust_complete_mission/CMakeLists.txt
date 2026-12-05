cmake_minimum_required(VERSION 3.0.2)
project(airhust_complete_mission)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  geometry_msgs
  sensor_msgs
  nav_msgs
  mavros_msgs
  tf
  pcl_ros
  pcl_conversions
  gazebo_msgs
  gazebo_ros
)

catkin_package()

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

#状态机(lam)
add_executable(mission_state_machine src/mission_state_machine.cpp)
target_link_libraries(mission_state_machine ${catkin_LIBRARIES})
add_dependencies(mission_state_machine ${catkin_EXPORTED_TARGETS})

#避障(wfy)
add_executable(avoidance src/avoidance.cpp)
target_link_libraries(avoidance ${catkin_LIBRARIES})
add_dependencies(avoidance ${catkin_EXPORTED_TARGETS})

#穿门(lcy & lam)
add_executable(gate_node src/gate_node.cpp)
target_link_libraries(gate_node ${catkin_LIBRARIES})

#视觉(yrb)(视觉是 Python 脚本，不需要 C++ 编译)
#add_executable(vision src/vision.cpp)
#target_link_libraries(vision ${catkin_LIBRARIES})

########### Install ###########
catkin_install_python(PROGRAMS
  scripts/spawn_random.py
  scripts/spawn_pillars.py
  scripts/vision_node.py              #视觉(yrb)
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

install(DIRECTORY launch worlds models config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
