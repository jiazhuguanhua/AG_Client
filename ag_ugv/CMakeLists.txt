cmake_minimum_required(VERSION 3.0.2)
project(ag_ugv)

find_package(catkin REQUIRED COMPONENTS ag_uav rospy)
catkin_package(CATKIN_DEPENDS ag_uav rospy)

catkin_install_python(PROGRAMS
  scripts/ag_ugv_bridge.py scripts/ugv_state_node.py scripts/ag_monitor.py scripts/ag_tool.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
