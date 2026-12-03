cmake_minimum_required(VERSION 3.0.2)
project(ag_uav)

find_package(catkin REQUIRED COMPONENTS geometry_msgs message_generation rospy sensor_msgs std_msgs)

catkin_python_setup()

add_message_files(FILES DeviceState.msg QrInfo.msg QrInfos.msg QrReport.msg QrReports.msg)
add_service_files(FILES GetQrInfo.srv GetQrReports.srv UploadQrInfo.srv UploadQrReport.srv)
generate_messages(DEPENDENCIES geometry_msgs sensor_msgs std_msgs)
catkin_package(CATKIN_DEPENDS geometry_msgs message_runtime rospy sensor_msgs std_msgs)

catkin_install_python(PROGRAMS scripts/ag_uav_bridge.py scripts/uav_state_node.py scripts/ag_tool.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
