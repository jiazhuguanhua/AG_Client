cmake_minimum_required(VERSION 3.0.2)
project(slicer_air_ground_msgs)
find_package(catkin REQUIRED COMPONENTS message_generation sensor_msgs)
add_message_files(FILES GeoPoint.msg Command.msg
  V2Command.msg V2Point.msg V2QrReport.msg V2RoutePoint.msg
  V2Position.msg V2Receipt.msg V2State.msg)
generate_messages(DEPENDENCIES sensor_msgs)
catkin_package(CATKIN_DEPENDS message_runtime sensor_msgs)
