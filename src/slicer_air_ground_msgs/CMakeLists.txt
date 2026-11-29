cmake_minimum_required(VERSION 3.0.2)
project(slicer_air_ground_msgs)
find_package(catkin REQUIRED COMPONENTS message_generation sensor_msgs)
add_message_files(FILES V2Command.msg V2State.msg V2Point.msg V2Position.msg
  V2QrReport.msg V2Receipt.msg V2RoutePoint.msg)
generate_messages(DEPENDENCIES sensor_msgs)
catkin_package(CATKIN_DEPENDS message_runtime sensor_msgs)
