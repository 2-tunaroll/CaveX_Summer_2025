cmake_minimum_required(VERSION 3.0.2)
project(cavex)

find_package(catkin REQUIRED COMPONENTS roscpp sensor_msgs geometry_msgs)

catkin_package()

include_directories(${catkin_INCLUDE_DIRS})

add_executable(effort_logger effort_logger/src/effort_logger.cpp)
target_link_libraries(effort_logger ${catkin_LIBRARIES})

install(TARGETS effort_logger
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(
  DIRECTORY config launch meshes robot rviz scripts
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
