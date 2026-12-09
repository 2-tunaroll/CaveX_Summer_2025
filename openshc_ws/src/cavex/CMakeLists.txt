cmake_minimum_required(VERSION 3.0.2)
project(cavex)

find_package(catkin REQUIRED)

catkin_package()

install(
  DIRECTORY config launch meshes robot rviz scripts
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
