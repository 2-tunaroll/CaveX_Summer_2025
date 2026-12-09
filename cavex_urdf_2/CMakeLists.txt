cmake_minimum_required(VERSION 3.0.2)
project(cavex_urdf_2)

find_package(catkin REQUIRED)

catkin_package()

install(
  DIRECTORY config launch meshes rviz urdf
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
