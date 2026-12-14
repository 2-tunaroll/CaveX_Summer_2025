cmake_minimum_required(VERSION 3.0.2)
project(cavex)

find_package(catkin REQUIRED COMPONENTS message_generation std_msgs)

# Live experiment state for Lichtblick (scripts/experiment_runner.py)
add_message_files(FILES ExperimentStatus.msg)
generate_messages(DEPENDENCIES std_msgs)

catkin_package(CATKIN_DEPENDS message_runtime std_msgs)

install(
  DIRECTORY config launch meshes robot rviz scripts
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
