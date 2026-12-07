#!/bin/bash
source /opt/ros/noetic/setup.bash
source /home/cavex/Desktop/CaveX2023/openshc_ws/devel/setup.bash

#old launches
#   hexapod22/dynamixel_interface_controller.launch   (hardware:=true)
#   frankenX_syropod/frankenX_highlevel.launch config:=hexapod21
#current launch script 2027
exec roslaunch cavex_hexapod cavex.launch hardware:=true control:=joy
