cmake_minimum_required(VERSION 3.0.2)
project(scorpio_web_teleop)

find_package(catkin REQUIRED COMPONENTS
  rospy
  geometry_msgs
)

catkin_package(
  CATKIN_DEPENDS rospy geometry_msgs
)

catkin_install_python(PROGRAMS
  scripts/web_teleop.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
