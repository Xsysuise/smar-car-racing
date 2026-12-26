cmake_minimum_required(VERSION 3.0.2)
project(scorpio_web_teleop)

find_package(catkin REQUIRED COMPONENTS
  rospy
  geometry_msgs
  sensor_msgs
)

catkin_package(
  CATKIN_DEPENDS rospy geometry_msgs sensor_msgs
)

catkin_install_python(PROGRAMS
  scripts/web_teleop.py
  scripts/g6_partial.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(FILES scripts/guard_g6.py DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/scripts)
install(PROGRAMS scripts/run_encoder.sh scripts/run_fusion.sh scripts/run_trial_anchor.sh
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(FILES launch/race_navigation.launch launch/g6_lidar.launch launch/driver_g6.launch
  launch/driver_fusion.launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)
install(DIRECTORY config/race
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/config
)
