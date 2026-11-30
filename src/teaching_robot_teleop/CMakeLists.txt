cmake_minimum_required(VERSION 3.0.2)
project(teaching_robot_teleop)

find_package(catkin REQUIRED COMPONENTS rospy geometry_msgs)

catkin_package()

catkin_install_python(PROGRAMS
  scripts/robot_keyboard_teleop.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
