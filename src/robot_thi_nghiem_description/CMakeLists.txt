cmake_minimum_required(VERSION 3.0.2)
project(robot_thi_nghiem_description)

find_package(catkin REQUIRED)
catkin_package()

catkin_install_python(PROGRAMS
  scripts/auto_explore_arena.py
  scripts/build_arena_map.py
  scripts/build_gazebo_urdf.py
  scripts/build_world.py
  scripts/encoder_sim.py
  scripts/send_nav_goal.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch urdf worlds rviz config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
# maps/ sinh boi setup (lab_arena_gt); cai neu thu muc ton tai
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/maps")
  install(DIRECTORY maps
    DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
  )
endif()
