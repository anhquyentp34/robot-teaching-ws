cmake_minimum_required(VERSION 3.8)
project(robot_thi_nghiem_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf launch rviz worlds config maps meshes cad
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

install(FILES resource/${PROJECT_NAME}
  DESTINATION share/ament_index/resource_index/packages
)
install(FILES package.xml
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/demo_motion_ros2.py
  scripts/demo_stages.sh
  scripts/send_nav_goal.py
  scripts/build_gz_urdf.py
  scripts/build_world.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
