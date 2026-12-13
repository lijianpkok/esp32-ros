cmake_minimum_required(VERSION 3.0.2)
project(robot_navigation)
find_package(catkin REQUIRED)
catkin_python_setup()
catkin_package()
catkin_install_python(PROGRAMS
  scripts/navigation_safety_node.py
  scripts/navigation_supervisor_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch config rviz maps
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
