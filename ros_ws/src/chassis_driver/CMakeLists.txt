cmake_minimum_required(VERSION 3.0.2)
project(chassis_driver)
find_package(catkin REQUIRED)
catkin_python_setup()
catkin_package()
catkin_install_python(PROGRAMS
  scripts/esp32_drive_node.py
  scripts/lidar_bridge_node.py
  scripts/bmi270_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
