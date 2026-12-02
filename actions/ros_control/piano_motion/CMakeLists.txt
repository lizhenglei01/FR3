cmake_minimum_required(VERSION 3.0.2)
project(piano_motion)

find_package(catkin REQUIRED)

catkin_package()

catkin_install_python(
  PROGRAMS actions/vertical_pose/scripts/vertical_preview.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch/ DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch)
install(DIRECTORY actions/ DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/actions
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE)
