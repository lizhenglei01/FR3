cmake_minimum_required(VERSION 3.1.3)
project(dual_arm_robot)

find_package(catkin REQUIRED
  COMPONENTS
    interactive_markers
    moveit_core
    moveit_ros_planning
    moveit_ros_planning_interface
    moveit_ros_perception
    rviz_visual_tools
    moveit_visual_tools
    pluginlib
    geometric_shapes
    # pcl_ros
    # pcl_conversions
    rosbag
    tf2_ros
    tf2_eigen
    tf2_geometry_msgs
    rs_yolo
)

find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED system filesystem date_time thread)

set(THIS_PACKAGE_INCLUDE_DIRS
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

catkin_package(
  LIBRARIES
  INCLUDE_DIRS
  CATKIN_DEPENDS
    moveit_core
    moveit_visual_tools
    moveit_ros_planning_interface
    interactive_markers
    tf2_geometry_msgs
    rs_yolo
  DEPENDS
    EIGEN3
)

include_directories(${THIS_PACKAGE_INCLUDE_DIRS})
include_directories(SYSTEM ${catkin_INCLUDE_DIRS} ${Boost_INCLUDE_DIR} ${EIGEN3_INCLUDE_DIRS})

add_executable(move_group_interface_tutorial src/move_group_interface_tutorial.cpp)
target_link_libraries(move_group_interface_tutorial ${catkin_LIBRARIES} ${Boost_LIBRARIES})
install(TARGETS move_group_interface_tutorial DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

add_executable(grav_planning src/grav_planning.cpp)
target_link_libraries(grav_planning ${catkin_LIBRARIES} ${Boost_LIBRARIES})
install(TARGETS grav_planning DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

add_executable(bulb src/bulb.cpp)
target_link_libraries(bulb ${catkin_LIBRARIES} ${Boost_LIBRARIES})
install(TARGETS grav_planning DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

add_executable(pan src/pan.cpp)
target_link_libraries(pan ${catkin_LIBRARIES} ${Boost_LIBRARIES})
install(TARGETS grav_planning DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

add_executable(loop src/loop.cpp)
target_link_libraries(loop ${catkin_LIBRARIES} ${Boost_LIBRARIES})
install(TARGETS grav_planning DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

add_executable(cloth src/cloth.cpp)
target_link_libraries(cloth ${catkin_LIBRARIES} ${Boost_LIBRARIES})
install(TARGETS grav_planning DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

add_executable(shorts src/shorts.cpp)
target_link_libraries(shorts ${catkin_LIBRARIES} ${Boost_LIBRARIES})
install(TARGETS grav_planning DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})


install(DIRECTORY launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
