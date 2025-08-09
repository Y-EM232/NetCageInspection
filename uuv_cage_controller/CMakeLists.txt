cmake_minimum_required(VERSION 3.0.2)
project(uuv_cage_controller)

## Compile as C++11, supported in ROS Kinetic and newer
# add_compile_options(-std=c++11)

## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  nav_msgs
  roscpp
  rospy
  sensor_msgs
  geometry_msgs
  std_msgs
  std_srvs
  tf
  message_generation
)

## Generate messages in the 'msg' folder
add_message_files(
  FILES
  pid_kinematics_data.msg
  pose_data.msg
  trajectory_pose_data.msg
)

# System dependencies
find_package(Eigen3 REQUIRED)
set(Eigen3_INCLUDE_DIRS ${EIGEN3_INCLUDE_DIR})

## Generate added messages and services
generate_messages(
  DEPENDENCIES
  geometry_msgs
  std_msgs
)

catkin_package(
  CATKIN_DEPENDS message_runtime
#  INCLUDE_DIRS include
#  LIBRARIES auv_navigator
#  CATKIN_DEPENDS geometry_msgs nav_msgs roscpp rospy sensor_msgs std_msgs std_srvs
#  DEPENDS Eigen3
)


include_directories(
  include
  ${catkin_INCLUDE_DIRS}
#  include/uuv_cage_controller
  ${EIGEN3_INCLUDE_DIR}
)

# Navigator nodes
add_executable(uuv_cage_controller_node 
              src/uuv_cage_controller_node.cpp
              src/uuv_cage_controller.cpp
              src/uuv_fuzzypid.cpp
              )
target_link_libraries(uuv_cage_controller_node ${catkin_LIBRARIES})
add_dependencies(uuv_cage_controller_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})