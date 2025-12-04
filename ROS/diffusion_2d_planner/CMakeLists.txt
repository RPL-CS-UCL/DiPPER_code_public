cmake_minimum_required(VERSION 3.0.2)
project(diffusion_2d_planner)

## Compile as C++11, supported in ROS Kinetic and newer
# add_compile_options(-std=c++11)

## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  nav_core
  pluginlib
  roscpp
  rospy
)
## Generate services in the 'srv' folder
add_service_files(
  FILES
  planner.srv
)


## Generate added messages and services with any dependencies listed here
generate_messages(
  DEPENDENCIES
  geometry_msgs
)

catkin_package(
 INCLUDE_DIRS include
 LIBRARIES neural_a_star_planner
 CATKIN_DEPENDS 
  roscpp 
  rospy
  geometry_msgs
  message_generation
  pluginlib

  #  DEPENDS system_lib
  )


###########
## Build ##
###########

## Specify additional locations of header files
## Your package locations should be listed before other locations
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

## Specify additional locations of header files
## Your package locations should be listed before other locations
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

## Declare a C++ library
add_library(diffusion_planner_lib src/diffusion_2d_planner.cpp)
target_link_libraries(diffusion_planner_lib ${catkin_LIBRARIES})


install(
  FILES diffusion_planner_plugin.xml
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
