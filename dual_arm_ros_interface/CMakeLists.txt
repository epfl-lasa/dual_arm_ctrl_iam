
cmake_minimum_required(VERSION 3.5)

project(dual_arm_ros_interface)

include(${CMAKE_SOURCE_DIR}/../common_config.cmake)


# Save the path during compilation to solve inclusion problems with linked files
add_definitions("-DDUAL_ARM_ROS_INTERFACE=\"${CMAKE_CURRENT_SOURCE_DIR}\"")

find_package(yaml-cpp REQUIRED)
find_package(Eigen3 REQUIRED)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  roslib
  geometry_msgs
  std_msgs
  tf
  tf_conversions
  dual_arm_controller
  dual_arm_utilities
  dynamic_reconfigure # ROS dynamic reconfigure for debug
)

# ROS dynamic reconfigure for debug
generate_dynamic_reconfigure_options(
  cfg/TiltConfig.cfg
)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${PROJECT_NAME}
  CATKIN_DEPENDS 
    roscpp 
    roslib 
    geometry_msgs 
    std_msgs 
    tf 
    tf_conversions 
    dual_arm_controller
    dual_arm_utilities
    dynamic_reconfigure # ROS dynamic reconfigure for debug
  DEPENDS YAML_CPP
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${YAML_CPP_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
  )


# Add the main node
set(node_name dual_arm_control_ros)
add_executable(${node_name}
  src/dual_arm_control_ros.cpp
  src/RobotRos.cpp
  src/ObjectRos.cpp
  src/TargetRos.cpp
  src/DebugTool.cpp
)
target_link_libraries(${node_name} PRIVATE
  ${catkin_LIBRARIES}
  ${YAML_CPP_LIBRARIES}
)