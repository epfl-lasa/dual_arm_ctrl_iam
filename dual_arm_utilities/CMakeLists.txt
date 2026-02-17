cmake_minimum_required(VERSION 3.3)
project(dual_arm_utilities VERSION 0.1.0)
include(${CMAKE_SOURCE_DIR}/../common_config.cmake)


# Save the path during compilation to solve inclusion problems with linked files
add_definitions("-DDUAL_ARM_UTILITIES=\"${CMAKE_CURRENT_SOURCE_DIR}\"")

# Find packages if any
find_package(yaml-cpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  tf
)

## The catkin_package macro generates cmake config files for your package
catkin_package(
  INCLUDE_DIRS include
  LIBRARIES
    yaml_tools
    math_tools
    keyboard_interaction
    DataLogger
    KalmanFilter3D
  CATKIN_DEPENDS
    roscpp
    std_msgs
  DEPENDS YAML_CPP
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${YAML_CPP_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

# --- YAML tools library
set(YAML_TOOLS_LIBRARY yaml_tools)

add_library(yaml_tools
  src/yaml_tools.cpp
)

target_link_libraries(yaml_tools
  ${catkin_LIBRARIES}
  ${YAML_CPP_LIBRARIES}
  ${EIGEN3_LIBRARIES}
)

# --- Math tools library
add_library(math_tools
  src/math_tools.cpp)

target_link_libraries(math_tools
  ${catkin_LIBRARIES}
  ${EIGEN3_LIBRARIES}
)

# --- KalmanFilter3D library
add_library(KalmanFilter3D
  src/KalmanFilter3D.cpp)

target_link_libraries(KalmanFilter3D
  ${catkin_LIBRARIES}
  ${EIGEN3_LIBRARIES}
)
# --- KalmanFilter library
add_library(KalmanFilter
  src/KalmanFilter.cpp)

target_link_libraries(KalmanFilter
  ${catkin_LIBRARIES}
  ${EIGEN3_LIBRARIES}
)

# --- keyboard_interaction library
add_library(keyboard_interaction
  src/keyboard_interaction.cpp)

target_link_libraries(keyboard_interaction
  ${catkin_LIBRARIES}
  ${EIGEN3_LIBRARIES}
)

# --- DataLogger library
add_library(DataLogger
  src/DataLogger.cpp)

target_link_libraries(DataLogger
  ${catkin_LIBRARIES}
  ${EIGEN3_LIBRARIES}
)