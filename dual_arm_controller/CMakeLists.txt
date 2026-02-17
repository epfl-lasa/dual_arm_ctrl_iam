cmake_minimum_required(VERSION 3.3)
project(dual_arm_controller VERSION 0.1.0)

include(${CMAKE_SOURCE_DIR}/../common_config.cmake)

# Save the path during compilation to solve inclusion problems with linked files
add_definitions("-DDUAL_ARM_CONTROLLER=\"${CMAKE_CURRENT_SOURCE_DIR}\"")

set(SOLVER_BWC "${CMAKE_CURRENT_SOURCE_DIR}/bwc_cvxgen")

find_package(Eigen3 REQUIRED)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  sg_differentiation
  dual_arm_utilities
  dual_arm_pregrab
)

catkin_package(
  INCLUDE_DIRS include ${SOLVER_BWC}
  LIBRARIES ${PROJECT_NAME}
  CATKIN_DEPENDS
    roscpp
    sg_differentiation
    dual_arm_utilities
    dual_arm_pregrab
  DEPENDS EIGEN3
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${SOLVER_BWC}
)

file(GLOB BWC_SOURCES   "${SOLVER_BWC}/*.c")

# Create a library
add_library(${PROJECT_NAME}
  src/DualArmController.cpp
  src/ObjectState.cpp
  src/RobotState.cpp
  src/TargetState.cpp
  src/WrenchController.cpp
  src/LogData.cpp
  ${BWC_SOURCES}
)



target_link_libraries(${PROJECT_NAME}
  ${catkin_LIBRARIES}
  ${EIGEN3_LIBRARIES}
)

# Set lib version
set_target_properties(${PROJECT_NAME} PROPERTIES
    VERSION ${PROJECT_VERSION}
)


# Add the main node
add_library(${PROJECT_NAME}_node
  src/DualArmController.cpp
)

target_link_libraries(${PROJECT_NAME}_node
  ${catkin_LIBRARIES}
  ${EIGEN3_LIBRARIES}
)
