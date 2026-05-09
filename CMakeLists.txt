cmake_minimum_required(VERSION 3.0.2)
project(e_flight_mission)

## Compile as C++17, supported in ROS Noetic
add_compile_options(-std=c++17)

## Find catkin macros and libraries
find_package(catkin REQUIRED COMPONENTS
  roscpp
  mavros_msgs
  geometry_msgs
  std_msgs
)

## System dependencies
find_package(Boost REQUIRED COMPONENTS system)

## Catkin package configuration
catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES e_flight_mission
  CATKIN_DEPENDS roscpp mavros_msgs geometry_msgs std_msgs
#  DEPENDS system_lib
)

###########
## Build ##
###########

include_directories(
  ${catkin_INCLUDE_DIRS}
)

## Declare C++ executables
add_executable(mission_controller_node
  src/mission_controller_node.cpp
)

add_executable(stm32_bridge_node
  src/stm32_bridge_node.cpp
)

add_executable(gcs_bridge_node
  src/gcs_bridge_node.cpp
)

## Specify libraries to link against
## 注：stm32_bridge_node 和 gcs_bridge_node 使用 POSIX termios API 操作串口，
##     其依赖（pthread, librt）已隐含在 catkin_LIBRARIES 或系统链接中，
##     无需额外指定 -lserial 或 -lpthread。

target_link_libraries(mission_controller_node
  ${catkin_LIBRARIES}
)

target_link_libraries(stm32_bridge_node
  ${catkin_LIBRARIES}
)

target_link_libraries(gcs_bridge_node
  ${catkin_LIBRARIES}
)
