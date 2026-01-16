cmake_minimum_required(VERSION 3.5)
project(drone_server_bridge)

list(APPEND CMAKE_MODULE_PATH ${CMAKE_CURRENT_SOURCE_DIR}/cmake)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  sensor_msgs
  cv_bridge
  image_transport
)

find_package(OpenCV REQUIRED)
find_package(MAVSDK REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES drone_server_bridge
  CATKIN_DEPENDS roscpp std_msgs geometry_msgs sensor_msgs cv_bridge image_transport
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${MAVSDK_INCLUDE_DIRS}
)

# 在这里加入了 video_streaming_manager.cpp
add_library(udp_manager 
  src/udp_manager.cpp 
  src/ros_flight_controller.cpp
  src/ros_command_interface.cpp
  src/video_streaming_manager.cpp
  src/px4_flight_controller.cpp
)

target_link_libraries(udp_manager ${catkin_LIBRARIES} ${OpenCV_LIBRARIES} ${MAVSDK_LIBRARIES})
target_compile_features(udp_manager PUBLIC cxx_std_17)

add_executable(bridge_node src/main.cpp)
target_link_libraries(bridge_node udp_manager ${catkin_LIBRARIES} ${OpenCV_LIBRARIES} pthread ${MAVSDK_LIBRARIES})
target_compile_features(bridge_node PRIVATE cxx_std_17)