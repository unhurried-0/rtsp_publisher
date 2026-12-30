cmake_minimum_required(VERSION 3.0.2)
project(rtsp_publisher)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
)

find_package(PkgConfig REQUIRED)
pkg_check_modules(GST REQUIRED
  gstreamer-1.0
  gstreamer-app-1.0
  gstreamer-rtsp-1.0
  gstreamer-rtsp-server-1.0
)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS roscpp sensor_msgs
)

include_directories(include)
include_directories(SYSTEM ${catkin_INCLUDE_DIRS} ${GST_INCLUDE_DIRS})

link_directories(${GST_LIBRARY_DIRS})

add_executable(ros_to_rtsp_cpp
  src/main.cpp
  src/rtsp_node.cpp
  src/pixel_pack.cpp
)

target_compile_options(ros_to_rtsp_cpp PRIVATE -O2 -Wall -Wextra)

target_link_libraries(ros_to_rtsp_cpp
  ${catkin_LIBRARIES}
  ${GST_LIBRARIES}
)
