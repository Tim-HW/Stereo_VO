cmake_minimum_required(VERSION 3.10)
project(twin_vo)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# --------------------
# Dependencies
# --------------------
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(OpenCV REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(GTSAM REQUIRED)
find_package(Boost REQUIRED COMPONENTS system filesystem)
find_package(ament_index_cpp REQUIRED)
find_package(TBB REQUIRED)
find_package(Python3 COMPONENTS Interpreter Development REQUIRED)
find_package(pybind11 CONFIG REQUIRED)

# --------------------
# Include directories
# --------------------
include_directories(
  ${OpenCV_INCLUDE_DIRS}
  ${GTSAM_INCLUDE_DIRS}
  ${Boost_INCLUDE_DIRS}
)

# --------------------
# VO core: plain C++ (OpenCV, GTSAM, pybind11 for LightGlue), no ROS
# --------------------
add_library(twin_vo_core STATIC
  src/class/visual_odometry.cpp
  src/class/stereo_odometry.cpp
)
target_include_directories(twin_vo_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(twin_vo_core PUBLIC
  ${OpenCV_LIBS}
  gtsam
  ${Boost_LIBRARIES}
  Eigen3::Eigen
  pybind11::embed
  Python3::Python
  TBB::tbb
  pthread
)

# --------------------
# Executables
# --------------------
# Offline KITTI runner: no ROS
add_executable(kitti_runner src/kitti_runner.cpp)
target_link_libraries(kitti_runner twin_vo_core)

# ROS 2 nodes
add_executable(stereo_vo_node src/stereo_vo_node.cpp)
target_link_libraries(stereo_vo_node twin_vo_core)
ament_target_dependencies(stereo_vo_node rclcpp sensor_msgs geometry_msgs nav_msgs tf2_ros cv_bridge)

add_executable(fast_node src/vo_node.cpp)
target_link_libraries(fast_node twin_vo_core)
ament_target_dependencies(fast_node rclcpp sensor_msgs geometry_msgs cv_bridge)

add_executable(lightglue_node src/vo_node.cpp)
target_link_libraries(lightglue_node twin_vo_core)
ament_target_dependencies(lightglue_node rclcpp sensor_msgs geometry_msgs cv_bridge)

add_executable(kitti_reader src/kitti_reader_node.cpp)
target_link_libraries(kitti_reader ${OpenCV_LIBS})
ament_target_dependencies(kitti_reader rclcpp sensor_msgs geometry_msgs cv_bridge)

install(TARGETS kitti_runner stereo_vo_node fast_node lightglue_node kitti_reader
  DESTINATION lib/${PROJECT_NAME})

# --------------------
# Install launch files
# --------------------
install(DIRECTORY
  launch/
  python
  config
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()