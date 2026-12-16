cmake_minimum_required(VERSION 3.10)
project(twin_vo)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs highgui features2d video calib3d)
find_package(GTSAM REQUIRED)

# ---- VO core: plain C++ (OpenCV + GTSAM), no ROS
add_library(twin_vo_core STATIC
  src/stereo_config.cpp
  src/frontend/feature_tracker.cpp
  src/frontend/stereo_matcher.cpp
  src/motion/pnp_motion.cpp
  src/backend/sliding_window_ba.cpp
  src/stereo_odometry.cpp
  src/trajectory_view.cpp
  src/trajectory_writer.cpp
)
target_include_directories(twin_vo_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(twin_vo_core PUBLIC ${OpenCV_LIBS} gtsam)

# ---- Offline KITTI runner (no ROS)
add_executable(kitti_runner src/kitti_runner.cpp)
target_link_libraries(kitti_runner twin_vo_core)

# ---- ROS 2 nodes
add_executable(stereo_vo_node src/stereo_vo_node.cpp)
target_link_libraries(stereo_vo_node twin_vo_core)
ament_target_dependencies(stereo_vo_node rclcpp sensor_msgs geometry_msgs nav_msgs tf2_ros cv_bridge
  visualization_msgs)

add_executable(kitti_reader src/kitti_reader_node.cpp)
target_link_libraries(kitti_reader ${OpenCV_LIBS})
ament_target_dependencies(kitti_reader rclcpp sensor_msgs geometry_msgs cv_bridge)

install(TARGETS kitti_runner stereo_vo_node kitti_reader DESTINATION lib/${PROJECT_NAME})

# ---- Export the core for other packages (course/labs)
install(TARGETS twin_vo_core EXPORT twin_voTargets ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(twin_voTargets HAS_LIBRARY_TARGET)
ament_export_dependencies(OpenCV GTSAM)
install(DIRECTORY launch config python rviz DESTINATION share/${PROJECT_NAME})

ament_package()
