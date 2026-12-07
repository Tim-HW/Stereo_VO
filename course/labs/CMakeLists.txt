cmake_minimum_required(VERSION 3.10)
project(twin_vo_labs)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Instructors: colcon build --packages-select twin_vo_labs --cmake-args -DLAB_SOLUTIONS=ON
# builds the reference solutions instead of the students' exercise.cpp files.
option(LAB_SOLUTIONS "Build the labs with the reference solutions" OFF)

find_package(ament_cmake REQUIRED)
find_package(twin_vo REQUIRED)
find_package(OpenCV REQUIRED)
find_package(GTSAM REQUIRED)

# The repository root, to find doc/data/KITTI
get_filename_component(TWIN_VO_REPO "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)

function(add_lab name)
  if(LAB_SOLUTIONS)
    set(exercise solutions/${name}.cpp)
  else()
    set(exercise ${name}/exercise.cpp)
  endif()
  add_executable(${name} ${name}/main.cpp ${exercise})
  target_include_directories(${name} PRIVATE common ${name})
  target_compile_definitions(${name} PRIVATE TWIN_VO_REPO="${TWIN_VO_REPO}")
  target_link_libraries(${name} twin_vo::twin_vo_core)
  install(TARGETS ${name} DESTINATION lib/${PROJECT_NAME})
endfunction()

add_lab(lab00_poses)
add_lab(lab01_stereo_depth)
add_lab(lab02_fast)
add_lab(lab03_klt)
add_lab(lab04_block_matching)
add_lab(lab05_pnp_ransac)
add_lab(lab06_metrics)
add_lab(lab07_factor_graph)
add_lab(lab08_bundle_adjustment)
add_lab(lab09_ros_camera)

ament_package()
