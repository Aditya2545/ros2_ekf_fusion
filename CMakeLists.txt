cmake_minimum_required(VERSION 3.8)
project(ros2_ekf_fusion)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

# --- Core EKF library (no ROS dependencies) ---------------------------------
add_library(ekf_core src/ekf.cpp)
target_include_directories(ekf_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(ekf_core Eigen3::Eigen)

# --- ROS 2 fusion node --------------------------------------------------------
add_executable(ekf_fusion_node src/ekf_fusion_node.cpp)
target_link_libraries(ekf_fusion_node ekf_core)
ament_target_dependencies(ekf_fusion_node
  rclcpp nav_msgs sensor_msgs geometry_msgs tf2 tf2_ros tf2_geometry_msgs)

# --- Offline evaluation (no ROS dependencies) ---------------------------------
add_executable(offline_eval eval/offline_eval.cpp)
target_link_libraries(offline_eval ekf_core)

install(TARGETS ekf_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib)
install(TARGETS ekf_fusion_node offline_eval
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

# --- Tests ---------------------------------------------------------------------
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_ekf test/test_ekf.cpp)
  target_link_libraries(test_ekf ekf_core)
endif()

ament_package()
