cmake_minimum_required(VERSION 3.8)
project(gnss_ins_sim)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(Eigen3 REQUIRED)

# Reusable navigation algorithms, shared by both ROS nodes.
add_library(gnss_ins_core STATIC
  src/fusion/algorithms/eskf_core.cpp
  src/fusion/algorithms/fusion_method.cpp
  src/fusion/algorithms/gnss_update_factory.cpp
  src/fusion/algorithms/gnss_update_ekf.cpp
  src/fusion/algorithms/gnss_update_iekf.cpp
  src/fusion/algorithms/gnss_update_robust_adaptive.cpp
  src/fusion/algorithms/gnss_update_complementary.cpp
  src/fusion/algorithms/gnss_update_sigma_point.cpp
  src/fusion/algorithms/gnss_update_stkf.cpp
  src/navigation/gnss_ins_estimator.cpp
  src/navigation/ins_mechanization.cpp
  src/navigation/geodesy.cpp
)
target_compile_features(gnss_ins_core PUBLIC cxx_std_17)
target_include_directories(gnss_ins_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(gnss_ins_core PUBLIC Eigen3::Eigen)

# File replay adapter and dataset readers.
add_executable(gnss_ins_replay
  src/replay/main.cpp
  src/replay/replay_node.cpp
  src/replay/replay_node_playback.cpp
  src/replay/replay_node_publishers.cpp
  src/replay/replay_node_csv.cpp
  src/data/dataset.cpp
)
# Live ROS topic fusion adapter.
add_executable(gnss_ins_fusion
  src/fusion/fusion_node.cpp
)
target_compile_features(gnss_ins_replay PUBLIC cxx_std_17)
target_include_directories(gnss_ins_replay PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(gnss_ins_replay gnss_ins_core)
ament_target_dependencies(gnss_ins_replay
  rclcpp rcl_interfaces sensor_msgs nav_msgs geometry_msgs builtin_interfaces)

target_compile_features(gnss_ins_fusion PUBLIC cxx_std_17)
target_include_directories(gnss_ins_fusion PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(gnss_ins_fusion gnss_ins_core)
ament_target_dependencies(gnss_ins_fusion
  rclcpp sensor_msgs nav_msgs geometry_msgs builtin_interfaces)

install(TARGETS gnss_ins_core gnss_ins_replay gnss_ins_fusion DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../../config/
  DESTINATION share/${PROJECT_NAME}/config)

ament_package()
