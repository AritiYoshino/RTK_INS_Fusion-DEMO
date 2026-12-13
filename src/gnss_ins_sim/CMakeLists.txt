cmake_minimum_required(VERSION 3.20)
project(gnss_ins_sim)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

option(GNSS_INS_WITH_ROS "Build ROS 2 nodes and recording adapters" ON)
find_package(Eigen3 REQUIRED)

function(core_library target)
  add_library(${target} STATIC ${ARGN})
  target_compile_features(${target} PUBLIC cxx_std_17)
  target_include_directories(${target} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
  target_link_libraries(${target} PUBLIC Eigen3::Eigen)
endfunction()

core_library(navigation_core
  src/navigation/geodesy.cpp
  src/navigation/ins_mechanization.cpp)
core_library(gnss_core
  src/gnss/ephemeris.cpp
  src/gnss/observation_model.cpp
  src/gnss/positioning.cpp
  src/gnss/tracking.cpp)
core_library(gnss_ins_core
  src/fusion/algorithms/eskf_core.cpp
  src/fusion/algorithms/fusion_method.cpp
  src/fusion/algorithms/gnss_update_factory.cpp
  src/fusion/algorithms/gnss_update_ekf.cpp
  src/fusion/algorithms/gnss_update_iekf.cpp
  src/fusion/algorithms/gnss_update_robust_adaptive.cpp
  src/fusion/algorithms/gnss_update_complementary.cpp
  src/fusion/algorithms/gnss_update_sigma_point.cpp
  src/fusion/algorithms/gnss_update_stkf.cpp
  src/fusion/algorithms/tight_fusion.cpp
  src/fusion/algorithms/tight_geometry.cpp
  src/fusion/algorithms/tight_kalman.cpp
  src/fusion/algorithms/tight_sigma.cpp
  src/fusion/algorithms/tight_graph.cpp
  src/fusion/algorithms/propagation.cpp
  src/fusion/algorithms/tight_observations.cpp
  src/fusion/algorithms/tight_backend.cpp
  src/fusion/gps_carrier.cpp
  src/fusion/integer_ambiguities.cpp
  src/fusion/fusion_engine.cpp
  src/fusion/initialization.cpp
  src/synchronization/time_synchronizer.cpp
  src/navigation/gnss_ins_estimator.cpp)
target_link_libraries(gnss_ins_core PUBLIC navigation_core gnss_core)

set(core_tests test_gps_tight_coupling test_fusion_engine)
if(NOT GNSS_INS_WITH_ROS)
  include(CTest)
  if(BUILD_TESTING)
    find_package(GTest REQUIRED)
    include(GoogleTest)
    foreach(test IN LISTS core_tests)
      add_executable(${test} test/${test}.cpp)
      target_link_libraries(${test} PRIVATE gnss_ins_core GTest::gtest_main)
      gtest_discover_tests(${test})
    endforeach()
  endif()
  return()
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(JSONCPP REQUIRED IMPORTED_TARGET jsoncpp)
ament_python_install_package(gnss_ins_config)

# A private JsonCpp dependency remains inside the installed adapter. Consumers
# of the core targets only need Eigen, even when using the ROS installation.
set_target_properties(gnss_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
add_library(urbannav_adapter SHARED src/adapters/urbannav.cpp)
target_link_libraries(urbannav_adapter PUBLIC gnss_core PRIVATE PkgConfig::JSONCPP)

add_library(ros_adapters STATIC src/ros/message_converter.cpp src/ros/parameters.cpp)
target_link_libraries(ros_adapters gnss_ins_core)
target_include_directories(ros_adapters PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src/ros)
ament_target_dependencies(ros_adapters rclcpp sensor_msgs std_msgs nav_msgs geometry_msgs builtin_interfaces)

add_executable(gnss_ins_replay
  src/replay/main.cpp
  src/replay/replay_node.cpp
  src/replay/replay_node_playback.cpp
  src/replay/replay_node_publishers.cpp
  src/replay/replay_node_csv.cpp
  src/data/dataset.cpp)
target_link_libraries(gnss_ins_replay ros_adapters)
ament_target_dependencies(gnss_ins_replay rcl_interfaces)

add_executable(gnss_ins_fusion
  src/fusion/fusion_node.cpp
  src/ros/fusion_publisher.cpp
  src/ros/urbannav_source.cpp)
target_link_libraries(gnss_ins_fusion ros_adapters urbannav_adapter)
ament_target_dependencies(gnss_ins_fusion rosbag2_cpp)

add_executable(gnss_ins_truth_path src/ros/truth_path_node.cpp)
target_compile_features(gnss_ins_truth_path PRIVATE cxx_std_17)
ament_target_dependencies(gnss_ins_truth_path rclcpp nav_msgs geometry_msgs builtin_interfaces)

install(TARGETS navigation_core gnss_core gnss_ins_core urbannav_adapter EXPORT export_core
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
ament_export_targets(export_core HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3)
install(TARGETS gnss_ins_replay gnss_ins_fusion gnss_ins_truth_path DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME}
  PATTERN __pycache__ EXCLUDE)
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../../config/
  DESTINATION share/${PROJECT_NAME}/config)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  foreach(test IN LISTS core_tests)
    ament_add_gtest(${test} test/${test}.cpp)
    target_link_libraries(${test} gnss_ins_core)
  endforeach()
  ament_add_gtest(test_urbannav test/test_urbannav.cpp)
  target_link_libraries(test_urbannav urbannav_adapter)
  ament_add_gtest(test_message_converter test/test_message_converter.cpp)
  target_link_libraries(test_message_converter ros_adapters)
  ament_add_pytest_test(test_ros_replay test/test_ros_replay.py
    ENV REPLAY_EXECUTABLE=$<TARGET_FILE:gnss_ins_replay>)
  ament_add_pytest_test(test_ros_topics test/test_ros_topics.py)
  ament_add_pytest_test(test_config test/test_config.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR})
endif()

ament_package()
