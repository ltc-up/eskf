cmake_minimum_required(VERSION 3.22)
project(eskf_localizer LANGUAGES C CXX)
# Delayed wheel updates replay the IMU history at sensor rate.
if(NOT CMAKE_CONFIGURATION_TYPES AND NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)


find_package(ament_cmake_auto REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rosidl_default_generators REQUIRED)
ament_auto_find_build_dependencies(REQUIRED
  rclcpp rcl_interfaces std_srvs std_msgs sensor_msgs geometry_msgs nav_msgs
  diagnostic_msgs tf2 tf2_ros tf2_msgs vectornav_msgs eav25_bsu_msgs eav26_bsu_msgs builtin_interfaces
)

# Jazzy rosidl_adapter splits non-ASCII build paths in file(STRINGS).
# Keep its service generation, but read the generated path list as UTF-8.
if(CMAKE_CURRENT_BINARY_DIR MATCHES "[^ -~]")
  find_package(rosidl_adapter REQUIRED)
  function(rosidl_adapt_interfaces output arguments)
    _rosidl_adapt_interfaces(tuples "${arguments}" ${ARGN})
    cmake_parse_arguments(adapter "" "TARGET" "" ${ARGN})
    file(STRINGS "${CMAKE_CURRENT_BINARY_DIR}/rosidl_adapter/${adapter_TARGET}.idls"
         tuples ENCODING UTF-8)
    set(${output} ${tuples} PARENT_SCOPE)
  endfunction()
endif()

# Only the ROS interfaces, executable and deployment files are installed.
rosidl_generate_interfaces(${PROJECT_NAME} "srv/SetSensorModes.srv" "srv/GetHistoricalPose.srv"
  "srv/Relocalize.srv"
  DEPENDENCIES builtin_interfaces geometry_msgs)
add_library(eskf_core STATIC
  src/estimation/radar_motion.cpp
  src/estimation/output_predictor.cpp
  src/estimation/ndt_stuck_gate.cpp
  src/estimation/ndt_profile_metadata_reader.cpp
  src/estimation/correction_smoother.cpp
  src/kalman_filter/eskf_state.cpp
  src/kalman_filter/imu_propagation.cpp
  src/kalman_filter/covariance.cpp
  src/kalman_filter/eskf_filter.cpp
  src/estimation/delayed_replay.cpp
  src/estimation/stationary_detection.cpp
  src/measurements/stationary_constraint.cpp
  src/measurements/lidar_pose.cpp
  src/measurements/gnss_position.cpp
  src/measurements/optical_velocity.cpp
  src/measurements/wheel_velocity.cpp
  src/measurements/radar_velocity.cpp
  src/manager/lidar_observation_manager.cpp
  src/manager/imu_input_manager.cpp
  src/manager/velocity_input_manager.cpp
  src/manager/initialization_manager.cpp
  src/manager/sensor_mode_manager.cpp
  src/manager/state_machine.cpp
  src/estimation/state_estimator.cpp
)
target_include_directories(eskf_core PUBLIC "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>")
target_link_libraries(eskf_core Eigen3::Eigen)
option(ESKF_FA74_RESEARCH "Deprecated compatibility flag (no model selection)" OFF)
if(ESKF_FA74_RESEARCH)
  message(WARNING "FA74 is per estimator. Select nhc.directional_contact explicitly.")
endif()
add_library(eskf_ros STATIC
  src/adapters/imu_adapter.cpp
  src/adapters/gnss_adapter.cpp
  src/adapters/lidar_pose_adapter.cpp
  src/adapters/velocity_adapter.cpp
  src/adapters/radar_adapter.cpp
  src/adapters/extrinsics_manager.cpp
  src/adapters/output_adapter.cpp
  src/ros/diagnostics.cpp
  src/ros/eskf_node.cpp
  src/ros/node_configuration.cpp
  src/ros/node_diagnostics.cpp
  src/ros/node_output.cpp
)
target_include_directories(eskf_ros PUBLIC "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>")
target_link_libraries(eskf_ros eskf_core Eigen3::Eigen)
ament_target_dependencies(eskf_ros ${${PROJECT_NAME}_FOUND_BUILD_DEPENDS})
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(eskf_ros "${cpp_typesupport_target}")
ament_auto_add_executable(eskf_node src/main.cpp)
target_link_libraries(eskf_node eskf_ros)
# Standalone opt-in research pairing target, never a production output route.
ament_auto_add_executable(eskf_d_pair_gate src/ros/d_pair_gate_node.cpp)
target_include_directories(eskf_d_pair_gate PRIVATE include)
target_link_libraries(eskf_d_pair_gate Eigen3::Eigen)
ament_target_dependencies(eskf_d_pair_gate rclcpp nav_msgs diagnostic_msgs)
foreach(target eskf_core eskf_ros eskf_node)
  target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
endforeach()
if(BUILD_TESTING)
  add_executable(radar_native test/fa26/native.cpp)
  target_link_libraries(radar_native eskf_core Eigen3::Eigen)
  add_executable(radar_fits test/fa26/fits.cpp)
  target_link_libraries(radar_fits eskf_ros Eigen3::Eigen)
  ament_target_dependencies(radar_fits rclcpp sensor_msgs tf2_msgs tf2 geometry_msgs eav25_bsu_msgs eav26_bsu_msgs)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_lidar_manager test/test_lidar_manager.cpp)
  target_link_libraries(test_lidar_manager eskf_core Eigen3::Eigen)
  ament_add_gtest(test_fa74 test/test_fa74.cpp)
  target_link_libraries(test_fa74 eskf_core Eigen3::Eigen)
  ament_add_gtest(test_core test/test_core.cpp)
  target_link_libraries(test_core eskf_core Eigen3::Eigen)
  ament_add_gtest(test_stationary test/test_stationary.cpp)
  target_link_libraries(test_stationary eskf_core Eigen3::Eigen)
  ament_add_gtest(test_adapters test/test_adapters.cpp ENV ROS_AUTOMATIC_DISCOVERY_RANGE=OFF)
  ament_add_gtest(test_radar test/test_radar.cpp ENV ROS_AUTOMATIC_DISCOVERY_RANGE=OFF)
  target_link_libraries(test_radar eskf_ros Eigen3::Eigen)
  ament_target_dependencies(test_radar sensor_msgs tf2_msgs tf2 geometry_msgs)
  ament_add_gtest(test_fa57 test/test_fa57.cpp)
  target_link_libraries(test_fa57 eskf_core Eigen3::Eigen)
  ament_add_gtest(test_fa52 test/test_fa52.cpp)
  target_link_libraries(test_fa52 eskf_core Eigen3::Eigen)
  target_link_libraries(test_adapters eskf_ros Eigen3::Eigen)
  ament_target_dependencies(test_adapters sensor_msgs geometry_msgs vectornav_msgs eav25_bsu_msgs eav26_bsu_msgs)
endif()
# ament_auto_package would export all hand-written headers under include/.
install(TARGETS eskf_node eskf_d_pair_gate DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch media DESTINATION share/${PROJECT_NAME})
ament_export_dependencies(rosidl_default_runtime)
ament_package()
