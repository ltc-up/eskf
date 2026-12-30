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
  src/kalman_filter/eskf_state.cpp
  src/kalman_filter/imu_propagation.cpp
  src/kalman_filter/eskf_filter.cpp
  src/estimation/delayed_replay.cpp
  src/estimation/radar_handoff.cpp
  src/manager/imu_input_manager.cpp
  src/manager/velocity_input_manager.cpp
  src/manager/initialization_manager.cpp
  src/manager/state_machine.cpp
  src/estimation/state_estimator.cpp
)
target_include_directories(eskf_core PUBLIC "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>")
target_link_libraries(eskf_core Eigen3::Eigen)
add_library(eskf_ros STATIC
  src/adapters/position_adapters.cpp
  src/adapters/velocity_adapter.cpp
  src/adapters/radar_adapter.cpp
  src/adapters/extrinsics_manager.cpp
  src/adapters/output_adapter.cpp
  src/ros/diagnostics.cpp
  src/ros/eskf_node.cpp
  src/ros/node_configuration.cpp
  src/ros/node_output.cpp
)
target_include_directories(eskf_ros PUBLIC "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>")
target_link_libraries(eskf_ros eskf_core Eigen3::Eigen)
ament_target_dependencies(eskf_ros ${${PROJECT_NAME}_FOUND_BUILD_DEPENDS})
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(eskf_ros "${cpp_typesupport_target}")
ament_auto_add_executable(eskf_node src/main.cpp)
target_link_libraries(eskf_node eskf_ros)
# Research-only D consumer validation. The normal production build has no
# pairing executable; unit tests still exercise the same implementation.
option(ESKF_BUILD_RESEARCH_D_PAIR_GATE "Build isolated D pairing validator" OFF)
# Install explicit capability metadata even when OFF. An incremental
# installation may leave an old research executable in the prefix.
file(GENERATE OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/research_d_pair_gate.enabled"
  CONTENT "$<IF:$<BOOL:${ESKF_BUILD_RESEARCH_D_PAIR_GATE}>,ON,OFF>\n")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/research_d_pair_gate.enabled"
  DESTINATION share/${PROJECT_NAME})
if(ESKF_BUILD_RESEARCH_D_PAIR_GATE)
  ament_auto_add_executable(eskf_d_pair_gate test/research/d_pair_gate_node.cpp)
  target_link_libraries(eskf_d_pair_gate Eigen3::Eigen)
  ament_target_dependencies(eskf_d_pair_gate rclcpp nav_msgs diagnostic_msgs)
  install(TARGETS eskf_d_pair_gate DESTINATION lib/${PROJECT_NAME})
endif()
foreach(target eskf_core eskf_ros eskf_node)
  target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
endforeach()
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME test_research_gate_launch
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/test_research_gate_launch.py")
  ament_add_gtest(test_startup test/test_startup.cpp APPEND_LIBRARY_DIRS "${CMAKE_CURRENT_BINARY_DIR}" ENV ROS_AUTOMATIC_DISCOVERY_RANGE=OFF)
  target_compile_definitions(test_startup PRIVATE CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")
  target_link_libraries(test_startup eskf_ros)
  ament_add_gtest(test_lidar test/test_lidar.cpp)
  target_link_libraries(test_lidar eskf_core Eigen3::Eigen)
  ament_add_gtest(test_fa75 test/test_fa75.cpp)
  target_link_libraries(test_fa75 eskf_core Eigen3::Eigen)
  ament_add_gtest(test_fa74 test/test_fa74.cpp)
  target_link_libraries(test_fa74 eskf_core Eigen3::Eigen)
  ament_add_gtest(test_core test/test_core.cpp)
  target_link_libraries(test_core eskf_core Eigen3::Eigen)
  ament_add_gtest(test_adapters test/test_adapters.cpp APPEND_LIBRARY_DIRS "${CMAKE_CURRENT_BINARY_DIR}" ENV ROS_AUTOMATIC_DISCOVERY_RANGE=OFF)
  ament_add_gtest(test_radar test/test_radar.cpp ENV ROS_AUTOMATIC_DISCOVERY_RANGE=OFF)
  target_link_libraries(test_radar eskf_ros Eigen3::Eigen)
  ament_target_dependencies(test_radar sensor_msgs tf2_msgs tf2 geometry_msgs)
  ament_add_gtest(test_fa57 test/test_fa57.cpp)
  target_link_libraries(test_fa57 eskf_core Eigen3::Eigen)
  target_link_libraries(test_adapters eskf_ros Eigen3::Eigen)
  ament_target_dependencies(test_adapters sensor_msgs geometry_msgs vectornav_msgs eav25_bsu_msgs eav26_bsu_msgs)
endif()
# ament_auto_package would export all hand-written headers under include/.
install(TARGETS eskf_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch media DESTINATION share/${PROJECT_NAME})
ament_export_dependencies(rosidl_default_runtime)
ament_package()
