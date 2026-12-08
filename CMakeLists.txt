cmake_minimum_required(VERSION 3.8)
project(eskf_localizer)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)
find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rosidl_default_generators REQUIRED)
foreach(dep rclcpp std_srvs std_msgs sensor_msgs geometry_msgs nav_msgs diagnostic_msgs tf2 tf2_ros vectornav_msgs eav25_bsu_msgs eav26_bsu_msgs builtin_interfaces)
  find_package(${dep} REQUIRED)
endforeach()
rosidl_generate_interfaces(${PROJECT_NAME} "msg/LidarMatch.idl" "srv/SetSensorModes.idl" "srv/GetHistoricalPose.idl"
  "srv/Relocalize.idl"
  DEPENDENCIES builtin_interfaces geometry_msgs)
add_library(eskf_core
  src/kalman_filter/eskf_state.cpp src/kalman_filter/imu_propagation.cpp src/kalman_filter/covariance.cpp src/kalman_filter/eskf_filter.cpp src/delayed_replay.cpp
  src/measurements/lidar_pose.cpp src/measurements/gnss_position.cpp src/measurements/optical_velocity.cpp src/measurements/wheel_velocity.cpp
  src/manager/lidar_observation_manager.cpp src/manager/imu_input_manager.cpp src/manager/velocity_input_manager.cpp src/manager/initialization_manager.cpp src/manager/sensor_mode_manager.cpp src/manager/state_machine.cpp src/state_estimator.cpp src/output_predictor.cpp
  src/sim8_credibility_supervisor.cpp)
target_include_directories(eskf_core PUBLIC include)
target_link_libraries(eskf_core Eigen3::Eigen)
# I8-A research candidate links the production math/replay library, but the
# production node never links or instantiates this optional fusion route.
add_library(eskf_periodic_candidate src/periodic_fusion_candidate.cpp)
target_include_directories(eskf_periodic_candidate PUBLIC include)
target_link_libraries(eskf_periodic_candidate PUBLIC eskf_core Eigen3::Eigen)
add_library(eskf_ros
  src/adapters/sensor_adapter.cpp src/adapters/imu_adapter.cpp src/adapters/gnss_adapter.cpp
  src/adapters/lidar_pose_adapter.cpp src/adapters/velocity_adapter.cpp src/adapters/extrinsics_manager.cpp
  src/adapters/output_adapter.cpp src/diagnostics.cpp src/eskf_node.cpp)
target_include_directories(eskf_ros PUBLIC include)
target_link_libraries(eskf_ros eskf_core Eigen3::Eigen)
ament_target_dependencies(eskf_ros rclcpp std_srvs std_msgs sensor_msgs geometry_msgs nav_msgs diagnostic_msgs tf2 tf2_ros vectornav_msgs eav25_bsu_msgs eav26_bsu_msgs builtin_interfaces)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(eskf_ros "${cpp_typesupport_target}")
add_executable(eskf_node src/main.cpp)
target_link_libraries(eskf_node eskf_ros)
ament_target_dependencies(eskf_node rclcpp)
install(TARGETS eskf_core eskf_ros DESTINATION lib)
install(TARGETS eskf_periodic_candidate DESTINATION lib)
install(TARGETS eskf_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_lidar_manager test/test_lidar_manager.cpp)
  target_link_libraries(test_lidar_manager eskf_core Eigen3::Eigen)
  ament_add_gtest(test_core test/test_core.cpp)
  target_link_libraries(test_core eskf_core Eigen3::Eigen)
  ament_add_gtest(test_sim8_supervisor test/test_sim8_supervisor.cpp)
  target_link_libraries(test_sim8_supervisor eskf_core Eigen3::Eigen)
  ament_add_gtest(test_sim8_c1 test/test_sim8_c1.cpp)
  target_link_libraries(test_sim8_c1 eskf_core Eigen3::Eigen)
  ament_add_gtest(test_sim8_c2 test/test_sim8_c2.cpp)
  target_link_libraries(test_sim8_c2 eskf_core Eigen3::Eigen)
  ament_add_gtest(test_sim8_fixed test/test_sim8_fixed.cpp)
  target_link_libraries(test_sim8_fixed eskf_core Eigen3::Eigen)
  ament_add_gtest(test_adapters test/test_adapters.cpp)
  target_link_libraries(test_adapters eskf_ros Eigen3::Eigen)
  ament_target_dependencies(test_adapters sensor_msgs geometry_msgs vectornav_msgs eav25_bsu_msgs eav26_bsu_msgs)
  ament_add_gtest(test_periodic_candidate test/test_periodic_candidate.cpp)
  target_link_libraries(test_periodic_candidate eskf_periodic_candidate Eigen3::Eigen)
  ament_add_gtest(test_converter_speed_filter test/test_converter_speed_filter.cpp)
  target_link_libraries(test_converter_speed_filter Eigen3::Eigen)
  # Offline-only I7-G causal-data entry; building it never starts a replay.
  add_executable(i8a3_replay
    research/i6_9c_loop10/i8a_periodic_fusion/replay_i8a3.cpp
    research/i6_9c_loop10/i7f/fusion_candidates.cpp)
  target_include_directories(i8a3_replay PRIVATE include research/i6_9c_loop10/i7f)
  target_link_libraries(i8a3_replay eskf_periodic_candidate Eigen3::Eigen)
  add_executable(i8b2_replay
    research/i6_9c_loop10/i8a_periodic_fusion/replay_i8b2.cpp)
  target_include_directories(i8b2_replay PRIVATE include
    research/i6_9c_loop10/i8a_periodic_fusion)
  target_link_libraries(i8b2_replay eskf_core Eigen3::Eigen)
endif()
option(BUILD_LIDAR_EXPERIMENTS "Build independent I10 lidar research libraries" OFF)
if(BUILD_LIDAR_EXPERIMENTS)
  add_subdirectory(experimental/lidar)
endif()
ament_package()
