cmake_minimum_required(VERSION 3.16)
project(i7f_isolated_candidates LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(Eigen3 REQUIRED)
get_filename_component(ESKF_PACKAGE "${CMAKE_CURRENT_SOURCE_DIR}/../../.." ABSOLUTE)
add_executable(i7f_candidates
  fusion_candidates.cpp test_candidates.cpp
  "${ESKF_PACKAGE}/src/kalman_filter/eskf_state.cpp"
  "${ESKF_PACKAGE}/src/kalman_filter/imu_propagation.cpp"
  "${ESKF_PACKAGE}/src/kalman_filter/covariance.cpp"
  "${ESKF_PACKAGE}/src/kalman_filter/eskf_filter.cpp"
  "${ESKF_PACKAGE}/src/measurements/lidar_pose.cpp"
  "${ESKF_PACKAGE}/src/measurements/wheel_velocity.cpp"
  "${ESKF_PACKAGE}/src/measurements/optical_velocity.cpp"
  "${ESKF_PACKAGE}/src/measurements/gnss_position.cpp"
  "${ESKF_PACKAGE}/src/delayed_replay.cpp")
target_include_directories(i7f_candidates PRIVATE "${ESKF_PACKAGE}/include" "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(i7f_candidates PRIVATE Eigen3::Eigen)
target_compile_options(i7f_candidates PRIVATE -Wall -Wextra -Wpedantic)

add_executable(i7g_full_capture_replay
  fusion_candidates.cpp ../i7g/replay_full_capture.cpp
  "${ESKF_PACKAGE}/src/kalman_filter/eskf_state.cpp"
  "${ESKF_PACKAGE}/src/kalman_filter/imu_propagation.cpp"
  "${ESKF_PACKAGE}/src/kalman_filter/covariance.cpp"
  "${ESKF_PACKAGE}/src/kalman_filter/eskf_filter.cpp"
  "${ESKF_PACKAGE}/src/measurements/lidar_pose.cpp"
  "${ESKF_PACKAGE}/src/measurements/wheel_velocity.cpp"
  "${ESKF_PACKAGE}/src/measurements/optical_velocity.cpp"
  "${ESKF_PACKAGE}/src/measurements/gnss_position.cpp"
  "${ESKF_PACKAGE}/src/delayed_replay.cpp")
target_include_directories(i7g_full_capture_replay PRIVATE
  "${ESKF_PACKAGE}/include" "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(i7g_full_capture_replay PRIVATE Eigen3::Eigen)
target_compile_options(i7g_full_capture_replay PRIVATE -Wall -Wextra -Wpedantic)

add_executable(i7f_motion
  motion_ablation.cpp
  "${ESKF_PACKAGE}/src/kalman_filter/eskf_state.cpp"
  "${ESKF_PACKAGE}/src/kalman_filter/imu_propagation.cpp"
  "${ESKF_PACKAGE}/src/kalman_filter/covariance.cpp"
  "${ESKF_PACKAGE}/src/kalman_filter/eskf_filter.cpp"
  "${ESKF_PACKAGE}/src/measurements/lidar_pose.cpp"
  "${ESKF_PACKAGE}/src/measurements/wheel_velocity.cpp"
  "${ESKF_PACKAGE}/src/measurements/optical_velocity.cpp"
  "${ESKF_PACKAGE}/src/measurements/gnss_position.cpp"
  "${ESKF_PACKAGE}/src/delayed_replay.cpp")
target_include_directories(i7f_motion PRIVATE "${ESKF_PACKAGE}/include")
target_link_libraries(i7f_motion PRIVATE Eigen3::Eigen)
target_compile_options(i7f_motion PRIVATE -Wall -Wextra -Wpedantic)
