cmake_minimum_required(VERSION 3.8)
project(lidar_ndt)

# ============================================================
# Compiler
# ============================================================

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wno-unknown-pragmas)
endif()

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# ============================================================
# Paths
# ============================================================

set(SOURCE_PATH ${CMAKE_CURRENT_SOURCE_DIR}/)
set(YAML_PATH   ${CMAKE_CURRENT_SOURCE_DIR}/config/lidar_ndt_param.yaml)
set(LOG_PATH    ${CMAKE_CURRENT_SOURCE_DIR}/log/)

configure_file(
  ${CMAKE_CURRENT_SOURCE_DIR}/include/find_param_path.h.in
  ${CMAKE_CURRENT_SOURCE_DIR}/include/find_param_path.h
)

# ============================================================
# Options
# ============================================================

option(USE_CUDA
  "Enable CUDA NDT backend"
  ON
)
option(BUILD_GICP_EXPERIMENTS "Enable opt-in I10 G1/G2 orchestration" OFF)
option(BUILD_NDT_TESTS "Build lidar NDT regression tests" OFF)

# ============================================================
# Dependencies
# ============================================================

find_package(ament_cmake_auto REQUIRED)
find_package(OpenMP REQUIRED)
find_package(Eigen3 REQUIRED)

ament_auto_find_build_dependencies()

# ============================================================
# Main library
# ============================================================

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/common.cpp
  src/ndt_registration.cpp
  src/ndt_process.cpp
  src/ndt_component_node.cpp
  src/local_map_manager.cpp
  src/runtime_profiling.cpp
  src/research_snapshot_capture.cpp
)

target_compile_options(${PROJECT_NAME}
  PRIVATE
    $<$<CONFIG:Release>:-O3>
)

target_link_libraries(${PROJECT_NAME}
  OpenMP::OpenMP_CXX
  Eigen3::Eigen
)

if(BUILD_GICP_EXPERIMENTS)
  find_package(eskf_lidar_experimental CONFIG REQUIRED)
  target_sources(${PROJECT_NAME} PRIVATE src/experimental_registration.cpp)
  target_link_libraries(${PROJECT_NAME} eskf_lidar::eskf_lidar_experimental)
  target_compile_definitions(${PROJECT_NAME} PUBLIC LIDAR_GICP_EXPERIMENTS)

  # Offline fixed Scan/ROI/Seed research harness. Kept out of normal builds.
  ament_auto_add_executable(fixed_frontend_compare
    ${CMAKE_CURRENT_SOURCE_DIR}/../../research/i10p5/fixed_frontend_compare.cpp
  )
  target_link_libraries(fixed_frontend_compare ${PROJECT_NAME})
  find_package(fmt REQUIRED)
  find_package(param_management_cpp REQUIRED)
  target_link_libraries(fixed_frontend_compare fmt::fmt param_management_cpp::param_management_cpp)
endif()

# ============================================================
# CUDA NDT backend
# ============================================================

if(USE_CUDA)

  message(STATUS "lidar_ndt: CUDA-NDT backend ENABLED")

  find_package(ndt_gpu_matcher REQUIRED)

  target_link_libraries(${PROJECT_NAME}
    ndt_gpu_matcher::ndt_gpu_matcher
  )

  target_compile_definitions(${PROJECT_NAME}
    PRIVATE
      USE_CUDA_NDT
      USE_CUDA
  )

else()

  message(STATUS "lidar_ndt: CUDA-NDT backend DISABLED")

endif()

# ============================================================
# ROS2 component
# ============================================================

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "NDTComponent"
  EXECUTABLE ${PROJECT_NAME}_node
)

if(BUILD_TESTING AND BUILD_NDT_TESTS)
  add_executable(cuda_measurement_policy_test test/test_cuda_measurement_policy.cpp)
  target_link_libraries(cuda_measurement_policy_test ${PROJECT_NAME} Eigen3::Eigen)
  target_include_directories(cuda_measurement_policy_test PRIVATE include)
  add_test(NAME cuda_measurement_policy_test COMMAND cuda_measurement_policy_test)
  add_executable(cpu_measurement_policy_test test/test_cpu_measurement_policy.cpp)
  target_link_libraries(cpu_measurement_policy_test ${PROJECT_NAME} Eigen3::Eigen)
  target_include_directories(cpu_measurement_policy_test PRIVATE include)
  add_test(NAME cpu_measurement_policy_test COMMAND cpu_measurement_policy_test)
  add_executable(cpu_target_lifecycle_test test/test_cpu_target_lifecycle.cpp)
  target_link_libraries(cpu_target_lifecycle_test ${PROJECT_NAME} Eigen3::Eigen)
  target_include_directories(cpu_target_lifecycle_test PRIVATE include)
  add_test(NAME cpu_target_lifecycle_test COMMAND cpu_target_lifecycle_test)
  if(BUILD_GICP_EXPERIMENTS)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(experimental_registration_test test/test_experimental_registration.cpp)
    target_link_libraries(experimental_registration_test ${PROJECT_NAME})
  endif()
  find_package(spdlog REQUIRED)
  add_executable(map_collection_equivalence_test test/test_map_collection_equivalence.cpp)
  target_link_libraries(map_collection_equivalence_test ${PROJECT_NAME} Eigen3::Eigen spdlog::spdlog)
  target_include_directories(map_collection_equivalence_test PRIVATE include)
  add_test(NAME map_collection_equivalence_test COMMAND map_collection_equivalence_test)
  # Test the library just built, even when an older parent overlay is sourced.
  set(_ndt_test_env "LD_LIBRARY_PATH=$<TARGET_FILE_DIR:${PROJECT_NAME}>:$ENV{LD_LIBRARY_PATH}")
  set_tests_properties(cuda_measurement_policy_test cpu_measurement_policy_test
    cpu_target_lifecycle_test map_collection_equivalence_test PROPERTIES ENVIRONMENT "${_ndt_test_env}")
  if(BUILD_GICP_EXPERIMENTS)
    set_tests_properties(experimental_registration_test PROPERTIES ENVIRONMENT "${_ndt_test_env}")
  endif()
endif()

# ============================================================
# Package
# ============================================================

ament_auto_package(
  INSTALL_TO_SHARE launch config
  USE_SCOPED_HEADER_INSTALL_DIR
)
