#include "lidar_ndt/ndt_process.h"
#include "lidar_ndt/ndt_registration.h"
#include "lidar_ndt/common.h"
#include "lidar_ndt/enu2lla.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <numeric>
#include <omp.h>
#include <pcl/PointIndices.h>
#include <pcl/filters/extract_indices.h>
#include <random>
#include <vector>

#ifdef USE_CUDA
#include <cuda_runtime.h>
#endif

namespace a2rl_lidar_ndt
{

NDTProcess::NDTProcess()
{
  // Bound OpenMP work so map updates and matching do not oversubscribe the host.
  try {
    clipping_radius_ = yaml_config["clipping_radius"].as<double>();
    current_scan_clipping_height_ = yaml_config["current_scan_clipping_height"].as<double>();
    current_scan_clipping_height_min_ =
      yaml_config["current_scan_clipping_height_min"].as<double>();
    leaf_size_ = yaml_config["leaf_size"].as<double>();
    resolution_ = yaml_config["resolution"].as<double>();
    epsilon_ = yaml_config["epsilon"].as<double>();
    max_iterations_ = yaml_config["max_iteration"].as<int>();
    step_size_ = yaml_config["step_size"].as<double>();
    use_gpu_ndt_ = yaml_config["use_gpu_ndt"].as<bool>();
    downsample_keep_num_ = yaml_config["downsample_keep_num"].as<int>();
  } catch (YAML::Exception & e) {
    printColor(RED, std::string("YAML::Exception: ") + e.what(), log_path);
    printColor(RED, "Lidar external params was not found in full", log_path);
  }
  // Source preprocessing uses the configured production crop box.
  try {
    use_cropbox_ = yaml_config["use_cropbox"].as<bool>();
    cropbox_min_x_ = yaml_config["cropbox_min_x"].as<double>();
    cropbox_max_x_ = yaml_config["cropbox_max_x"].as<double>();
    cropbox_min_y_ = yaml_config["cropbox_min_y"].as<double>();
    cropbox_max_y_ = yaml_config["cropbox_max_y"].as<double>();
    cropbox_min_z_ = yaml_config["cropbox_min_z"].as<double>();
    cropbox_max_z_ = yaml_config["cropbox_max_z"].as<double>();
  } catch (YAML::Exception & e) {
    printColor(RED, std::string("YAML::Exception: ") + e.what(), log_path);
    printColor(RED, "Lidar cropbox params was not found in full", log_path);
    use_cropbox_ = false;
  }
  local_point_cloud_map_filtered_ =
    std::make_shared<pcl::PointCloud<a2rl_lidar_ndt::LidarPointType>>();
  local_point_cloud_scan_filtered_ =
    std::make_shared<pcl::PointCloud<a2rl_lidar_ndt::LidarPointType>>();

  // 地图坐标系到UTM的变换
  transform_PCMtoN_.setIdentity();
  // 计算点云地图到 UTM坐标系 的变换
  double pcd_origin_latitude = 0.0, pcd_origin_longitude = 0.0, pcd_origin_altitude = 0.0;
  try {
    pcd_origin_latitude = yaml_config["pcd_origin_latitude"].as<double>();
    pcd_origin_longitude = yaml_config["pcd_origin_longitude"].as<double>();
    pcd_origin_altitude = yaml_config["pcd_origin_altitude"].as<double>();
  } catch (...) {
    printColor(RED, "Failed to read pcd origin parameters, using (0,0,0).", log_path);
  }
  double gps_enu[3] = {0, 0, 0};
  double gps_in_lla[3] = {pcd_origin_latitude, pcd_origin_longitude, pcd_origin_altitude};
  WgsConversions::lla2enu(gps_enu, gps_in_lla, RTK_REF_POINT);

  // 注意 UTM 和地图坐标系都是东北天
  transform_PCMtoUTM_.setIdentity();
  transform_PCMtoUTM_.pretranslate(Eigen::Vector3f(gps_enu[0], gps_enu[1], gps_enu[2]));

  transform_PCMtoN_ = transform_PCMtoUTM_;   // 将地图系到 ENU 的变换赋给实际使用的变量

  // Reuse ndt_test's explicit selector; absence preserves I9's NDT path.
  const auto selected = yaml_config["registration_backend"] ?
    yaml_config["registration_backend"].as<std::string>() : (use_gpu_ndt_ ? "ndt_cuda" : "ndt_omp");
  if (selected != "ndt_cuda" && selected != "ndt_omp" && selected != "small_gicp" && selected != "far_cuda_gicp") {
    throw std::invalid_argument("Unknown registration_backend: " + selected);
  }
  use_gpu_ndt_ = selected == "ndt_cuda";
  experimental_selected_ = selected == "small_gicp" || selected == "far_cuda_gicp";
  if (experimental_selected_) {
#ifdef LIDAR_GICP_EXPERIMENTS
    GicpConfig small;
    eskf_lidar::Config far;
    const auto config = yaml_config[selected];
    if (config) {
      small.num_threads = config["num_threads"].as<int>(4);
      small.parallelism = config["parallelism"].as<std::string>("omp");
      small.covariance_knn = config["covariance_knn"].as<int>(20);
      small.max_iterations = config["max_iterations"].as<int>(50);
      small.max_correspondence_distance = config["max_correspondence_distance"].as<double>(4.0);
      small.translation_epsilon = config["translation_epsilon"].as<double>(1e-3);
      small.rotation_epsilon = config["rotation_epsilon"].as<double>(0.0017453292519943296);
      small.source_voxel = config["source_voxel"].as<double>(0.0);
      small.target_voxel = config["target_voxel"].as<double>(0.0);
      small.max_source_points = config["max_source_points"].as<size_t>(200000);
      small.max_target_points = config["max_target_points"].as<size_t>(3000000);
      far.threads = small.num_threads; far.max_iterations = small.max_iterations;
      far.correspondence_distance_m = small.max_correspondence_distance;
      far.max_source_points = small.max_source_points; far.max_target_points = small.max_target_points;
      far.far_voxel_m = config["voxel_m"].as<double>(1.0);
      far.far_kernel_scale_m = config["kernel_scale_m"].as<double>(1.0);
      far.far_max_time_ms = config["max_time_ms"].as<double>(150.0);
      far.far_step_epsilon = config["step_epsilon"].as<double>(0.005);
    }
    experimental_backend_ = std::make_unique<ExperimentalRegistration>(selected, small, far);
    return; // no NDT object or fallback is instantiated for explicit G1/G2
#else
    throw std::runtime_error("GICP explicitly requested but BUILD_GICP_EXPERIMENTS is OFF");
#endif
  }

  // Selected matcher is constructed once and persists for the node lifetime.
#ifdef USE_CUDA_NDT
  if (use_gpu_ndt_) {
    try {
      CudaNdtConfig cuda_config;
      // Production CUDA-NDT baseline is fixed. Historical modes remain available
      // to offline tools, but the runtime node cannot select them from YAML.
      cuda_config.resolution = static_cast<float>(resolution_);
      cuda_config.transformation_epsilon = epsilon_;
      cuda_config.max_iterations = max_iterations_;
      cuda_config.step_size = step_size_;
      cuda_config.neighbor_radius = 1.5;
      cuda_config.neighbor_mode = NdtNeighborMode::DIRECT7;
      cuda_neighbor_mode_name_ = "DIRECT7";
      cuda_config.use_line_search = true;
      cuda_config.line_search_mode = yaml_config["ndt_line_search_mode"] ?
        yaml_config["ndt_line_search_mode"].as<std::string>() : "gll";
      cuda_config.gll_window_size = yaml_config["gll_window_size"] ?
        yaml_config["gll_window_size"].as<int>() : 3;
      cuda_config.zh_eta = yaml_config["zh_eta"] ? yaml_config["zh_eta"].as<double>() : 0.85;
      cuda_config.mahalanobis_gate_enabled = true;
      cuda_config.mahalanobis_threshold_sq = 50.0;
      if (yaml_config["relative_objective_epsilon"]) {
        cuda_config.relative_objective_epsilon =
          yaml_config["relative_objective_epsilon"].as<double>();
      }
      cuda_config.covariance_scale = yaml_config["cuda_ndt_covariance_scale"].as<double>();
      cuda_config.enable_pcl_fit_score = yaml_config["cuda_ndt_enable_pcl_fit_score"] ?
        yaml_config["cuda_ndt_enable_pcl_fit_score"].as<bool>() : true;
      cuda_config.pcl_fit_max_shell = yaml_config["cuda_ndt_pcl_fit_max_shell"] ?
        yaml_config["cuda_ndt_pcl_fit_max_shell"].as<int>() : 6;
      registration_backend_ = std::make_unique<NdtRegistration>(cuda_config);
    } catch (const std::exception & error) {
      printColor(
        RED, std::string(
          "CUDA NDT unavailable, falling back to NDT-OMP: ") + error.what(), log_path);
      use_gpu_ndt_ = false;
    }
  }
#else
  if (use_gpu_ndt_) {
    printColor(RED, "use_gpu_ndt requested but ENABLE_CUDA_NDT is OFF; using NDT-OMP.", log_path);
  }
#endif
  if (!registration_backend_) {
    NdtOmpConfig ndt_config;
    ndt_config.num_threads = omp_get_max_threads();
    ndt_config.resolution = resolution_;
    ndt_config.transformation_epsilon = epsilon_;
    ndt_config.max_iterations = max_iterations_;
    ndt_config.step_size = step_size_;
    registration_backend_ = std::make_unique<NdtRegistration>(ndt_config);
  }


}

NDTProcess::~NDTProcess()
{
  local_point_cloud_map_filtered_.reset();
  local_point_cloud_scan_filtered_.reset();

#ifdef USE_CUDA
  cudaDeviceSynchronize();
  cudaGetLastError();
#endif
}

bool NDTProcess::initializeGlobalTarget(
  const pcl::PointCloud<LidarPointType>::ConstPtr & target)
{
  if (experimental_selected_) {return target && !target->empty();}
  if (!use_gpu_ndt_) {
    printColor(GREEN, "Active registration backend: NDT-OMP DIRECT7.", log_path);
    return registration_backend_->initializeGlobalTarget(target, 1);
  }
  try {
    const bool initialized = registration_backend_->initializeGlobalTarget(target, 1);
    if (initialized) {
      printColor(
        GREEN,
        "Active registration backend: CUDA-NDT " + cuda_neighbor_mode_name_ +
        " (persistent global target).",
        log_path);
    }
    return initialized;
  } catch (const std::exception & error) {
    printColor(
      RED, std::string("CUDA global map initialization failed; falling back to NDT-OMP: ") +
      error.what(), log_path);
    NdtOmpConfig config;
    config.num_threads = omp_get_max_threads();
    config.resolution = resolution_;
    config.transformation_epsilon = epsilon_;
    config.max_iterations = max_iterations_;
    config.step_size = step_size_;
    registration_backend_ = std::make_unique<NdtRegistration>(config);
    use_gpu_ndt_ = false;
    return registration_backend_->initializeGlobalTarget(target, 1);
  }
}

void NDTProcess::TransformPointCloud(
  const pcl::PointCloud<a2rl_lidar_ndt::LidarPointType>::Ptr & input,
  const Eigen::Isometry3f & transform)
{
  const Eigen::Matrix4f & t = transform.matrix().cast<float>();
  const float T00 = t(0, 0), T01 = t(0, 1), T02 = t(0, 2), T03 = t(0, 3), T10 = t(1, 0), T11 = t(
    1,
    1),
    T12 = t(1, 2),
    T13 = t(1, 3), T20 = t(2, 0), T21 = t(2, 1), T22 = t(2, 2), T23 = t(2, 3);
  auto & points = input->points;
  const size_t num_points = points.size();

  omp_set_num_threads(omp_num_threads);

#pragma omp parallel for default(shared) schedule(static)
  for (size_t j = 0; j < num_points; ++j) {
    auto & p = points[j];
    const float x = p.x, y = p.y, z = p.z;
    p.x = T00 * x + T01 * y + T02 * z + T03;
    p.y = T10 * x + T11 * y + T12 * z + T13;
    p.z = T20 * x + T21 * y + T22 * z + T23;
  }
}

pcl::PointCloud<a2rl_lidar_ndt::LidarPointType>::Ptr
NDTProcess::preprocessPointCloud(
  const pcl::PointCloud<LidarPointType>::Ptr & input)
{
  preprocess_error_ = nullptr;
  if (!input || input->empty()) {
    preprocess_error_ = "preprocessPointCloud: input point cloud is empty.";
    return nullptr;
  }

  auto pre_start = std::chrono::steady_clock::now();
   // 计时开始

  // Step 1: 裁剪（车体坐标系下的 cropbox 或 cylinder）
  pcl::PointCloud<LidarPointType>::Ptr cropped =
    std::make_shared<pcl::PointCloud<LidarPointType>>();

  if (use_cropbox_) {
    CropBoxParallel(
      input, cropped, cropbox_min_x_, cropbox_max_x_, cropbox_min_y_,
      cropbox_max_y_, cropbox_min_z_, cropbox_max_z_);
  } else {
    CylinderParallel(
      input, cropped, 0.0, 0.0, 0.0, current_scan_clipping_height_,
      current_scan_clipping_height_min_, clipping_radius_);
  }

  if (cropped->empty()) {
    preprocess_error_ = "preprocessPointCloud: cropped cloud is empty.";
    return nullptr;
  }

  // Step 2: 等间隔分段降采样
  voxel_filter_.setLeafSize(leaf_size_, leaf_size_, leaf_size_);
  auto downsampled = downsampleCloudBySegments(cropped, voxel_filter_, 1);

  // Step 3: 随机采样到目标数量
  auto result = RandomSample(downsampled, downsample_keep_num_);

  if (result->size() <= 100) {
    preprocess_error_ = "preprocessPointCloud: result too small.";
    return nullptr;
  }

  auto pre_end = std::chrono::steady_clock::now();
  preprocess_time_ = std::chrono::duration<double, std::milli>(pre_end - pre_start).count();

  return result;
}

// ---------- NDT 匹配核心 ----------
bool NDTProcess::ndtMatchWithTarget(
  const pcl::PointCloud<LidarPointType>::Ptr & source,
  const pcl::PointCloud<LidarPointType>::ConstPtr & target,
  uint64_t map_version,
  const RegistrationActiveRegion & active_region,
  uint64_t frame_id,
  const Eigen::Vector3f & pos, const Eigen::Quaternionf & quat,
  Eigen::Isometry3f & pose_estimate, bool update_debug_scan,
  int64_t sensor_stamp_ns, const std::string & sensor_frame_id)
{
  const bool cuda_backend = usesCudaBackend();
  last_registration_result_ = RegistrationResult{};
  last_registration_result_.backend_name = cuda_backend ? "cuda_ndt" : "cpu_ndt_omp";
  ndt_fitness_score_ = 100.0f;
  ndt_transform_probability_ = 0.0f;
  ndt_iteration_ = 0;
  ndt_matching_time_ = 0.0;
  const auto fail = [this](const char * reason, const std::string & backend_error = "") {
      last_registration_result_.exit_reason = reason;
      last_registration_result_.backend_error = backend_error;
      return false;
    };
  if (!source || source->empty()) {
    return fail("EMPTY_SOURCE");
  }
  if (!target || target->empty()) {
    return fail("EMPTY_TARGET");
  }

  // 计时
  auto start_time = std::chrono::steady_clock::now();

  // 设置初值
  pose_estimate.setIdentity();
  pose_estimate.pretranslate(pos);
  pose_estimate.rotate(quat);

  // 检查源点云最小点数
  if (source->size() <= 100) {
    return fail("SOURCE_TOO_SMALL");
  }

  // 检查目标点云最小点数
  if (target->size() <= 1000) {
    return fail("TARGET_TOO_SMALL");
  }

  // 将初值转换到点云地图坐标系
  auto pcm_pose_estimate = transform_PCMtoN_.inverse() * pose_estimate;

  if (update_debug_scan) {
    *local_point_cloud_scan_filtered_ = *source;
    local_point_cloud_map_filtered_ = target;
  }

  Eigen::Isometry3f point_cloud_pose_guess = pcm_pose_estimate;

  try {
    RegistrationInput registration_input;
    registration_input.source = source;
    registration_input.target = target;
    registration_input.initial_guess = point_cloud_pose_guess.matrix().cast<float>();
    registration_input.map_version = map_version;
    registration_input.frame_id = frame_id;
    registration_input.active_region = active_region;
    registration_input.sensor_stamp_ns = sensor_stamp_ns;
    registration_input.sensor_frame_id = sensor_frame_id;
#ifdef LIDAR_GICP_EXPERIMENTS
    if (experimental_backend_) {last_registration_result_ = experimental_backend_->align(registration_input);}
    else
#endif
    {
      if (!registration_backend_) {return fail("TARGET_NOT_READY", "registration backend unavailable");}
      last_registration_result_ = registration_backend_->align(registration_input);
    }

    if (cuda_backend) {
      ndt_fitness_score_ = last_registration_result_.fitness_score;
    } else if (
      last_registration_result_.converged &&
      std::isfinite(last_registration_result_.fitness_score))
    {
      ndt_fitness_score_ = last_registration_result_.fitness_score;
    }
    ndt_transform_probability_ = last_registration_result_.transformation_probability;
    ndt_iteration_ = last_registration_result_.iterations;

    const bool has_pose =
      cuda_backend ? last_registration_result_.candidate_valid : last_registration_result_.success;
    if (has_pose && last_registration_result_.final_transform.allFinite()) {
      pose_estimate = transform_PCMtoN_ * Eigen::Isometry3f(
        last_registration_result_.final_transform);
      if (update_debug_scan) {
        TransformPointCloud(
          local_point_cloud_scan_filtered_, Eigen::Isometry3f(last_registration_result_.final_transform));
      }

    } else if (update_debug_scan) {
      TransformPointCloud(local_point_cloud_scan_filtered_, pcm_pose_estimate);
    }

    auto end_time = std::chrono::steady_clock::now();
    ndt_matching_time_ = std::chrono::duration<double>(end_time - start_time).count();

    if (last_registration_result_.success) {
      return true;
    }
    if (cuda_backend && last_registration_result_.candidate_valid) {
      return false;
    }
  } catch (std::exception & e) {
    last_registration_result_ = RegistrationResult{};
    last_registration_result_.backend_name = usesCudaBackend() ? "cuda_ndt" : "cpu_ndt_omp";
    last_registration_result_.exit_reason = "BACKEND_EXCEPTION";
    last_registration_result_.backend_error = e.what();
    if (update_debug_scan) {TransformPointCloud(local_point_cloud_scan_filtered_, pcm_pose_estimate);}
    return false;
  } catch (...) {
    last_registration_result_ = RegistrationResult{};
    last_registration_result_.backend_name = usesCudaBackend() ? "cuda_ndt" : "cpu_ndt_omp";
    last_registration_result_.exit_reason = "BACKEND_EXCEPTION";
    last_registration_result_.backend_error = "unknown exception";
    if (update_debug_scan) {TransformPointCloud(local_point_cloud_scan_filtered_, pcm_pose_estimate);}
    return false;
  }

  return false;
}

void NDTProcess::GetNDTMatchingData(
  float & ndt_fitness_score, float & ndt_transform_probability, int & ndt_iteration,
  double & ndt_matching_time)
{
  ndt_fitness_score = ndt_fitness_score_;
  ndt_transform_probability = ndt_transform_probability_;
  ndt_iteration = ndt_iteration_;
  ndt_matching_time = ndt_matching_time_;
}

pcl::PointCloud<a2rl_lidar_ndt::LidarPointType>::Ptr
NDTProcess::downsampleCloudBySegments(
  const pcl::PointCloud<a2rl_lidar_ndt::LidarPointType>::Ptr & input_cloud,
  pcl::VoxelGrid<a2rl_lidar_ndt::LidarPointType> & voxel_filter, int num_segments)
{
  if (input_cloud->empty() || num_segments <= 0) {
    return input_cloud;
  }

  auto result_cloud = std::make_shared<pcl::PointCloud<a2rl_lidar_ndt::LidarPointType>>();

  size_t total_points = input_cloud->size();
  size_t segment_size = total_points / num_segments;

  // 临时点云用于存储每份的处理结果
  pcl::PointCloud<a2rl_lidar_ndt::LidarPointType>::Ptr temp_cloud(new pcl::PointCloud<a2rl_lidar_ndt::LidarPointType>);
  pcl::PointCloud<a2rl_lidar_ndt::LidarPointType>::Ptr segment_cloud(
    new pcl::PointCloud<a2rl_lidar_ndt::LidarPointType>);

  // 处理前 num_segments-1 份
  for (int i = 0; i < num_segments - 1; ++i) {
    size_t start_idx = i * segment_size;
    size_t end_idx = (i + 1) * segment_size;

    // 提取当前分段
    segment_cloud->clear();
    segment_cloud->points.assign(
      input_cloud->points.begin() + start_idx,
      input_cloud->points.begin() + end_idx);
    segment_cloud->width = segment_cloud->points.size();
    segment_cloud->height = 1;
    segment_cloud->is_dense = input_cloud->is_dense;

    // 对当前分段进行降采样
    temp_cloud->clear();
    voxel_filter.setInputCloud(segment_cloud);
    voxel_filter.filter(*temp_cloud);

    // 将结果添加到最终点云中
    *result_cloud += *temp_cloud;
  }

  // 处理最后一份（包含剩余的所有点）
  size_t start_idx = (num_segments - 1) * segment_size;
  segment_cloud->clear();
  segment_cloud->points.assign(input_cloud->points.begin() + start_idx, input_cloud->points.end());
  segment_cloud->width = segment_cloud->points.size();
  segment_cloud->height = 1;
  segment_cloud->is_dense = input_cloud->is_dense;

  temp_cloud->clear();
  voxel_filter.setInputCloud(segment_cloud);
  voxel_filter.filter(*temp_cloud);

  // 将最后一份的结果添加到最终点云中
  *result_cloud += *temp_cloud;

  return result_cloud;
}

pcl::PointCloud<a2rl_lidar_ndt::LidarPointType>::ConstPtr NDTProcess::GetLocalPointCloudMap()
{
  return local_point_cloud_map_filtered_;
}

pcl::PointCloud<a2rl_lidar_ndt::LidarPointType>::Ptr NDTProcess::GetLocalPointCloudScan()
{
  return local_point_cloud_scan_filtered_;
}

void NDTProcess::CylinderParallel(
  const pcl::PointCloud<a2rl_lidar_ndt::LidarPointType>::Ptr & input,
  const pcl::PointCloud<a2rl_lidar_ndt::LidarPointType>::Ptr & output,
  const double & center_x, const double & center_y, const double & center_z,
  const double & high_z_limit, const double & low_z_limit, const double & radius)
{

  std::vector<char> mask(input->size(), 0);
  const double radius2 = radius * radius;

#pragma omp parallel for
  for (int i = 0; i < static_cast<int>(input->size()); i++) {
    const auto & point = (*input)[i];
    double dx = point.x - center_x;
    double dy = point.y - center_y;
    double dz = point.z - center_z;

    if ((dx * dx + dy * dy) < radius2 && dz < high_z_limit && dz > low_z_limit) {
      mask[i] = 1;
    }
  }

  pcl::PointIndices::Ptr keep_point_indices(new pcl::PointIndices());
  keep_point_indices->indices.reserve(input->size());
  for (int i = 0; i < static_cast<int>(mask.size()); i++) {
    if (mask[i]) {
      keep_point_indices->indices.push_back(i);
    }
  }

  pcl::ExtractIndices<a2rl_lidar_ndt::LidarPointType> extractor(true);
  extractor.setInputCloud(input);
  extractor.setIndices(keep_point_indices);
  extractor.filter(*output);
}

void NDTProcess::CropBoxParallel(
  const pcl::PointCloud<a2rl_lidar_ndt::LidarPointType>::Ptr & input,
  const pcl::PointCloud<a2rl_lidar_ndt::LidarPointType>::Ptr & output,
  const double & min_x, const double & max_x, const double & min_y, const double & max_y,
  const double & min_z, const double & max_z)
{

  std::vector<char> mask(input->size(), 0);

#pragma omp parallel for
  for (int i = 0; i < static_cast<int>(input->size()); i++) {
    const auto & point = (*input)[i];
    if (point.x >= min_x && point.x <= max_x && point.y >= min_y && point.y <= max_y &&
      point.z >= min_z &&
      point.z <= max_z)
    {
      mask[i] = 1;
    }
  }

  pcl::PointIndices::Ptr keep_point_indices(new pcl::PointIndices());
  keep_point_indices->indices.reserve(input->size());
  for (int i = 0; i < static_cast<int>(mask.size()); i++) {
    if (mask[i]) {
      keep_point_indices->indices.push_back(i);
    }
  }

  pcl::ExtractIndices<a2rl_lidar_ndt::LidarPointType> extractor(true);
  extractor.setInputCloud(input);
  extractor.setIndices(keep_point_indices);
  extractor.filter(*output);
}

pcl::PointCloud<a2rl_lidar_ndt::LidarPointType>::Ptr
NDTProcess::RandomSample(
  const pcl::PointCloud<a2rl_lidar_ndt::LidarPointType>::Ptr & input, size_t target_num,
  uint32_t seed)
{
  auto output = std::make_shared<pcl::PointCloud<a2rl_lidar_ndt::LidarPointType>>();

  if (input->size() <= target_num) {
    *output = *input;
    return output;
  }

  std::vector<int> indices(input->size());
  std::iota(indices.begin(), indices.end(), 0);

  std::mt19937 rng(seed);
  std::shuffle(indices.begin(), indices.end(), rng);

  output->reserve(target_num);
  for (size_t i = 0; i < target_num; i++) {
    output->push_back((*input)[indices[i]]);
  }

  output->width = output->size();
  output->height = 1;
  output->is_dense = true;
  return output;
}

} // namespace a2rl_lidar_ndt
