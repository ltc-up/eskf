#include "lidar_ndt/ndt_component_node.h"
#include "lidar_ndt/experimental_measurement.h"
#include "lidar_ndt/measurement_policy.h"
#include "lidar_ndt/common.h"
#include "find_param_path.h"
#include "lidar_ndt/enu2lla.hpp"
#include <boost/filesystem.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp_components/register_node_macro.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <ctime>
#include <exception>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <pthread.h>
#include <sstream>
#include <stdexcept>

namespace a2rl_lidar_ndt
{
namespace
{
Eigen::Vector3f diagnosticRpy(const Eigen::Matrix3f & rotation)
{
  const float pitch = std::asin(std::clamp(-rotation(2, 0), -1.0F, 1.0F));
  const float roll = std::atan2(rotation(2, 1), rotation(2, 2));
  const float yaw = std::atan2(rotation(1, 0), rotation(0, 0));
  return {roll, pitch, yaw};
}
}  // namespace

NDTComponent::NDTComponent(const rclcpp::NodeOptions & options)
: Node("ndt_component_node", options)
{
  callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);

  // --- 配置文件路径 ---

  yaml_path = declare_parameter<std::string>("config_file", YAML_PATH);
  source_path = SOURCE_PATH;
  env_log_path = declare_parameter<std::string>("log_dir", LOG_PATH);

  try {
    yaml_config = YAML::LoadFile(yaml_path);
  } catch (YAML::Exception & e) {
    // printColor(RED, std::string("YAML::Exception: ") + e.what());
    // printColor(RED, std::string("Failed to load YAML file: ") + yaml_path);
    std::cout << RED << getCurrentTimestamp() << " "
              << "[NDT] YAML::Exception: " << e.what() << std::endl;
    std::cout << RED << getCurrentTimestamp() << " "
              << "[NDT] Failed to load YAML file: " << yaml_path << std::endl;
    throw std::runtime_error(
    "Failed to load YAML file: " + yaml_path + ": " + e.what());
  }
  log_path = "";

  enable_profiling_ = this->declare_parameter<bool>("enable_profiling", false);
  if (yaml_config["enable_profiling"]) {
    enable_profiling_ = yaml_config["enable_profiling"].as<bool>();
  }
  const bool capture_enabled = declare_parameter<bool>("research_capture_enabled", false);
  const auto capture_directory = declare_parameter<std::string>("research_capture_directory", "");
  const auto capture_translation_m = declare_parameter<double>("research_capture_translation_m", 1.0);
  const auto capture_rotation_rad = declare_parameter<double>(
    "research_capture_rotation_rad", 0.05235987755982989);
  const auto capture_pretrigger_s = declare_parameter<double>("research_capture_pretrigger_s", 10.0);
  const auto capture_posttrigger_s = declare_parameter<double>("research_capture_posttrigger_s", 5.0);
  const auto capture_windows = declare_parameter<std::string>("research_capture_header_windows", "");

  // --- NDT line-search configuration ---
  try {
    ndt_line_search_mode_ = yaml_config["ndt_line_search_mode"].as<std::string>();
  } catch (...) {
    ndt_line_search_mode_ = "gll";
  }
  try {
    gll_window_size_ = yaml_config["gll_window_size"].as<int>();
  } catch (...) {
    gll_window_size_ = 3;
  }
  try {
    zh_eta_ = yaml_config["zh_eta"].as<double>();
  } catch (...) {
    zh_eta_ = 0.85;
  }

  try {
    seed_max_age_s_ = yaml_config["seed_max_age_s"].as<double>();
  } catch (const YAML::Exception &) {
    seed_max_age_s_ = 0.12;
  }
  if (!std::isfinite(seed_max_age_s_) || seed_max_age_s_ <= 0.0) {
    throw std::invalid_argument("seed_max_age_s must be finite and positive");
  }

  if (ndt_line_search_mode_ != "more_thuente" &&
      ndt_line_search_mode_ != "gll" &&
      ndt_line_search_mode_ != "zhang_hager") {
    throw std::invalid_argument("ndt_line_search_mode must be more_thuente, gll, or zhang_hager");
  }

  std::cout << "[NDT] line_search_mode=" << ndt_line_search_mode_;
  if (ndt_line_search_mode_ == "gll") { std::cout << " M=" << gll_window_size_; }
  if (ndt_line_search_mode_ == "zhang_hager") { std::cout << " eta=" << zh_eta_; }
  std::cout << std::endl;

  const auto read_debug_flag = [this](const char * key, bool & value) {
    value = false;
    try {
      value = yaml_config[key].as<bool>();
    } catch (const YAML::Exception & e) {
      RCLCPP_WARN(get_logger(), "[NDT] %s unavailable; using false: %s", key, e.what());
    }
  };
  read_debug_flag("lidar_log_open", log_open);
  read_debug_flag("debug_output", debug_output);
  read_debug_flag("rviz_debug", rviz_debug_);

  /// --- 日志文件 ---

  if (log_open && !boost::filesystem::exists(env_log_path)) {
    if (!boost::filesystem::create_directories(env_log_path)) {
      std::cout << RED << getCurrentTimestamp() << " "
                << "[NDT] Failed to create log directory: " << env_log_path << std::endl;
      log_open = false;
    }
  }

  // 如果打开了log 创建带时间戳的log文件
  if (log_open) {
    auto now = std::chrono::system_clock::now();
    auto now_time_t = std::chrono::system_clock::to_time_t(now);
    std::ostringstream oss;
    oss << env_log_path << "localization_" << std::put_time(
      std::localtime(
        &now_time_t), "%Y-%m-%d_%H-%M-%S") << ".log";
    log_path = oss.str();

    // 创建日志文件
    std::ofstream log_file(log_path);
    if (!log_file.is_open()) {
      // printColor(RED, std::string("Failed to create log file: ") + log_path);
      std::cout << RED << getCurrentTimestamp() << " "
                << "[NDT] Failed to create log file: " << log_path << std::endl;
      log_open = false; // 禁用日志功能
      log_path.clear();
    }
  }

  initAsyncLogger("NDT");

  sub_options_ = rclcpp::SubscriptionOptions();
  sub_options_.callback_group = callback_group_; // 关键：将回调组注入选项 异步执行

  ekf_data_update_cnt_.store(0);
  common_data_update_cnt_.store(0);
  fusion_lidar_update_cnt_.store(0);

  LidarInit();

  EKFInit();

  CommonInit();

  if (use_common_) {
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ =
      std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, true);
    PositionReferenceInit();
  }

  timer_ =
    this->create_wall_timer(
    std::chrono::milliseconds(500),
    std::bind(&NDTComponent::aliveTimerCb, this));
  // ----- 读取离线地图管理器需要的参数（可以从 YAML 读取，若无则使用默认值）-----
  // 1. 读取基础网格与更新阈值
  try {
    grid_cell_size_ = yaml_config["grid_cell_size"].as<double>();
  } catch (...) {
    grid_cell_size_ = 20.0;
  }

  try {
    map_update_threshold_ = yaml_config["map_update_threshold"].as<double>();
  } catch (...) {
    map_update_threshold_ = 10.0;
  }

  try {
    use_cylinder_filter_ = yaml_config["use_cylinder_filter"].as<bool>();
  } catch (...) {
    use_cylinder_filter_ = true;
  }

  // 2. 核心修正：直接读取 local_box 的尺寸，不要用 clipping_radius 去间接计算！
  try {
    local_box_size_x_ = yaml_config["local_box_size_x"].as<double>();
  } catch (...) {
    local_box_size_x_ = 400.0;
  }
  try {
    local_box_size_y_ = yaml_config["local_box_size_y"].as<double>();
  } catch (...) {
    local_box_size_y_ = 400.0;
  }

  // 3. 规范化读取高度边界（严格匹配 yaml 里的 local_box_min_z 和 local_box_max_z）
  try {
    local_box_min_z_ = yaml_config["local_box_min_z"].as<double>();
  } catch (...) {
    local_box_min_z_ = -10.0;
  }

  try {
    local_box_max_z_ = yaml_config["local_box_max_z"].as<double>();
  } catch (...) {
    local_box_max_z_ = 30.0;
  }

  // 4. 衍生同步：如果开启了圆柱体裁剪，确保圆柱体半径足够大
  try {
    local_cylinder_radius_ = yaml_config["local_cylinder_radius"].as<double>();
  } catch (...) {
    local_cylinder_radius_ = 120.0;
  }
  local_cylinder_low_z_ = local_box_min_z_;
  local_cylinder_high_z_ = local_box_max_z_;

  // 5. 降采样叶子节点大小（对应参数文件中的 leaf_size）
  try {
    downsample_size_ = yaml_config["leaf_size"].as<double>();
  } catch (...) {
    downsample_size_ = 0.8;
  }

  LocalMapManagerConfig map_config;
  map_config.global_map_pcd = yaml_config["pcd_path"].as<std::string>();
  map_config.grid_config.cell_size = grid_cell_size_;
  map_config.local_box_size_x = local_box_size_x_;
  map_config.local_box_size_y = local_box_size_y_;
  map_config.local_box_min_z = local_box_min_z_;
  map_config.local_box_max_z = local_box_max_z_;
  map_config.local_cylinder_radius = local_cylinder_radius_;
  map_config.local_cylinder_low_z = local_cylinder_low_z_;
  map_config.local_cylinder_high_z = local_cylinder_high_z_;
  map_config.update_translation_threshold = map_update_threshold_;
  map_config.downsample_size = downsample_size_;
  map_config.use_cylinder_filter = use_cylinder_filter_;

  offline_map_manager_ = std::make_unique<LocalMapManager>(map_config);
  if (!offline_map_manager_->initialize()) {
    const std::string failure =
      "[NDT FATAL] Global map initialization failed: " +
      offline_map_manager_->getLastInitializationError() +
      " NDT component startup aborted; no NDT localization will be published.";
    printColor(RED, failure, log_path);
    RCLCPP_FATAL(get_logger(), "%s", failure.c_str());
    throw std::runtime_error(failure);
  }
  const auto global_downsampled_cloud =
    offline_map_manager_->getGlobalDownsampledCloud();
  if (!ndt_matcher_->initializeGlobalTarget(global_downsampled_cloud)) {
    printColor(
      YELLOW, "CUDA persistent map unavailable; NDTProcess is using NDT-OMP.", log_path);
  }
  offline_map_manager_->start();
  runtime_profiling_.start(env_log_path, enable_profiling_);
  research_snapshot_capture_.start(
    capture_enabled, capture_directory, capture_translation_m, capture_rotation_rad,
    capture_pretrigger_s, capture_posttrigger_s, capture_windows);
  printColor(GREEN, "LocalMapManager started.", log_path);

  // 启动双线程
  stop_threads_ = false;
  match_thread_ = std::thread(&NDTComponent::matchThreadFunc, this);
  printColor(GREEN, "Dual-thread (match + map) started.", log_path);
}

void NDTComponent::LidarInit()
{

  /* ------ ndt匹配初始化 --------- */

  // Construct the selected backend before the atomic publisher reports its identity.
  ndt_matcher_ = std::make_shared<NDTProcess>();

  std::string ndt_process_pose_with_covariance_topic_name;
  try {
    pc_map_frame_ = yaml_config["pc_map_frame"].as<std::string>();
    ndt_process_pose_with_covariance_topic_name =
      yaml_config["ndt_process_pose_with_covariance_topic_name"].as<std::string>();
  } catch (YAML::Exception & e) {
    printColor(RED, "ndt init pose topic name was not found", log_path);
    printColor(RED, std::string("YAML::Exception: ") + e.what(), log_path);
  }

  // 使用默认QOS
  ndt_process_pose_with_covariance_pub_ =
    this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
    ndt_process_pose_with_covariance_topic_name, 10);

  if (declare_parameter("publish_atomic_match", false)) {
    const auto atomic_topic = declare_parameter(
      "atomic_match_topic", std::string("/localization/lidar_match"));
    lidar_match_pub_ = create_publisher<eskf_localizer::msg::LidarMatch>(atomic_topic, 10);
    RCLCPP_INFO(
      get_logger(), "Atomic LidarMatch publishing enabled: topic=%s backend=%s",
      atomic_topic.c_str(), ndt_matcher_->selectedBackendName().c_str());
  } else {
    RCLCPP_WARN(get_logger(), "Atomic LidarMatch publishing disabled; only legacy ndt_pose is published");
  }
  /// --- 激光雷达订阅器 ---

  std::string fusion_lidar_topic;
  std::string ndt_topic;

  try {
    fusion_lidar_topic = yaml_config["fusion_lidar_topic"].as<std::string>();
    ndt_topic = ndt_process_pose_with_covariance_topic_name.substr(
      0, ndt_process_pose_with_covariance_topic_name.find_last_of("/"));
  } catch (YAML::Exception & e) {
    printColor(RED, "lidar topic name was not found", log_path);
    printColor(RED, std::string("YAML::Exception: ") + e.what(), log_path);
  }

  printColor(WHITE, "Fusion lidar topic load success: " + fusion_lidar_topic, log_path);

  fusion_lidar_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    fusion_lidar_topic, rclcpp::SensorDataQoS(),
    std::bind(&NDTComponent::FusionLidarCallback, this, std::placeholders::_1), sub_options_);

  if (rviz_debug_) {
    ndt_iteration_pub_ = this->create_publisher<std_msgs::msg::Float32>(
      ndt_topic + "/ndt_iteration", 1);
    ndt_matching_time_pub_ = this->create_publisher<std_msgs::msg::Float32>(
      ndt_topic + "/ndt_matching_time", 1);
    ndt_score_pub_ = this->create_publisher<std_msgs::msg::Float32>(ndt_topic + "/ndt_score", 1);
    ndt_probability_pub_ = this->create_publisher<std_msgs::msg::Float32>(
      ndt_topic + "/ndt_probability", 1);
    ndt_velocity_pub_ = this->create_publisher<std_msgs::msg::Float32>(
      ndt_topic + "/ndt_velocity",
      1);
    ndt_preprocess_time_pub_ = this->create_publisher<std_msgs::msg::Float32>(
      ndt_topic + "/ndt_preprocess_time", 1);
    local_point_cloud_map_pub_ =
      this->create_publisher<sensor_msgs::msg::PointCloud2>(
      ndt_topic + "/Local_Point_Cloud_Map",
      1);
    merged_point_cloud_scan_pub_ =
      this->create_publisher<sensor_msgs::msg::PointCloud2>(ndt_topic + "/Merged_Lidar_Scan", 1);
  }

  printColor(GREEN, "Lidar is set up\n", log_path);
}

void NDTComponent::EKFInit()
{
  std::string ekf_topic;
  try {
    ekf_topic = yaml_config["ekf_topic_name"].as<std::string>();
  } catch (YAML::Exception & e) {
    printColor(RED, "ekf topic name was not found", log_path);
    printColor(RED, std::string("YAML::Exception: ") + e.what(), log_path);
  }
  ekf_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    ekf_topic, rclcpp::SensorDataQoS(),
    std::bind(&NDTComponent::EKFCallback, this, std::placeholders::_1),
    sub_options_);

}

void NDTComponent::CommonInit()
{
  // --- Common 订阅器 ---
  std::string common_topic;
  try {
    common_topic = yaml_config["common_topic_name"].as<std::string>();
  } catch (YAML::Exception & e) {
    printColor(RED, "[lidar] common topic name was not found", log_path);
    printColor(RED, std::string("YAML::Exception: ") + e.what(), log_path);
  }

  try {
    use_common_ = yaml_config["use_common"].as<bool>();
  } catch (YAML::Exception & e) {
    printColor(RED, "[lidar] use_common was not found", log_path);
    printColor(RED, std::string("YAML::Exception: ") + e.what(), log_path);
    use_common_ = false; // 默认为false
  }

  common_sub_ = this->create_subscription<vectornav_msgs::msg::CommonGroup>(
    common_topic, rclcpp::SensorDataQoS(),
    std::bind(&NDTComponent::CommonCallback, this, std::placeholders::_1),
    sub_options_);

  if (!use_common_) {return;}

  transform_VECATTITUDEtoBASELINK_.setIdentity();
  std::vector<double> attitude_external_vec;

  try {
    attitude_external_vec = yaml_config["attitude_external"].as<std::vector<double>>();
  } catch (YAML::Exception & e) {
    printColor(RED, "[lidar] attitude external params was not found in full", log_path);
    printColor(RED, std::string("YAML::Exception: ") + e.what(), log_path);
  }

  if (attitude_external_vec.size() != 6) {
    printColor(RED, "[lidar] Attitude external params was not found in full", log_path);
  } else {
    transform_VECATTITUDEtoBASELINK_.pretranslate(
      Eigen::Vector3f(
        attitude_external_vec[0], attitude_external_vec[1],
        attitude_external_vec[2]));
    transform_VECATTITUDEtoBASELINK_.rotate(
      Eigen::AngleAxisf(attitude_external_vec[5] * M_PI / 180.0, Eigen::Vector3f::UnitZ()) *
      Eigen::AngleAxisf(attitude_external_vec[4] * M_PI / 180.0, Eigen::Vector3f::UnitY()) *
      Eigen::AngleAxisf(attitude_external_vec[3] * M_PI / 180.0, Eigen::Vector3f::UnitX()));
  }

  transform_VECIMUtoBASELINK_.setIdentity();
  std::vector<double> imu_external_vec;
  try {
    imu_external_vec = yaml_config["vec_imu_external"].as<std::vector<double>>();
  } catch (YAML::Exception & e) {
    printColor(RED, "[lidar] imu external params was not found in full", log_path);
    printColor(RED, std::string("YAML::Exception: ") + e.what(), log_path);
  }
  if (imu_external_vec.size() != 6) {
    printColor(RED, "[lidar] Imu external params was not found in full", log_path);
  } else {
    transform_VECIMUtoBASELINK_.pretranslate(
      Eigen::Vector3f(imu_external_vec[0], imu_external_vec[1], imu_external_vec[2]));
    transform_VECIMUtoBASELINK_.rotate(
      Eigen::AngleAxisf(imu_external_vec[5] * M_PI / 180.0, Eigen::Vector3f::UnitZ()) *
      Eigen::AngleAxisf(imu_external_vec[4] * M_PI / 180.0, Eigen::Vector3f::UnitY()) *
      Eigen::AngleAxisf(imu_external_vec[3] * M_PI / 180.0, Eigen::Vector3f::UnitX()));
  }

}

void NDTComponent::PositionReferenceInit()
{
  base_frame_id_ =
    yaml_config["base_frame_id"].as<std::string>();

  position_prior_frame_id_ =
    yaml_config["position_prior_frame_id"].as<std::string>();

  const auto offset =
    yaml_config["position_prior_offset_base"].as<std::vector<double>>();

  if (offset.size() != 3) {
    throw std::runtime_error(
      "position_prior_offset_base must contain exactly three values");
  }

  const Eigen::Vector3f yaml_offset(
    static_cast<float>(offset[0]),
    static_cast<float>(offset[1]),
    static_cast<float>(offset[2]));

  if (!yaml_offset.allFinite()) {
    throw std::runtime_error(
      "position_prior_offset_base must be finite");
  }

  // YAML is used temporarily until TF becomes available.
  position_prior_offset_base_ = yaml_offset;
  position_prior_yaml_offset_ = yaml_offset;

  RCLCPP_INFO(
    get_logger(),
    "[NDT] Position prior lever arm temporarily using YAML "
    "%s -> %s [%.3f %.3f %.3f] m; waiting for TF.",
    base_frame_id_.c_str(),
    position_prior_frame_id_.c_str(),
    yaml_offset.x(),
    yaml_offset.y(),
    yaml_offset.z());

  position_prior_tf_check_timer_ =
    this->create_wall_timer(
      std::chrono::milliseconds(200),
      std::bind(
        &NDTComponent::VerifyPositionReferenceTf,
        this));
}

void NDTComponent::VerifyPositionReferenceTf()
{
  if (position_prior_tf_verified_ || !tf_buffer_) {
    return;
  }

  // Non-blocking. TF unavailable -> silently retry later.
  if (!tf_buffer_->canTransform(
      base_frame_id_,
      position_prior_frame_id_,
      tf2::TimePointZero,
      tf2::durationFromSec(0.0)))
  {
    return;
  }

  try {
    const auto tf = tf_buffer_->lookupTransform(
      base_frame_id_,
      position_prior_frame_id_,
      tf2::TimePointZero);

    const Eigen::Vector3f tf_offset(
      static_cast<float>(tf.transform.translation.x),
      static_cast<float>(tf.transform.translation.y),
      static_cast<float>(tf.transform.translation.z));

    if (!tf_offset.allFinite()) {
      RCLCPP_WARN(
        get_logger(),
        "[NDT] Position prior TF contains non-finite translation; "
        "keeping YAML and waiting for a valid TF.");
      return;
    }

    const float error =
      (tf_offset - position_prior_yaml_offset_).norm();

    constexpr float kTfYamlToleranceM = 0.02F;

    if (error > kTfYamlToleranceM) {
      RCLCPP_WARN(
        get_logger(),
        "[NDT] TF/YAML position prior lever-arm mismatch: "
        "TF=[%.3f %.3f %.3f], "
        "YAML=[%.3f %.3f %.3f], "
        "error=%.3f m; using TF.",
        tf_offset.x(),
        tf_offset.y(),
        tf_offset.z(),
        position_prior_yaml_offset_.x(),
        position_prior_yaml_offset_.y(),
        position_prior_yaml_offset_.z(),
        error);
    } else {
      RCLCPP_INFO(
        get_logger(),
        "[NDT] TF/YAML position prior lever-arm verified: "
        "error=%.3f m; using TF.",
        error);
    }

    // TF is authoritative once successfully received.
    {
      std::lock_guard<std::mutex> lock(position_prior_mutex_);
      position_prior_offset_base_ = tf_offset;
    }
    position_prior_tf_verified_ = true;

    // Verification finished. No more TF queries are needed.
    position_prior_tf_check_timer_->cancel();
    tf_listener_.reset();
    tf_buffer_.reset();

    RCLCPP_INFO(
      get_logger(),
      "[NDT] Position prior lever arm switched to TF "
      "[%.3f %.3f %.3f] m.",
      position_prior_offset_base_.x(),
      position_prior_offset_base_.y(),
      position_prior_offset_base_.z());

  } catch (const tf2::TransformException &) {
    // TF may change between canTransform() and lookupTransform().
    // Silently retry on the next timer tick.
    return;
  }
}

NDTComponent::~NDTComponent()
{
  stop_threads_ = true;
  lidar_mailbox_.stop();
  if (offline_map_manager_) {offline_map_manager_->requestStop();}
  if (match_thread_.joinable()) {match_thread_.join();}
  if (offline_map_manager_) {
    offline_map_manager_->stop();
  }
  runtime_profiling_.stop();
  research_snapshot_capture_.stop();
  printColor(WHITE, "NDTComponent destroyed.", log_path);
}

void NDTComponent::FusionLidarCallback(std::unique_ptr<sensor_msgs::msg::PointCloud2> pc_uptr)
{
  if (stop_threads_) {return;}

  ++fusion_lidar_update_cnt_;
  lidar_mailbox_.put(std::move(pc_uptr));
}

void NDTComponent::EKFCallback(const nav_msgs::msg::Odometry::SharedPtr ekf_msg)
{
  double time_stamp = ekf_msg->header.stamp.sec + ekf_msg->header.stamp.nanosec * 1e-9;
  double sys_time = nowWallSec();

  std::unique_lock<std::mutex> history_lock(ekf_data_mutex_);

  if (time_stamp <= last_ekf_sensor_time_) {
    return;
  }
  last_ekf_sensor_time_ = time_stamp;
  // EKF 已经为车体坐标系，无需转换
  Eigen::Quaternionf quat(ekf_msg->pose.pose.orientation.w, ekf_msg->pose.pose.orientation.x,
    ekf_msg->pose.pose.orientation.y, ekf_msg->pose.pose.orientation.z);
  float tmp_roll, tmp_pitch, tmp_yaw;
  Eigen::Affine3f affine(quat);
  pcl::getEulerAngles(affine, tmp_roll, tmp_pitch, tmp_yaw);
  Eigen::Vector3f pos(ekf_msg->pose.pose.position.x, ekf_msg->pose.pose.position.y,
    ekf_msg->pose.pose.position.z);
  TimedPos ekf_data;
  ekf_data.pos_data = pos;
  ekf_data.rpy_data = Eigen::Vector3f(tmp_roll, tmp_pitch, tmp_yaw);
  ekf_data.quat_data = quat;
  ekf_data.sys_time = sys_time;
  ekf_data.sensor_time = time_stamp;  // 传感器时间戳，用于与点云时间戳对齐
  ekf_data_.emplace(time_stamp, ekf_data);
  history_lock.unlock();

  if (rviz_debug_) {
    std_msgs::msg::Float32 velocity_msg;
    double vx = ekf_msg->twist.twist.linear.x;
    double vy = ekf_msg->twist.twist.linear.y;
    velocity_msg.data = static_cast<float>(std::hypot(vx, vy) * 3.6);
    ndt_velocity_pub_->publish(velocity_msg);
  }

  ekf_data_update_cnt_.fetch_add(1);

}

void NDTComponent::CommonCallback(const vectornav_msgs::msg::CommonGroup::SharedPtr common_msg)
{
  // Health monitoring counts received Common messages, not accepted INS seeds.
  common_data_update_cnt_.fetch_add(1, std::memory_order_relaxed);
  if (!use_common_) {return;}

  double time_stamp = common_msg->header.stamp.sec + common_msg->header.stamp.nanosec * 1e-9;
  double sys_time = nowWallSec();

  std::unique_lock<std::mutex> history_lock(common_data_mutex_);

  if (time_stamp <= last_common_sensor_time_) {
    return;
  }
  last_common_sensor_time_ = time_stamp;

  Eigen::Vector3f attitude =
    Eigen::Vector3f(
    -(common_msg->yawpitchroll.x / 180.0 * M_PI - M_PI_2),
    common_msg->yawpitchroll.y * M_PI / 180.0,
    common_msg->yawpitchroll.z * M_PI / 180.0);
  MappingRotation(attitude.x());
  attitude = transform_VECATTITUDEtoBASELINK_.rotation() * attitude;

  Eigen::Isometry3f att_iso = Eigen::Isometry3f::Identity();
  att_iso.rotate(
    Eigen::AngleAxisf(attitude.z(), Eigen::Vector3f::UnitZ()) *
    Eigen::AngleAxisf(attitude.y(), Eigen::Vector3f::UnitY()) *
    Eigen::AngleAxisf(attitude.x(), Eigen::Vector3f::UnitX()));
  double gps_enu[3] = {0, 0, 0};
  double gps_in_lla[3] = {common_msg->position.x, common_msg->position.y, common_msg->position.z};
  WgsConversions::lla2enu(gps_enu, gps_in_lla, RTK_REF_POINT);

  const Eigen::Vector3f p_world_ref(gps_enu[0], gps_enu[1], gps_enu[2]);
  Eigen::Vector3f position_prior_offset;
  {
    std::lock_guard<std::mutex> lock(position_prior_mutex_);
    position_prior_offset = position_prior_offset_base_;
  }

  const Eigen::Vector3f p_world_base =
    p_world_ref - att_iso.rotation() * position_prior_offset;

  TimedPos ins_data;
  ins_data.pos_data = p_world_base;
  ins_data.rpy_data = attitude;
  ins_data.quat_data = att_iso.rotation();
  ins_data.sys_time = sys_time;
  ins_data.sensor_time = time_stamp;  // 传感器时间戳，用于与点云时间戳对齐
  common_data_.emplace(time_stamp, ins_data);
  history_lock.unlock();
}


bool NDTComponent::GetNearestPosData(
  double t_hdr, std::map<double, TimedPos> & pos_data_, std::mutex & pos_data_mutex_,
  TimedPos & nearest_pos)
{
  TimedPos cand_before, cand_after;
  bool has_before = false, has_after = false;

  {
    std::lock_guard<std::mutex> lk(pos_data_mutex_);
    if (!pos_data_.empty()) {
      // 找到第一个 >= t_hdr 的迭代器
      auto it_after = pos_data_.lower_bound(t_hdr);
      if (it_after != pos_data_.end()) {
        cand_after = it_after->second;
        has_after = true;
      }
      if (it_after != pos_data_.begin()) {
        auto it_before = std::prev(it_after);
        cand_before = it_before->second;
        has_before = true;
      }
    }
  }

  if (!has_before && !has_after) {
    printColorThrottle(
      YELLOW,
      LogTag::NoNDT,
      "no pos_data around timestamp, waiting for pose data...",
      1000,
      log_path);
    return false;
  }

  // 使用传感器时间戳（而非系统壁钟时间）进行比较，确保时间域一致
  if (has_before && has_after) {
    double dt_before = fabs(t_hdr - cand_before.sensor_time);
    double dt_after = fabs(t_hdr - cand_after.sensor_time);
    // 检查时间差是否在合理范围内（1秒），超过则可能时钟不同步
    if (dt_before > 1.0 && dt_after > 1.0) {
      printColorThrottle(
        RED, LogTag::NDT,
        "Large time gap: dt_before=" + std::to_string(dt_before) +
        " dt_after=" + std::to_string(dt_after) + " for t_hdr=" + std::to_string(t_hdr),
        2000, log_path);
    }
    nearest_pos = (dt_before < dt_after) ? cand_before : cand_after;
  } else if (has_before) {
    nearest_pos = cand_before;
  } else {
    nearest_pos = cand_after;
  }

  return true;
}

void NDTComponent::aliveTimerCb()
{
  const int fusion = fusion_lidar_update_cnt_.exchange(0, std::memory_order_relaxed);
  const int ekf = ekf_data_update_cnt_.exchange(0, std::memory_order_relaxed);
  const int common = common_data_update_cnt_.exchange(0, std::memory_order_relaxed);

  std::ostringstream oss;

  oss << "Fusion cnt: " << fusion;
  if (fusion > 0) {
    printColor(GREEN, oss.str(), log_path);
  } else if (fusion <= 0) {
    printColor(RED, oss.str(), log_path);
  }
  // else {
  //   printColor(YELLOW, oss.str(), log_path);
  // }

  oss.str("");

  oss << "EKF cnt: " << ekf << " Common cnt: " << common;
  // Only the configured seed source is mandatory for NDT. The other counter
  // is informational and must not cause a false-positive health warning.
  const bool seed_healthy = use_common_ ? (common > 0) : (ekf > 0);
  printColor(seed_healthy ? GREEN : RED, oss.str(), log_path);
}

bool NDTComponent::prepareFrameContext(FrameContext & context)
{
  if (!context.lidar_msg) {return false;}
  context.stamp = rclcpp::Time(context.lidar_msg->header.stamp);
  // Seed registration from the pose source nearest to the LiDAR timestamp;
  // Common/INS is selected only when explicitly configured.
  double t_hdr = context.stamp.seconds();
  auto & pos_nearest = context.seed;
  bool has_initial = false;
  if (use_common_) {
    has_initial = GetNearestPosData(t_hdr, common_data_, common_data_mutex_, pos_nearest);
  } else {
    has_initial = GetNearestPosData(t_hdr, ekf_data_, ekf_data_mutex_, pos_nearest);
  }

  if (!has_initial) {
    printColorThrottle(
      RED, LogTag::NoNDT, "matchThread: no initial pose available, skip.", 1000,
      log_path);
    return false;
  }

  const double seed_age_s = std::abs(pos_nearest.sensor_time - t_hdr);
  if (seed_age_s > seed_max_age_s_) {
    std::ostringstream message;
    message << "STALE_SEED scan_stamp=" << std::fixed << std::setprecision(9) << t_hdr
            << " seed_stamp=" << pos_nearest.sensor_time << " age_ms=" << std::setprecision(3)
            << seed_age_s * 1000.0 << " limit_ms=" << seed_max_age_s_ * 1000.0;
    printColorThrottle(RED, LogTag::NoNDT, message.str(), 1000, log_path);
    return false;
  }

  // The same current seed recenters LocalMapManager and initializes NDT.
  auto & T_ekf_current = context.seed_transform;
  T_ekf_current.pretranslate(pos_nearest.pos_data);
  T_ekf_current.rotate(pos_nearest.quat_data);

  // Production primary seed and LocalMap center are both direct EKF.
  LmmGlobalPose ekf_map_pose;
  ekf_map_pose.position = T_ekf_current.translation().cast<double>();
  ekf_map_pose.orientation = Eigen::Quaterniond(T_ekf_current.rotation().cast<double>());
  ekf_map_pose.stamp_sec = t_hdr;
  offline_map_manager_->submitPose(ekf_map_pose);

  // LocalMapManager builds snapshots asynchronously; matching only reads an
  // immutable snapshot so map construction cannot race the registration path.
  auto snapshot = offline_map_manager_->getActiveSnapshot();

  // Only startup waits. An existing active snapshot is always used immediately.
  if (!snapshot) {
    snapshot = offline_map_manager_->waitForFirstSnapshot(std::chrono::milliseconds(200));
    if (!snapshot) {
      if (!stop_threads_) {
        printColorThrottle(RED, LogTag::NoNDT,
          "Map initialization timeout, skip this frame.", 1000, log_path);
      }
      return false;
    }
  }
  if (stop_threads_) {return false;}
  context.snapshot = snapshot;

  // The active region mirrors the immutable snapshot geometry. It constrains
  // target activation without changing the LocalMapManager-owned map content.
  auto & active_region = context.active_region;
  active_region.enabled = true;
  active_region.center = snapshot->center.cast<float>();
  active_region.generation = snapshot->version;
  if (snapshot->use_cylinder_filter) {
    const auto & cylinder = snapshot->local_cylinder;
    active_region.shape = RegistrationRegionShape::CYLINDER;
    active_region.radius = cylinder.radius;
    active_region.minimum = Eigen::Vector3f(
      cylinder.center_x - cylinder.radius,
      cylinder.center_y - cylinder.radius,
      cylinder.center_z + cylinder.low_z_limit);
    active_region.maximum = Eigen::Vector3f(
      cylinder.center_x + cylinder.radius,
      cylinder.center_y + cylinder.radius,
      cylinder.center_z + cylinder.high_z_limit);
  } else {
    const auto & box = snapshot->local_box;
    active_region.shape = RegistrationRegionShape::BOX;
    active_region.minimum = Eigen::Vector3f(box.min_x, box.min_y, box.min_z);
    active_region.maximum = Eigen::Vector3f(box.max_x, box.max_y, box.max_z);
  }

  return true;
}

NDTComponent::FrameComputeResult NDTComponent::executeFrame(const FrameContext & context)
{
  FrameComputeResult result;
  result.ndt_pose = context.seed_transform;
  auto raw_cloud = std::make_shared<pcl::PointCloud<LidarPointType>>();
  pcl::fromROSMsg(*context.lidar_msg, *raw_cloud);
  result.raw_points = raw_cloud->size();
  auto source = ndt_matcher_->preprocessPointCloud(raw_cloud);
  result.preprocess_error = ndt_matcher_->getPreprocessError();
  if (!source || source->empty()) {return result;}
  result.preprocessing_ok = true;
  result.source_points = source->size();
  result.source_cloud = source;
  result.preprocess_ms = ndt_matcher_->getPreprocessTime();
  result.registration_called = true;
  ndt_matcher_->ndtMatchWithTarget(
    source, context.snapshot->cloud, context.snapshot->version, context.active_region,
    context.frame_id, context.seed_transform.translation(),
    Eigen::Quaternionf(context.seed_transform.rotation()), result.ndt_pose, rviz_debug_,
    rclcpp::Time(context.lidar_msg->header.stamp).nanoseconds(), context.lidar_msg->header.frame_id);
  result.registration = ndt_matcher_->getLastRegistrationResult();
  double matching_seconds = 0.0;
  ndt_matcher_->GetNDTMatchingData(
    result.fitness, result.probability, result.iterations, matching_seconds);
  result.matching_ms = matching_seconds * 1000.0;
  return result;
}

void NDTComponent::finalizeFrame(
  const FrameContext & context, FrameComputeResult & result)
{
  if (!result.preprocessing_ok) {
    if (result.preprocess_error) {printColor(RED, result.preprocess_error, log_path);}
    return;
  }
  if (rviz_debug_ && ndt_preprocess_time_pub_) {
    std_msgs::msg::Float32 message;
    message.data = static_cast<float>(result.preprocess_ms);
    ndt_preprocess_time_pub_->publish(message);
  }
  if (!result.registration_called) {return;}
  const auto & T_ekf_current = context.seed_transform;
  const auto & pos_nearest = context.seed;
  const auto & snapshot = context.snapshot;
  const double t_hdr = context.stamp.seconds();
  Eigen::Isometry3f pose_estimate = T_ekf_current;
  Eigen::Isometry3f registration_pose = T_ekf_current;
  std::array<double, 36> output_covariance{};
  output_covariance[0] = 100.0;
  output_covariance[7] = 100.0;
  output_covariance[14] = 100.0;
  output_covariance[21] = 50.0;
  output_covariance[28] = 50.0;
  output_covariance[35] = 50.0;
  bool measurement_valid = false;
  const bool cuda_backend = ndt_matcher_->usesCudaBackend();
  const auto & ndt_estimate = result.ndt_pose;
  const auto & native = result.registration;
  registration_pose = ndt_estimate;
  if (!native.backend_error.empty()) {
    printColor(RED, "NDT backend: " + native.backend_error, log_path);
  }

  if (ndt_matcher_->usesExperimentalBackend()) {
    const auto policy = applyExperimentalMeasurementPolicy(native);
    measurement_valid = policy.measurement_valid;
    if (measurement_valid) {pose_estimate = ndt_estimate; output_covariance = policy.output_covariance;}
  } else if (cuda_backend) {
    const auto policy = applyCudaMeasurementPolicy(native);
    measurement_valid = policy.measurement_valid;
    if (measurement_valid) {
      pose_estimate = ndt_estimate;
      output_covariance = policy.output_covariance;
    }
    if (policy.pcl_fit_covariance_fallback && !pcl_fit_fallback_warning_emitted_) {
      printColor(
        YELLOW,
        "CUDA NDT pose accepted, but pcl_fit_score is non-finite; using native covariance "
        "(warning shown once)",
        log_path);
      pcl_fit_fallback_warning_emitted_ = true;
    }
  } else {
    const auto policy = applyCpuMeasurementPolicy(native);
    measurement_valid = policy.measurement_valid;
    if (measurement_valid) {
      pose_estimate = ndt_estimate;
      output_covariance = policy.output_covariance;
    }
  }
  result.measurement_valid = measurement_valid;

  const float ndt_fitness_score = result.fitness;
  const float ndt_probability = result.probability;
  const int ndt_iterations = result.iterations;
  const double matching_time_ms = result.matching_ms;

  if (debug_output) {
    if (cuda_backend) {
      printColor(
        WHITE,
        "NDT detail: backend=cuda_ndt, exit=" + native.exit_reason +
        ", converged=" + std::to_string(native.converged) +
        ", iterations=" + std::to_string(native.iterations) +
        ", candidate_valid=" + std::to_string(native.candidate_valid) +
        ", reliable=" + std::to_string(native.reliable) +
        ", fitness=" + (std::isfinite(native.fitness_score) ?
        std::to_string(native.fitness_score) : "unavailable") +
        ", native_match_score=" + std::to_string(native.match_score) +
        ", pcl_fit_complete=" + std::to_string(native.pcl_fit_score_complete) +
        ", pcl_fit_miss=" + std::to_string(native.pcl_fit_miss_count) +
        ", pcl_fit_max_shell_hit=" +
        std::to_string(native.pcl_fit_max_shell_hit_count) +
        ", match_ms=" + std::to_string(matching_time_ms),
        log_path);
    } else {
      printColor(
        WHITE,
        "NDT detail: backend=ndt_omp, exit=" + native.exit_reason +
        ", converged=" + std::to_string(native.converged) +
        ", iterations=" + std::to_string(native.iterations) +
        ", fitness=" + std::to_string(native.fitness_score) +
        ", match_ms=" + std::to_string(matching_time_ms),
        log_path);
    }
  } else {
    const auto now = std::chrono::steady_clock::now();
    if (measurement_valid) {
      const bool should_log_success =
        last_ndt_success_log_.time_since_epoch().count() == 0 ||
        std::chrono::duration_cast<std::chrono::milliseconds>(
        now - last_ndt_success_log_).count() >= 1000;
      if (should_log_success) {
        last_ndt_success_log_ = now;
        // Legacy 1 Hz normal-output cadence and Good/Poor/Bad fitness grading.
        // New timing is split into preprocessing and registration, unlike the
        // legacy ndt_matching_time_ which covered a larger processing path.
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(2);
        const double fitness = native.fitness_score;
        auto log_color = GREEN;
        if (!std::isfinite(fitness)) {
          oss << "NDT matching accepted, fitness unavailable";
          log_color = YELLOW;
        } else if (fitness > 0.0 && fitness <= 4.0) {
          oss << "Good NDT matching, fitness score: " << fitness;
        } else if (fitness > 4.0 && fitness < 10.0) {
          oss << "Poor NDT matching, fitness score: " << fitness;
          log_color = YELLOW;
        } else {
          oss << "Bad NDT matching, fitness score: " << fitness;
          log_color = RED;
        }
        oss << ", match_ms: " << static_cast<int>(matching_time_ms)
            << ", preprocess_ms: " << static_cast<int>(result.preprocess_ms);
        printColor(log_color, oss.str(), log_path);
      }
    }
  }

  // Log every rejected measurement immediately, once per processed failed frame.
  // Successful matches remain rate-limited to one message per second.
  if (!measurement_valid) {
    std::ostringstream oss;
    oss << "NDT match failed, exit=" << native.exit_reason
        << ", iterations=" << native.iterations
        << ", fitness=";
    if (std::isfinite(native.fitness_score)) {
      oss << std::fixed << std::setprecision(2) << native.fitness_score;
    } else {
      oss << "unavailable";
    }
    oss << ", match_ms=" << std::fixed << std::setprecision(2)
        << matching_time_ms;
    printColor(RED, oss.str(), log_path);
  }

  // Rejected frames retain the current EKF pose; their covariance communicates
  // that this LiDAR measurement must not move the estimator.
  const int64_t header_ns = static_cast<int64_t>(context.stamp.nanoseconds());
  geometry_msgs::msg::PoseWithCovarianceStamped pose_msg;
  pose_msg.header.stamp = rclcpp::Time(header_ns);
  pose_msg.header.frame_id = pc_map_frame_;
  pose_msg.pose.pose.position.x = pose_estimate.translation().x();
  pose_msg.pose.pose.position.y = pose_estimate.translation().y();
  pose_msg.pose.pose.position.z = pose_estimate.translation().z();
  const Eigen::Quaternionf output_q(pose_estimate.rotation());
  pose_msg.pose.pose.orientation.w = output_q.w();
  pose_msg.pose.pose.orientation.x = output_q.x();
  pose_msg.pose.pose.orientation.y = output_q.y();
  pose_msg.pose.pose.orientation.z = output_q.z();
  pose_msg.pose.covariance = output_covariance;

  if (enable_profiling_) {
    const auto processed_now = std::chrono::steady_clock::now();
    RuntimeProfilingRecord record;
    record.sensor_stamp_ns = header_ns;
    record.frame_id = context.frame_id;
    record.backend = native.backend_name;
    record.raw_points = result.raw_points;
    record.source_points = result.source_points;
    record.input_interval_ms = previous_stamp_ns_ == 0 ? 0.0 : (header_ns - previous_stamp_ns_) / 1.0e6;
    record.processed_interval_ms = previous_processed_.time_since_epoch().count() == 0 ? 0.0 :
      std::chrono::duration<double, std::milli>(processed_now - previous_processed_).count();
    const auto drops = lidar_mailbox_.drops();
    record.queue_drop_total = drops; record.queue_drop_since_last = drops - previous_drop_total_;
    record.seed_source = use_common_ ? "common" : "ekf";
    record.seed_stamp_ns = static_cast<std::int64_t>(pos_nearest.sensor_time * 1.0e9);
    record.seed_dt_ms = (pos_nearest.sensor_time - t_hdr) * 1000.0;
    const auto seed_rpy = diagnosticRpy(T_ekf_current.rotation());
    record.seed_x = T_ekf_current.translation().x(); record.seed_y = T_ekf_current.translation().y();
    record.seed_z = T_ekf_current.translation().z(); record.seed_roll = seed_rpy.x();
    record.seed_pitch = seed_rpy.y(); record.seed_yaw = seed_rpy.z();
    record.map_version = snapshot->version; record.target_points = snapshot->cloud->size();
    record.target_generation_stamp_ns = static_cast<std::int64_t>(snapshot->pose_stamp_sec * 1.0e9);
    record.target_age_ms = (t_hdr - snapshot->pose_stamp_sec) * 1000.0;
    record.target_center_x = snapshot->center.x(); record.target_center_y = snapshot->center.y();
    record.target_center_z = snapshot->center.z();
    record.target_shape = snapshot->use_cylinder_filter ? "cylinder" : "box";
    record.converged = native.converged; record.success = native.success;
    record.measurement_valid = measurement_valid; record.exit_reason = native.exit_reason;
    record.fitness_score = native.fitness_score; record.match_score = native.match_score;
    record.pcl_fit_enabled = native.pcl_fit_enabled;
    record.pcl_fit_score = native.pcl_fit_score;
    record.pcl_fit_score_complete = native.pcl_fit_score_complete;
    record.pcl_fit_ms = native.pcl_fit_ms;
    record.pcl_fit_neighbor_found_count = native.pcl_fit_neighbor_found_count;
    record.pcl_fit_miss_count = native.pcl_fit_miss_count;
    record.pcl_fit_max_shell_hit_count = native.pcl_fit_max_shell_hit_count;
    record.raw_fit_points = native.raw_fit_points;
    record.raw_fit_voxels = native.raw_fit_voxels;
    record.raw_fit_hash_capacity = native.raw_fit_hash_capacity;
    record.raw_fit_persistent_bytes = native.raw_fit_persistent_bytes;
    record.transformation_probability = native.transformation_probability; record.iterations = native.iterations;
    const auto ndt_rpy = diagnosticRpy(registration_pose.rotation());
    record.ndt_x = registration_pose.translation().x(); record.ndt_y = registration_pose.translation().y();
    record.ndt_z = registration_pose.translation().z(); record.ndt_roll = ndt_rpy.x();
    record.ndt_pitch = ndt_rpy.y(); record.ndt_yaw = ndt_rpy.z();
    const auto correction = T_ekf_current.inverse() * registration_pose;
    const auto correction_rpy = diagnosticRpy(correction.rotation());
    record.corr_body_x = correction.translation().x(); record.corr_body_y = correction.translation().y();
    record.corr_body_z = correction.translation().z(); record.corr_roll = correction_rpy.x();
    record.corr_pitch = correction_rpy.y(); record.corr_yaw = correction_rpy.z();
    record.preprocess_ms = result.preprocess_ms; record.align_ms = matching_time_ms;
    record.matching_total_ms = matching_time_ms;
    record.cov_x = output_covariance[0]; record.cov_y = output_covariance[7]; record.cov_z = output_covariance[14];
    record.cov_roll = output_covariance[21]; record.cov_pitch = output_covariance[28]; record.cov_yaw = output_covariance[35];
    record.registration = native.diagnostics;
    record.correspondences = native.correspondences;
    runtime_profiling_.enqueue(std::move(record));
    previous_stamp_ns_ = header_ns; previous_processed_ = processed_now; previous_drop_total_ = drops;
  }
  if (lidar_match_pub_) {
    eskf_localizer::msg::LidarMatch match;
    match.pose=pose_msg; match.observation_id=context.frame_id;
    match.backend=native.backend_name;
    match.matcher_valid=measurement_valid; match.converged=native.converged;
    // Backend identity remains stable; optional Euclidean PCL Fitness has its own
    // availability flag and must not be encoded by changing the selected backend name.
    if (cuda_backend && native.pcl_fit_enabled && native.pcl_fit_score_complete) {
      match.fitness_available=std::isfinite(native.pcl_fit_score);
      match.fitness=native.pcl_fit_score;
    } else if (!cuda_backend && !ndt_matcher_->usesExperimentalBackend()) {
      match.fitness_available=std::isfinite(native.fitness_score);
      match.fitness=native.fitness_score;
    }
    match.score_available=measurement_valid && std::isfinite(native.match_score);
    match.score=native.match_score;
    // Native correspondence counts differ by backend; zero means unavailable here.
    match.correspondences_available=native.correspondences>0;
    match.correspondences=native.correspondences;
    if (ndt_matcher_->usesExperimentalBackend()) {
      match = makeExperimentalAtomicMatch(native, pose_msg, context.frame_id, measurement_valid);
    }
    lidar_match_pub_->publish(match);
  }
  ndt_process_pose_with_covariance_pub_->publish(pose_msg);

  if (measurement_valid && rviz_debug_) {
    // rviz 调试信息发布
      if (debug_output) {
        printColor(WHITE, "[Localization] pub rviz debug info", log_path);
      }
      std_msgs::msg::Float32 ndt_matching_time_msg;
      ndt_matching_time_msg.data = matching_time_ms;
      ndt_matching_time_pub_->publish(ndt_matching_time_msg);

      std_msgs::msg::Float32 ndt_score_msg;
      ndt_score_msg.data = ndt_fitness_score;
      ndt_score_pub_->publish(ndt_score_msg);

      std_msgs::msg::Float32 ndt_probability_msg;
      ndt_probability_msg.data = ndt_probability;
      ndt_probability_pub_->publish(ndt_probability_msg);

      std_msgs::msg::Float32 ndt_iteration_msg;
      ndt_iteration_msg.data = ndt_iterations;
      ndt_iteration_pub_->publish(ndt_iteration_msg);

      sensor_msgs::msg::PointCloud2 point_cloud_msgs;
      auto local_scan = ndt_matcher_->GetLocalPointCloudScan();
      auto local_map = ndt_matcher_->GetLocalPointCloudMap();

      pcl::toROSMsg(*local_scan, point_cloud_msgs);
      point_cloud_msgs.header.frame_id = pc_map_frame_;
      merged_point_cloud_scan_pub_->publish(point_cloud_msgs);

      pcl::toROSMsg(*local_map, point_cloud_msgs);
      point_cloud_msgs.header.frame_id = pc_map_frame_;
      local_point_cloud_map_pub_->publish(point_cloud_msgs);
  }
}

void NDTComponent::matchThreadFunc()
{
  pthread_setname_np(pthread_self(), "ndt_match");
  while (!stop_threads_) {
    FrameContext context;
    context.lidar_msg = lidar_mailbox_.take(context.frame_id);
    if (!context.lidar_msg) {break;}
    if (!prepareFrameContext(context)) {continue;}
    FrameComputeResult result;
    try {
      runJoinedFrameWorker([this, &context, &result] {
        result = executeFrame(context);
      });
    } catch (const std::exception & error) {
      printColor(RED, std::string("Frame computation failed: ") + error.what(), log_path);
      continue;
    } catch (...) {
      printColor(RED, "Frame computation failed: unknown exception", log_path);
      continue;
    }
    finalizeFrame(context, result);
    if (research_snapshot_capture_.enabled()) {
      ResearchSnapshotCapture::Frame capture_frame;
      capture_frame.scan = std::move(context.lidar_msg);
      capture_frame.source = result.source_cloud;
      capture_frame.map = context.snapshot;
      capture_frame.active_region = context.active_region;
      capture_frame.seed = context.seed_transform;
      capture_frame.matched_pose = result.ndt_pose;
      capture_frame.frame_id = context.frame_id;
      capture_frame.stamp_ns = context.stamp.nanoseconds();
      capture_frame.seed_stamp_ns = static_cast<std::int64_t>(context.seed.sensor_time * 1.0e9);
      capture_frame.seed_receipt_wall_ns = static_cast<std::int64_t>(context.seed.sys_time * 1.0e9);
      capture_frame.match_finished_wall_ns = static_cast<std::int64_t>(nowWallSec() * 1.0e9);
      capture_frame.valid = result.measurement_valid;
      capture_frame.converged = result.registration.converged;
      const auto correction = context.seed_transform.inverse() * result.ndt_pose;
      capture_frame.translation_correction_m = correction.translation().norm();
      capture_frame.rotation_correction_rad = Eigen::AngleAxisf(correction.rotation()).angle();
      research_snapshot_capture_.offer(std::move(capture_frame));
    }
  }
}

double NDTComponent::nowWallSec()
{
  using namespace std::chrono;
  return duration<double>(system_clock::now().time_since_epoch()).count();
}

RCLCPP_COMPONENTS_REGISTER_NODE(NDTComponent)

} // namespace a2rl_lidar_ndt
