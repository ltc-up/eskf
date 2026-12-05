// local_map_manager.cpp — 从 offline_map 迁移至 lidar_ndt 的局部地图管理器实现
#include "lidar_ndt/local_map_manager.h"
#include "lidar_ndt/common.h"

#include <algorithm>
#include <cmath>
#include <exception>
#include <pcl/common/point_tests.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pthread.h>
#include <utility>

namespace a2rl_lidar_ndt {

// ======================== 日志宏（桥接到 lidar_ndt 的 printColor） ========================

namespace {
// 日志路径：由外部（NDTComponent 构造时）通过 log_path 全局变量设置
// 使用 lidar_ndt/common.h 中声明的 extern std::string log_path

inline void lmmInfo(const std::string &msg) { printColor(WHITE, msg, log_path); }
inline void lmmWarn(const std::string &msg) { printColor(YELLOW, msg, log_path); }
inline void lmmError(const std::string &msg) { printColor(RED, msg, log_path); }
}  // namespace

// ======================== SparseGridMapStorage ========================

SparseGridMapStorage::SparseGridMapStorage(const SparseGridConfig &config) : config_(config) {}

bool SparseGridMapStorage::buildFromGlobalCloud(const LmmPointCloudPtr &global_cloud) {
  if (!global_cloud || global_cloud->empty()) {
    lmmError("global cloud is nullptr or empty");
    return false;
  }

  cells_.clear();
  total_points_ = 0;

  for (const auto &pt : global_cloud->points) {
    if (!pcl::isFinite(pt)) continue;
    appendPointToCell(pt);
    ++total_points_;
  }

  lmmInfo("Grid built: " + std::to_string(cells_.size()) + " cells, " +
          std::to_string(total_points_) + " points");
  return !cells_.empty();
}

GridKey2D SparseGridMapStorage::pointToKey(float x, float y) const {
  GridKey2D key;
  key.ix = static_cast<int>(std::floor(x / config_.cell_size));
  key.iy = static_cast<int>(std::floor(y / config_.cell_size));
  return key;
}

void SparseGridMapStorage::appendPointToCell(const LmmPointType &pt) {
  const GridKey2D key = pointToKey(pt.x, pt.y);
  auto &cell = cells_[key];

  if (!cell.cloud) {
    cell.cloud.reset(new LmmPointCloud());
  }

  if (cell.cloud->empty()) {
    cell.key = key;
    cell.min_z = pt.z;
    cell.max_z = pt.z;
  } else {
    cell.min_z = std::min(cell.min_z, pt.z);
    cell.max_z = std::max(cell.max_z, pt.z);
  }

  cell.cloud->push_back(pt);
}

std::vector<GridKey2D> SparseGridMapStorage::queryIntersectedCells(const BoxRegion &region) const {
  std::vector<GridKey2D> keys;

  const int ix_min = static_cast<int>(std::floor(region.min_x / config_.cell_size));
  const int ix_max = static_cast<int>(std::floor(region.max_x / config_.cell_size));
  const int iy_min = static_cast<int>(std::floor(region.min_y / config_.cell_size));
  const int iy_max = static_cast<int>(std::floor(region.max_y / config_.cell_size));

  keys.reserve(static_cast<std::size_t>((ix_max - ix_min + 1) * (iy_max - iy_min + 1)));

  for (int ix = ix_min; ix <= ix_max; ix++) {
    for (int iy = iy_min; iy <= iy_max; iy++) {
      const GridKey2D key{ix, iy};
      auto it = cells_.find(key);
      if (it == cells_.end()) continue;

      if (it->second.max_z < region.min_z || it->second.min_z > region.max_z) continue;
      keys.push_back(key);
    }
  }

  return keys;
}

std::vector<GridKey2D> SparseGridMapStorage::queryIntersectedCells(const CylinderRegion &region) const {
  const BoxRegion box{region.center_x - region.radius,      region.center_x + region.radius,
                      region.center_y - region.radius,      region.center_y + region.radius,
                      region.center_z + region.low_z_limit, region.center_z + region.high_z_limit};
  return queryIntersectedCells(box);
}

LmmPointCloudPtr SparseGridMapStorage::collectCloudFromCells(const std::vector<GridKey2D> &keys) const {
  LmmPointCloudPtr out(new LmmPointCloud());

  std::size_t total_reserve = 0;
  for (const auto &key : keys) {
    auto it = cells_.find(key);
    if (it == cells_.end() || !it->second.cloud) continue;
    total_reserve += it->second.cloud->size();
  }
  out->reserve(total_reserve);

  for (const auto &key : keys) {
    auto it = cells_.find(key);
    if (it == cells_.end() || !it->second.cloud) continue;

    const auto &cell_cloud = *(it->second.cloud);
    out->insert(out->end(), cell_cloud.begin(), cell_cloud.end());
  }
  return out;
}

bool SparseGridMapStorage::pointInsideBox(const LmmPointType &pt, const BoxRegion &region) {
  return pt.x >= region.min_x && pt.x <= region.max_x && pt.y >= region.min_y && pt.y <= region.max_y &&
         pt.z >= region.min_z && pt.z <= region.max_z;
}

bool SparseGridMapStorage::pointInsideCylinder(const LmmPointType &pt, const CylinderRegion &region) {
  const float dx = pt.x - region.center_x;
  const float dy = pt.y - region.center_y;
  const float dz = pt.z - region.center_z;

  return (dx * dx + dy * dy) <= region.radius * region.radius && dz >= region.low_z_limit &&
         dz <= region.high_z_limit;
}

LmmPointCloudPtr SparseGridMapStorage::collectCloudInBox(const BoxRegion &region) const {
  return collectCloudInBox(region, queryIntersectedCells(region));
}

LmmPointCloudPtr SparseGridMapStorage::collectCloudInBox(
    const BoxRegion &region, const std::vector<GridKey2D> &keys) const {
  LmmPointCloudPtr out(new LmmPointCloud());
  std::size_t total_reserve = 0;
  for (const auto &key : keys) {
    const auto it = cells_.find(key);
    if (it == cells_.end() || !it->second.cloud) continue;
    total_reserve += it->second.cloud->size();
  }
  out->reserve(total_reserve);

  // Preserve the coarse collector's cell order and each cell's point order.
  for (const auto &key : keys) {
    const auto it = cells_.find(key);
    if (it == cells_.end() || !it->second.cloud) continue;
    for (const auto &pt : it->second.cloud->points) {
      if (pointInsideBox(pt, region)) {
        out->push_back(pt);
      }
    }
  }
  return out;
}

LmmPointCloudPtr SparseGridMapStorage::collectCloudInCylinder(const CylinderRegion &region) const {
  return collectCloudInCylinder(region, queryIntersectedCells(region));
}

LmmPointCloudPtr SparseGridMapStorage::collectCloudInCylinder(
    const CylinderRegion &region, const std::vector<GridKey2D> &keys) const {
  LmmPointCloudPtr out(new LmmPointCloud());
  std::size_t total_reserve = 0;
  for (const auto &key : keys) {
    const auto it = cells_.find(key);
    if (it == cells_.end() || !it->second.cloud) continue;
    total_reserve += it->second.cloud->size();
  }
  out->reserve(total_reserve);

  // Preserve the coarse collector's cell order and each cell's point order.
  for (const auto &key : keys) {
    const auto it = cells_.find(key);
    if (it == cells_.end() || !it->second.cloud) continue;
    for (const auto &pt : it->second.cloud->points) {
      if (pointInsideCylinder(pt, region)) {
        out->push_back(pt);
      }
    }
  }
  return out;
}

// ======================== LocalMapManager ========================

LocalMapManager::LocalMapManager(const LocalMapManagerConfig &config)
    : config_(config), storage_(config.grid_config) {}

LocalMapManager::~LocalMapManager() { stop(); }

bool LocalMapManager::initialize() {
  last_initialization_error_.clear();
  const auto fail = [this](const std::string &reason) -> bool {
    last_initialization_error_ = reason;
    lmmError("[LocalMapManager FATAL] " + reason);
    return false;
  };

  if (config_.global_map_pcd.empty()) {
    return fail("'pcd_path' is empty; global map is required for NDT.");
  }

  // 加载高精度原始 PCD 地图
  LmmPointCloudPtr global_cloud(new LmmPointCloud());
  int load_status = -1;
  try {
    load_status = pcl::io::loadPCDFile<LmmPointType>(config_.global_map_pcd, *global_cloud);
  } catch (const std::exception &e) {
    return fail("Exception while loading PCD '" + config_.global_map_pcd + "': " + e.what());
  }
  if (load_status != 0) {
    return fail("Cannot load PCD '" + config_.global_map_pcd +
                "' (PCL status=" + std::to_string(load_status) +
                "); check file path, permissions and PCD format.");
  }
  if (global_cloud->empty()) {
    return fail("Global PCD has zero points: " + config_.global_map_pcd);
  }
  global_raw_point_count_ = global_cloud->size();
  lmmInfo("Loaded global PCD: " + std::to_string(global_cloud->size()) + " points");

  // 对全局地图进行降采样（与原版单线程行为一致，仅在初始化时执行一次）
  if (config_.downsample_size > 1e-6f) {
    try {
      global_cloud = downsampleCloud(global_cloud);
    } catch (const std::exception &e) {
      return fail("Global PCD downsampling failed: " + std::string(e.what()));
    }
    if (!global_cloud || global_cloud->empty()) {
      return fail("Global PCD became empty after downsampling: " + config_.global_map_pcd);
    }
    lmmInfo("Global map downsampled to " + std::to_string(global_cloud->size()) +
            " points (leaf=" + std::to_string(config_.downsample_size) + "m)");
  }

  // CPU sparse storage and CUDA consume the exact same immutable downsample.
  if (!storage_.buildFromGlobalCloud(global_cloud)) {
    return fail("Global map grid is empty (no usable finite points): " + config_.global_map_pcd);
  }
  global_downsampled_cloud_ = global_cloud;
  return true;
}

void LocalMapManager::start() {
  if (running_) {
    lmmWarn("LocalMapManager already running");
    return;
  }

  {
    std::lock_guard<std::mutex> lock(pose_mutex_);
    stop_requested_ = false;
  }
  {
    std::unique_lock<std::shared_mutex> lock(snapshot_mutex_);
    snapshot_wait_stopped_ = false;
  }
  running_ = true;
  worker_thread_ = std::thread(&LocalMapManager::workerLoop, this);
}

void LocalMapManager::requestStop() {
  {
    std::lock_guard<std::mutex> lock(pose_mutex_);
    stop_requested_ = true;
  }
  {
    std::unique_lock<std::shared_mutex> lock(snapshot_mutex_);
    snapshot_wait_stopped_ = true;
  }
  pose_cv_.notify_all();
  snapshot_cv_.notify_all();
}

void LocalMapManager::stop() {
  requestStop();
  if (worker_thread_.joinable()) {worker_thread_.join();}
  running_ = false;
}

void LocalMapManager::submitPose(const LmmGlobalPose &pose) {
  {
    std::lock_guard<std::mutex> lock(pose_mutex_);
    if (stop_requested_) {return;}
    latest_pose_ = pose;
    has_pending_pose_ = true;
    ++pose_seq_;
  }
  pose_cv_.notify_one();
}

LocalMapSnapshot::ConstPtr LocalMapManager::getActiveSnapshot() const {
  std::shared_lock<std::shared_mutex> lock(snapshot_mutex_);
  return active_snapshot_;
}

LocalMapSnapshot::ConstPtr LocalMapManager::waitForFirstSnapshot(
    std::chrono::milliseconds timeout) {
  std::unique_lock<std::shared_mutex> lock(snapshot_mutex_);
  snapshot_cv_.wait_for(lock, timeout, [this] {
    return snapshot_wait_stopped_ || active_snapshot_;
  });
  return snapshot_wait_stopped_ ? nullptr : active_snapshot_;
}

LmmPointCloudConstPtr LocalMapManager::getGlobalDownsampledCloud() const {
  return global_downsampled_cloud_;
}

void LocalMapManager::workerLoop() {
  pthread_setname_np(pthread_self(), "ndt_local_map");
  uint64_t last_handled_pose_seq = 0;

  while (true) {
    LmmGlobalPose pose;
    {
      std::unique_lock<std::mutex> lock(pose_mutex_);
      pose_cv_.wait(lock, [this, &last_handled_pose_seq] {
        return stop_requested_ || (has_pending_pose_ && pose_seq_ != last_handled_pose_seq);
      });
      if (stop_requested_) {break;}
      pose = latest_pose_;
      last_handled_pose_seq = pose_seq_;
      has_pending_pose_ = false;
    }

    auto previous = getActiveSnapshot();
    if (!shouldUpdateLocalMap(pose, previous)) {continue;}
    // Build fully off-lock; readers retain the old immutable snapshot.
    auto built = buildSnapshotFromPose(pose, previous);
    if (!built) {continue;}
    LocalMapSnapshot::ConstPtr replacement = std::move(built);
    {
      std::unique_lock<std::shared_mutex> lock(snapshot_mutex_);
      if (snapshot_wait_stopped_) {break;}
      active_snapshot_.swap(replacement);
    }
    snapshot_cv_.notify_all();
    // Release the previous cloud outside snapshot_mutex_.
  }
}

bool LocalMapManager::shouldUpdateLocalMap(const LmmGlobalPose &pose,
                                            const LocalMapSnapshot::ConstPtr &snapshot) const {
  if (!snapshot) return true;

  const double dist = (pose.position - snapshot->center).norm();
  return dist >= static_cast<double>(config_.update_translation_threshold);
}

BoxRegion LocalMapManager::computeLocalBox(const Eigen::Vector3d &pos) const {
  BoxRegion box;
  box.min_x = static_cast<float>(pos.x() - config_.local_box_size_x * 0.5f);
  box.max_x = static_cast<float>(pos.x() + config_.local_box_size_x * 0.5f);
  box.min_y = static_cast<float>(pos.y() - config_.local_box_size_y * 0.5f);
  box.max_y = static_cast<float>(pos.y() + config_.local_box_size_y * 0.5f);
  box.min_z = static_cast<float>(pos.z() + config_.local_box_min_z);
  box.max_z = static_cast<float>(pos.z() + config_.local_box_max_z);
  return box;
}

CylinderRegion LocalMapManager::computeLocalCylinder(const Eigen::Vector3d &pos) const {
  CylinderRegion cyl;
  cyl.center_x = static_cast<float>(pos.x());
  cyl.center_y = static_cast<float>(pos.y());
  cyl.center_z = static_cast<float>(pos.z());
  cyl.radius = config_.local_cylinder_radius;
  cyl.low_z_limit = config_.local_cylinder_low_z;
  cyl.high_z_limit = config_.local_cylinder_high_z;
  return cyl;
}

std::shared_ptr<LocalMapSnapshot>
LocalMapManager::buildSnapshotFromPose(const LmmGlobalPose &pose,
                                        const LocalMapSnapshot::ConstPtr &prev_snapshot) {
  (void)prev_snapshot;

  const BoxRegion local_box = computeLocalBox(pose.position);
  const CylinderRegion local_cylinder = computeLocalCylinder(pose.position);
  const auto active_cells = config_.use_cylinder_filter ?
    storage_.queryIntersectedCells(local_cylinder) :
    storage_.queryIntersectedCells(local_box);

  LmmPointCloudPtr local_cloud;
  if (config_.use_cylinder_filter) {
    local_cloud = storage_.collectCloudInCylinder(local_cylinder, active_cells);
  } else {
    local_cloud = storage_.collectCloudInBox(local_box, active_cells);
  }

  if (!local_cloud || local_cloud->empty()) {
    lmmError("local cloud is empty during build new snapshot");
    return nullptr;
  }

  // Global-map downsampling is applied once during initialize().
  auto snapshot = std::make_shared<LocalMapSnapshot>();
  snapshot->cloud = local_cloud;
  snapshot->local_box = local_box;
  snapshot->local_cylinder = local_cylinder;
  snapshot->use_cylinder_filter = config_.use_cylinder_filter;
  snapshot->active_cells = active_cells;
  snapshot->version = next_snapshot_version_++;
  snapshot->point_num = local_cloud->size();
  snapshot->pose_stamp_sec = pose.stamp_sec;
  snapshot->center = pose.position;

  return snapshot;
}

LmmPointCloudPtr LocalMapManager::downsampleCloud(const LmmPointCloudPtr &input) const {
  if (!input || input->empty()) {
    lmmWarn("input cloud for downsample is empty");
    return input;
  }
  if (config_.downsample_size <= 1e-6f) {
    lmmWarn("downsample_size is too small, skip downsample");
    return input;
  }

  LmmPointCloudPtr output(new LmmPointCloud());
  pcl::VoxelGrid<LmmPointType> voxel_filter;
  voxel_filter.setLeafSize(config_.downsample_size, config_.downsample_size, config_.downsample_size);
  voxel_filter.setInputCloud(input);
  voxel_filter.filter(*output);
  return output;
}

}  // namespace a2rl_lidar_ndt
