#pragma once

// CPU global-map index and asynchronous immutable local-map snapshots.

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <shared_mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace a2rl_lidar_ndt
{

// ======================== 基础数据结构 ========================

using LmmPointType = pcl::PointXYZI;
using LmmPointCloud = pcl::PointCloud<LmmPointType>;
using LmmPointCloudPtr = LmmPointCloud::Ptr;
using LmmPointCloudConstPtr = LmmPointCloud::ConstPtr;

/// @brief Sparse global-map cell key in the horizontal plane.
struct GridKey2D
{
  int ix = 0;
  int iy = 0;
  bool operator==(const GridKey2D &other) const { return ix == other.ix && iy == other.iy; }
};

struct GridKey2DHash
{
  std::size_t operator()(const GridKey2D & k) const
  {
    std::size_t h1 = std::hash<int>{}(k.ix);
    std::size_t h2 = std::hash<int>{}(k.iy);
    return h1 ^ (h2 << 1);
  }
};

/// @brief Axis-aligned local-map query region in map-frame metres.
struct BoxRegion
{
  float min_x = 100.0f, max_x = 100.0f;
  float min_y = 35.0f, max_y = -35.0f;
  float min_z = 1.0f, max_z = 8.0f;
};

/// @brief Cylindrical local-map query region in map-frame metres.
struct CylinderRegion
{
  float center_x = 0.0f, center_y = 0.0f, center_z = 0.0f;
  float radius = 50.0f;
  float low_z_limit = 1.0f, high_z_limit = 8.0f;
};

/// @brief Map-frame EKF/Common pose submitted to the asynchronous map worker.
struct LmmGlobalPose
{
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
  double stamp_sec = 0.0;
};

// ======================== 稀疏网格存储配置 ========================

struct SparseGridConfig
{
  float cell_size = 20.0f;
};

// ======================== 局部地图管理器配置 ========================

struct LocalMapManagerConfig
{
  /// Absolute PCD map path loaded once during initialize().
  std::string global_map_pcd;

  /// Sparse-grid and local extraction geometry, in PCD-map metres.
  SparseGridConfig grid_config;
  float local_box_size_x = 400.0f;
  float local_box_size_y = 400.0f;
  float local_box_min_z = -10.0f;
  float local_box_max_z = 30.0f;

  float local_cylinder_radius = 120.0f;
  float local_cylinder_low_z = -10.0f;
  float local_cylinder_high_z = 30.0f;

  /// Rebuild a snapshot after the submitted pose moves this far, in metres.
  float update_translation_threshold = 10.0f;
  /// Global-map downsampling leaf size in metres; applied during initialize().
  float downsample_size = 0.8f;

  /// Selects the active-region shape used by the matcher.
  bool use_cylinder_filter = true;
};

// ======================== 地图快照 ========================

struct LocalMapSnapshot
{
  using Ptr = std::shared_ptr<LocalMapSnapshot>;
  using ConstPtr = std::shared_ptr<const LocalMapSnapshot>;

  /// Immutable cloud consumed by the matching thread in the PCD-map frame.
  LmmPointCloudConstPtr cloud{new LmmPointCloud()};
  BoxRegion local_box;
  CylinderRegion local_cylinder;
  bool use_cylinder_filter = false;
  std::vector<GridKey2D> active_cells;

  /// Monotonic snapshot version and source pose timestamp in seconds.
  uint64_t version = 0;
  std::size_t point_num = 0;
  double pose_stamp_sec = 0.0;
  Eigen::Vector3d center = Eigen::Vector3d::Zero();
};

// ======================== 网格单元 ========================

struct GridCellPcl
{
  GridKey2D key;
  LmmPointCloudPtr cloud{new LmmPointCloud()};
  float min_z = 0.0f;
  float max_z = 0.0f;
};

// ======================== 稀疏网格地图存储 ========================

class SparseGridMapStorage
{
public:
  explicit SparseGridMapStorage(const SparseGridConfig &config);

  /// @brief 从降采样后的点云直接构建网格（跳过文件加载）
  bool buildFromGlobalCloud(const LmmPointCloudPtr &global_cloud);

  /// @brief 查询与矩形区域相交的网格单元
  std::vector<GridKey2D> queryIntersectedCells(const BoxRegion &region) const;
  std::vector<GridKey2D> queryIntersectedCells(const CylinderRegion &region) const;

  /// @brief 收集指定单元内的所有点云
  LmmPointCloudPtr collectCloudFromCells(const std::vector<GridKey2D> &keys) const;

  /// @brief 从矩形区域收集点云（先粗筛单元，再精确裁剪）
  LmmPointCloudPtr collectCloudInBox(const BoxRegion &region) const;
  LmmPointCloudPtr collectCloudInBox(
    const BoxRegion &region, const std::vector<GridKey2D> &keys) const;

  /// @brief 从圆柱区域收集点云（先粗筛单元，再精确裁剪）
  LmmPointCloudPtr collectCloudInCylinder(const CylinderRegion &region) const;
  LmmPointCloudPtr collectCloudInCylinder(
    const CylinderRegion &region, const std::vector<GridKey2D> &keys) const;

private:
  GridKey2D pointToKey(float x, float y) const;
  void appendPointToCell(const LmmPointType &pt);

  static bool pointInsideBox(const LmmPointType &pt, const BoxRegion &region);
  static bool pointInsideCylinder(const LmmPointType &pt, const CylinderRegion &region);

  SparseGridConfig config_;
  std::unordered_map<GridKey2D, GridCellPcl, GridKey2DHash> cells_;
  std::size_t total_points_ = 0;
};

// ======================== 局部地图管理器 ========================

/** CPU global-map and immutable local-snapshot owner.
 *
 * submitPose() is non-blocking. A private worker builds snapshots and publishes
 * them atomically; the matching thread receives shared immutable snapshots.
 * GPU target construction is intentionally outside this class.
 */
class LocalMapManager
{
public:
  explicit LocalMapManager(const LocalMapManagerConfig &config);
  ~LocalMapManager();

  /// @brief 加载 PCD → 全局降采样 → 构建网格索引
  bool initialize();
  /// Exact reason of the most recent initialize() failure (empty on success).
  const std::string & getLastInitializationError() const noexcept
  {
    return last_initialization_error_;
  }

  /// @brief 启动后台工作线程
  void start();

  /// @brief 停止后台工作线程
  void stop();
  /// Wake pose/snapshot waiters without joining the map worker.
  void requestStop();

  /// @brief 提交最新位姿
  void submitPose(const LmmGlobalPose &pose);

  /// @brief 获取当前活跃的地图快照（线程安全，由匹配线程调用）
  LocalMapSnapshot::ConstPtr getActiveSnapshot() const;
  LocalMapSnapshot::ConstPtr waitForFirstSnapshot(std::chrono::milliseconds timeout);

  /** Immutable output of the single production global downsample. */
  LmmPointCloudConstPtr getGlobalDownsampledCloud() const;
  std::size_t getGlobalRawPointCount() const noexcept {return global_raw_point_count_;}

private:
  void workerLoop();

  /// @brief 判断是否需要更新局部地图（位移超过阈值）
  bool shouldUpdateLocalMap(const LmmGlobalPose &pose, const LocalMapSnapshot::ConstPtr &snapshot) const;

  BoxRegion computeLocalBox(const Eigen::Vector3d &pos) const;
  CylinderRegion computeLocalCylinder(const Eigen::Vector3d &pos) const;

  /// @brief 根据位姿构建新的地图快照
  std::shared_ptr<LocalMapSnapshot> buildSnapshotFromPose(const LmmGlobalPose &pose,
                                                           const LocalMapSnapshot::ConstPtr &prev_snapshot);

  /// @brief 全局降采样（仅在 initialize 时调用）
  LmmPointCloudPtr downsampleCloud(const LmmPointCloudPtr &input) const;

private:
  LocalMapManagerConfig config_;
  SparseGridMapStorage storage_;
  LmmPointCloudConstPtr global_downsampled_cloud_;
  std::size_t global_raw_point_count_ = 0;
  std::string last_initialization_error_;

  mutable std::shared_mutex snapshot_mutex_;
  LocalMapSnapshot::ConstPtr active_snapshot_;
  std::condition_variable_any snapshot_cv_;
  bool snapshot_wait_stopped_ = false;

  std::thread worker_thread_;
  bool running_ = false;
  bool stop_requested_ = false;

  mutable std::mutex pose_mutex_;
  std::condition_variable pose_cv_;
  LmmGlobalPose latest_pose_;
  bool has_pending_pose_ = false;
  uint64_t pose_seq_ = 0;

  uint64_t next_snapshot_version_ = 1;

};

}  // namespace a2rl_lidar_ndt
