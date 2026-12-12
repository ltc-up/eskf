#pragma once

#include "lidar_ndt/local_map_manager.h"
#include "lidar_ndt/ndt_registration.h"

#include <Eigen/Geometry>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <fstream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

namespace a2rl_lidar_ndt
{

/** Default-off, bounded asynchronous capture of scan/map inputs around abnormal matches. */
class ResearchSnapshotCapture
{
public:
  struct Frame
  {
    std::unique_ptr<sensor_msgs::msg::PointCloud2> scan;
    LmmPointCloudConstPtr source;
    LocalMapSnapshot::ConstPtr map;
    RegistrationActiveRegion active_region;
    Eigen::Isometry3f seed = Eigen::Isometry3f::Identity();
    Eigen::Isometry3f matched_pose = Eigen::Isometry3f::Identity();
    std::uint64_t frame_id = 0;
    std::int64_t stamp_ns = 0;
    std::int64_t seed_stamp_ns = 0;
    std::int64_t seed_receipt_wall_ns = 0;
    std::int64_t match_finished_wall_ns = 0;
    bool valid = false;
    bool converged = false;
    double translation_correction_m = 0.0;
    double rotation_correction_rad = 0.0;
  };

  ResearchSnapshotCapture() = default;
  ~ResearchSnapshotCapture();
  ResearchSnapshotCapture(const ResearchSnapshotCapture &) = delete;
  ResearchSnapshotCapture & operator=(const ResearchSnapshotCapture &) = delete;

  void start(
    bool enabled, const std::string & directory,
    double translation_trigger_m = 1.0, double rotation_trigger_rad = 0.0523598776,
    double pretrigger_s = 10.0, double posttrigger_s = 5.0,
    const std::string & selected_header_windows = "");
  void offer(Frame frame);
  void stop();
  bool enabled() const {return enabled_;}
  std::uint64_t dropped() const {return dropped_.load();}

private:
  struct QueuedFrame
  {
    std::uint64_t event_id = 0;
    bool trigger = false;
    std::string reason;
    Frame frame;
  };

  bool isTrigger(const Frame & frame, std::string & reason) const;
  void enqueueLocked(QueuedFrame frame);
  void writerLoop();
  void writeFrame(QueuedFrame & queued);

  bool enabled_ = false;
  bool stopping_ = false;
  std::string directory_;
  std::vector<std::pair<std::int64_t, std::int64_t>> selected_header_windows_;
  double translation_trigger_m_ = 1.0;
  double rotation_trigger_rad_ = 0.0523598776;
  std::int64_t pretrigger_ns_ = 10'000'000'000LL;
  std::int64_t posttrigger_ns_ = 5'000'000'000LL;
  bool event_active_ = false;
  std::int64_t event_until_ns_ = 0;
  std::uint64_t next_event_id_ = 0;
  std::deque<Frame> pretrigger_ring_;
  std::deque<QueuedFrame> queue_;
  std::unordered_map<std::uint64_t, std::uint64_t> map_hashes_;
  std::ofstream event_index_;
  std::mutex mutex_;
  std::condition_variable cv_;
  std::thread worker_;
  std::atomic<std::uint64_t> dropped_{0};
};

}  // namespace a2rl_lidar_ndt
