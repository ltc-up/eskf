#include "lidar_ndt/research_snapshot_capture.h"

#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/serialization.hpp>

#include <cmath>
#include <cstring>
#include <filesystem>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace a2rl_lidar_ndt
{
namespace
{
std::string eventDirectory(const std::string & root, const std::uint64_t id)
{
  std::ostringstream path;
  path << root << "/event_" << std::setw(4) << std::setfill('0') << id;
  return path.str();
}

std::uint64_t cloudHash(const LmmPointCloud & cloud)
{
  std::uint64_t hash = 1469598103934665603ULL;
  const auto mix = [&hash](const float value) {
      std::uint32_t bits = 0;
      std::memcpy(&bits, &value, sizeof(bits));
      for (int i = 0; i < 4; ++i) {
        hash ^= static_cast<std::uint8_t>((bits >> (i * 8)) & 0xffU);
        hash *= 1099511628211ULL;
      }
    };
  for (const auto & point : cloud.points) {
    mix(point.x); mix(point.y); mix(point.z); mix(point.intensity);
  }
  return hash;
}
}  // namespace

ResearchSnapshotCapture::~ResearchSnapshotCapture()
{
  stop();
}

void ResearchSnapshotCapture::start(
  const bool enabled, const std::string & directory, const double translation_trigger_m,
  const double rotation_trigger_rad, const double pretrigger_s, const double posttrigger_s,
  const std::string & selected_header_windows)
{
  if (!enabled) {return;}
  if (directory.empty() || !std::isfinite(translation_trigger_m) || translation_trigger_m <= 0.0 ||
    !std::isfinite(rotation_trigger_rad) || rotation_trigger_rad <= 0.0 ||
    !std::isfinite(pretrigger_s) || pretrigger_s < 0.0 ||
    !std::isfinite(posttrigger_s) || posttrigger_s < 0.0)
  {
    throw std::invalid_argument("invalid research snapshot capture configuration");
  }
  directory_ = directory;
  translation_trigger_m_ = translation_trigger_m;
  rotation_trigger_rad_ = rotation_trigger_rad;
  pretrigger_ns_ = static_cast<std::int64_t>(pretrigger_s * 1.0e9);
  posttrigger_ns_ = static_cast<std::int64_t>(posttrigger_s * 1.0e9);
  if (!selected_header_windows.empty()) {
    std::istringstream windows(selected_header_windows);
    std::string token;
    while (std::getline(windows, token, ',')) {
      const auto colon = token.find(':');
      if (colon == std::string::npos) {
        throw std::invalid_argument("invalid research capture window");
      }
      const auto lo = std::stoll(token.substr(0, colon));
      const auto hi = std::stoll(token.substr(colon + 1));
      if (lo >= hi) {throw std::invalid_argument("empty research capture window");}
      selected_header_windows_.emplace_back(lo, hi);
    }
  }
  std::filesystem::create_directories(directory_);
  enabled_ = true;
  worker_ = std::thread(&ResearchSnapshotCapture::writerLoop, this);
}

bool ResearchSnapshotCapture::isTrigger(const Frame & frame, std::string & reason) const
{
  if (!frame.valid || !frame.converged) {
    reason = "invalid_or_not_converged";
    return true;
  }
  if (frame.translation_correction_m > translation_trigger_m_) {
    reason = "seed_translation_correction";
    return true;
  }
  if (frame.rotation_correction_rad > rotation_trigger_rad_) {
    reason = "seed_rotation_correction";
    return true;
  }
  return false;
}

void ResearchSnapshotCapture::enqueueLocked(QueuedFrame frame)
{
  constexpr std::size_t kMaximumQueuedFrames = 512;
  if (queue_.size() >= kMaximumQueuedFrames) {
    ++dropped_;
    return;
  }
  queue_.emplace_back(std::move(frame));
}

void ResearchSnapshotCapture::offer(Frame frame)
{
  if (!enabled_ || !frame.scan || !frame.map) {return;}
  if (!selected_header_windows_.empty()) {
    bool selected = false;
    for (const auto & window : selected_header_windows_) {
      selected |= frame.stamp_ns >= window.first && frame.stamp_ns <= window.second;
    }
    if (!selected) {return;}
  }
  std::string trigger_reason;
  const bool trigger = isTrigger(frame, trigger_reason);
  std::lock_guard<std::mutex> lock(mutex_);

  if (event_active_ && frame.stamp_ns > event_until_ns_) {event_active_ = false;}
  if (!event_active_ && trigger) {
    event_active_ = true;
    event_until_ns_ = frame.stamp_ns + posttrigger_ns_;
    ++next_event_id_;
    while (!pretrigger_ring_.empty()) {
      auto previous = std::move(pretrigger_ring_.front());
      pretrigger_ring_.pop_front();
      enqueueLocked(QueuedFrame{next_event_id_, false, "pretrigger", std::move(previous)});
    }
  }
  if (event_active_) {
    if (trigger) {event_until_ns_ = frame.stamp_ns + posttrigger_ns_;}
    enqueueLocked(QueuedFrame{
      next_event_id_, trigger, trigger ? trigger_reason : "posttrigger", std::move(frame)});
    cv_.notify_one();
    return;
  }

  pretrigger_ring_.emplace_back(std::move(frame));
  const auto newest = pretrigger_ring_.back().stamp_ns;
  while (!pretrigger_ring_.empty() && newest - pretrigger_ring_.front().stamp_ns > pretrigger_ns_) {
    pretrigger_ring_.pop_front();
  }
}

void ResearchSnapshotCapture::stop()
{
  if (!enabled_) {return;}
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stopping_ = true;
  }
  cv_.notify_all();
  if (worker_.joinable()) {worker_.join();}
  enabled_ = false;
  std::ofstream status(directory_ + "/capture_status.txt", std::ios::out | std::ios::trunc);
  status << "dropped_frames=" << dropped_.load() << '\n';
}

void ResearchSnapshotCapture::writerLoop()
{
  for (;;) {
    QueuedFrame queued;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      cv_.wait(lock, [this] {return stopping_ || !queue_.empty();});
      if (queue_.empty() && stopping_) {break;}
      queued = std::move(queue_.front());
      queue_.pop_front();
    }
    try {writeFrame(queued);} catch (...) {++dropped_;}
  }
  if (event_index_.is_open()) {event_index_.flush(); event_index_.close();}
}

void ResearchSnapshotCapture::writeFrame(QueuedFrame & queued)
{
  const auto folder = eventDirectory(directory_, queued.event_id);
  std::filesystem::create_directories(folder);
  if (!event_index_.is_open()) {
    event_index_.open(directory_ + "/capture_index.csv", std::ios::out | std::ios::app);
    event_index_ << std::setprecision(17);
    if (event_index_.tellp() == 0) {
      event_index_ << "event_id,physical_frame_id,header_ns,ros_frame_id,seed_header_ns,seed_x,seed_y,seed_z,"
        "seed_qx,seed_qy,seed_qz,seed_qw,match_x,match_y,match_z,match_qx,match_qy,match_qz,match_qw,"
        "valid,converged,translation_correction_m,rotation_correction_rad,trigger,reason,map_version,"
        "map_header_ns,map_points,map_hash_fnv64,map_center_x,map_center_y,map_center_z,active_shape,"
        "active_min_x,active_min_y,active_min_z,active_max_x,active_max_y,active_max_z,active_radius,scan_file,map_file,source_file,source_points,source_hash_fnv64,seed_receipt_wall_ns,match_finished_wall_ns\n";
    }
  }

  const auto & f = queued.frame;
  const auto map_file = folder + "/roi_v" + std::to_string(f.map->version) + ".pcd";
  auto hash_it = map_hashes_.find(f.map->version);
  if (hash_it == map_hashes_.end()) {
    hash_it = map_hashes_.emplace(f.map->version, cloudHash(*f.map->cloud)).first;
  }
  const auto map_hash = hash_it->second;
  if (!std::filesystem::exists(map_file) &&
    pcl::io::savePCDFileBinary(map_file, *f.map->cloud) != 0)
  {
    throw std::runtime_error("cannot save map snapshot PCD");
  }

  const auto scan_file = folder + "/scan_" + std::to_string(f.frame_id) + ".cdr";
  rclcpp::Serialization<sensor_msgs::msg::PointCloud2> serializer;
  rclcpp::SerializedMessage serialized;
  serializer.serialize_message(f.scan.get(), &serialized);
  const auto & buffer = serialized.get_rcl_serialized_message();
  std::ofstream scan_out(scan_file, std::ios::binary | std::ios::trunc);
  scan_out.write(reinterpret_cast<const char *>(buffer.buffer),
    static_cast<std::streamsize>(buffer.buffer_length));
  if (!scan_out) {throw std::runtime_error("cannot save serialized scan");}
  const auto source_file = folder + "/source_" + std::to_string(f.frame_id) + ".pcd";
  if (!f.source || pcl::io::savePCDFileBinary(source_file, *f.source) != 0) {
    throw std::runtime_error("cannot save preprocessed source PCD");
  }

  const Eigen::Quaternionf seed_q(f.seed.rotation());
  const Eigen::Quaternionf match_q(f.matched_pose.rotation());
  const auto & a = f.active_region;
  event_index_ << queued.event_id << ',' << f.frame_id << ',' << f.stamp_ns << ','
    << f.scan->header.frame_id << ',' << f.seed_stamp_ns << ','
    << f.seed.translation().x() << ',' << f.seed.translation().y() << ',' << f.seed.translation().z() << ','
    << seed_q.x() << ',' << seed_q.y() << ',' << seed_q.z() << ',' << seed_q.w() << ','
    << f.matched_pose.translation().x() << ',' << f.matched_pose.translation().y() << ','
    << f.matched_pose.translation().z() << ',' << match_q.x() << ',' << match_q.y() << ','
    << match_q.z() << ',' << match_q.w() << ',' << f.valid << ',' << f.converged << ','
    << f.translation_correction_m << ',' << f.rotation_correction_rad << ',' << queued.trigger << ','
    << queued.reason << ',' << f.map->version << ','
    << static_cast<std::int64_t>(f.map->pose_stamp_sec * 1.0e9) << ',' << f.map->cloud->size() << ','
    << map_hash << ',' << f.map->center.x() << ',' << f.map->center.y() << ',' << f.map->center.z() << ','
    << static_cast<int>(a.shape) << ',' << a.minimum.x() << ',' << a.minimum.y() << ','
    << a.minimum.z() << ',' << a.maximum.x() << ',' << a.maximum.y() << ',' << a.maximum.z() << ','
    << a.radius << ',' << scan_file << ',' << map_file << ',' << source_file << ','
    << f.source->size() << ',' << cloudHash(*f.source) << ','
    << f.seed_receipt_wall_ns << ',' << f.match_finished_wall_ns << '\n';
}

}  // namespace a2rl_lidar_ndt
