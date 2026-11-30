#pragma once

// Isolated I7-F candidates. None of these types is linked into eskf_core.
#include <cstdint>
#include <map>
#include <vector>

#include "eskf_localizer/kalman_filter/imu_propagation.hpp"
#include "eskf_localizer/kalman_filter/eskf_filter.hpp"
#include "eskf_localizer/measurements/lidar_pose.hpp"
#include "eskf_localizer/measurements/optical_velocity.hpp"
#include "eskf_localizer/measurements/wheel_velocity.hpp"

namespace i7f {
using namespace eskf_localizer;

struct PoseFactor {
  uint64_t id = 0;
  int64_t header_ns = 0;
  LidarPoseMeasurement z;
  int shares = 0;
  int released = 0;
  bool accepted = false;
  double gate_nis = 0.;
};

struct Cost {
  uint64_t propagate_ns = 0;
  uint64_t update_ns = 0;
  uint64_t replay_ns = 0;
  uint64_t replay_events = 0;
  uint64_t operations = 0;
  size_t peak_covariance_bytes = 0;
  size_t peak_snapshot_bytes = 0;
  std::vector<uint64_t> propagate_samples_ns;
  std::vector<uint64_t> update_samples_ns;
  std::vector<uint64_t> replay_samples_ns;
};

// E: one full 15D clone for every retained Header, with all cross blocks.
class CloneCandidate {
public:
  CloneCandidate(Estimate initial, ImuNoise noise, Eigen::Vector3d imu_in_base,
      Eigen::Vector3d optical_in_imu = Eigen::Vector3d::Zero(),
      Eigen::Matrix3d R_imu_optical = Eigen::Matrix3d::Identity());
  bool advance(const ImuSample& held, int64_t next_ns);
  bool updateWheel(const ImuSample& current_imu, const WheelVelocityMeasurement& z);
  bool updateOptical(const ImuSample& current_imu, const OpticalVelocityMeasurement& z);
  bool schedule(const PoseFactor& factor);
  bool release(uint64_t id);
  bool pruneBefore(int64_t stamp_ns);
  bool malformedShareRejectedForTest(uint64_t id);
  bool at(int64_t stamp_ns, Estimate& out) const;
  Estimate current() const;
  const Cost& cost() const { return cost_; }
  const std::map<uint64_t, PoseFactor>& factors() const { return factors_; }
  size_t clones() const { return states_.size(); }
  const Eigen::MatrixXd& jointCovariance() const { return P_; }
private:
  bool updateBlock(size_t index, const LinearizedObservation& o);
  int indexOf(int64_t stamp_ns) const;
  std::vector<EskfState> states_;
  Eigen::MatrixXd P_;
  ImuNoise noise_;
  LidarPoseObservation lidar_;
  WheelVelocityObservation wheel_;
  OpticalVelocityObservation optical_;
  std::map<uint64_t, PoseFactor> factors_;
  Cost cost_;
};

// F: each released share is kept at its original Header and deterministically
// replays the suffix from a committed checkpoint. A physical ID is gated once.
class ReplayCandidate {
public:
  ReplayCandidate(Estimate initial, ImuNoise noise, Eigen::Vector3d imu_in_base,
      Eigen::Vector3d optical_in_imu = Eigen::Vector3d::Zero(),
      Eigen::Matrix3d R_imu_optical = Eigen::Matrix3d::Identity(),
      ImuSample held = ImuSample{});
  bool advance(const ImuSample& held, const ImuSample& current);
  bool updateWheel(const WheelVelocityMeasurement& z);
  bool updateOptical(const OpticalVelocityMeasurement& z);
  bool schedule(const PoseFactor& factor);
  bool release(uint64_t id);
  bool pruneBefore(int64_t stamp_ns);
  bool malformedShareRejectedForTest(uint64_t id);
  bool at(int64_t stamp_ns, Estimate& out) const;
  Estimate current() const { return history_.empty() ? base_ : history_.back(); }
  const Cost& cost() const { return cost_; }
  const std::map<uint64_t, PoseFactor>& factors() const { return factors_; }
  size_t snapshots() const { return history_.size() + 1; }
private:
  struct Tick {
    int64_t stamp_ns = 0;
    bool imu_update = false;
    ImuSample current;
    std::vector<WheelVelocityMeasurement> wheel;
    std::vector<OpticalVelocityMeasurement> optical;
  };
  bool rebuild(std::vector<Estimate>& output, uint64_t* events) const;
  bool rebuildFrom(size_t index, uint64_t* events = nullptr);
  bool ensureTick(int64_t stamp_ns, size_t& index, bool& inserted);
  void removeTick(size_t index);
  ImuSample heldAt(size_t index) const;
  int indexOf(int64_t stamp_ns) const;
  Estimate base_;
  std::vector<Tick> ticks_;
  std::vector<Estimate> history_;
  ImuSample base_imu_;
  ImuNoise noise_;
  LidarPoseObservation lidar_;
  WheelVelocityObservation wheel_;
  OpticalVelocityObservation optical_;
  std::map<uint64_t, PoseFactor> factors_;
  Cost cost_;
};
} // namespace i7f
