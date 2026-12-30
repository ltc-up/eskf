#pragma once

#include <deque>
#include <optional>
#include "eskf_localizer/estimation/rear_tracker.hpp"

#include "eskf_localizer/kalman_filter/imu_propagation.hpp"

namespace eskf_localizer {

/** IMU driven output observer. It never changes the ESKF or its replay history. */
class OutputPredictor
{
public:
  struct TrackingError
  {
    double position_m = 0.0;
    double velocity_m_s = 0.0;
    double attitude_rad = 0.0;
    double correction_position_m = 0.0;
    double correction_attitude_rad = 0.0;
  };

  explicit OutputPredictor(const ImuNoise& noise, double feedback_tau_s = 0.20)
      : noise_(noise), feedback_tau_s_(feedback_tau_s)
  {
  }

  void reset(const Estimate& posterior, const ImuSample& imu);
  bool advance(const ImuSample& imu, const Estimate& aligned_posterior);
  bool at(int64_t stamp_ns, Estimate& output, ImuSample& held) const;

  bool ready() const
  {
    return !history_.empty();
  }

  TrackingError error() const
  {
    return error_;
  }

private:
  struct Snapshot
  {
    Estimate estimate;
    ImuSample held;
  };

  ImuNoise noise_;
  double feedback_tau_s_;
  std::deque<Snapshot> history_;
  TrackingError error_;
  static constexpr int64_t kMaximumGapNs = 50000000LL;
  static constexpr int64_t kHistoryNs = 2000000000LL;
};

/** Owns D's rear-axle output state; never updates the filter or Seed. */
class ContinuousRearOutput
{
public:
  explicit ContinuousRearOutput(const Eigen::Vector3d& imu_in_base) : imu_in_base_(imu_in_base)
  {
  }

  struct Update
  {
    int64_t stamp_ns = 0;
    std::optional<RearTracker::Status> status;
    double residual = -1.;
    bool track_attempt = false;
    std::optional<Estimate> estimate;
    ImuSample held;
  };
  enum class Delivery
  {
    Ok,
    Rewind,
    Timeout
  };

  Update advance(const ImuSample& imu,
                 const Estimate* aligned,
                 const Estimate* formal,
                 int64_t pose_epoch,
                 bool switched,
                 bool active);

  void recordStatus(RearTracker::Status status, bool stale)
  {
    if (!stale) {
      tracker_.status = status;
    }
    if (status == RearTracker::Inactive) {
      begin_ = true;
    }
  }

  const Eigen::Vector2d& correction() const
  {
    return tracker_.correction;
  }

  void noteTrackAttempt(int64_t receive_ns)
  {
    input_ns_ = receive_ns;
  }

  Delivery delivery(int64_t now_ns) const;

private:
  Update
  track(const ImuSample& imu, const Estimate& formal, const Estimate& aligned, bool switched);
  Eigen::Vector3d imu_in_base_;
  OutputPredictor predictor_{ImuNoise{}, .02};
  RearTracker tracker_;
  bool begin_ = true;
  int64_t input_ns_ = 0, last_imu_ns_ = 0, pose_epoch_ns_ = 0;
};

} // namespace eskf_localizer
