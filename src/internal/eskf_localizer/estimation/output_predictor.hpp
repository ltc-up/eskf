#pragma once

#include <deque>

#include "eskf_localizer/kalman_filter/imu_propagation.hpp"

namespace eskf_localizer {

/** IMU driven output observer. It never changes the ESKF or its replay history. */
class OutputPredictor
{
public:
  enum class FeedbackMode
  {
    IndependentFirstOrder,
    CoupledCritical
  };

  struct TrackingError
  {
    double position_m = 0.0;
    double velocity_m_s = 0.0;
    double attitude_rad = 0.0;
    double correction_position_m = 0.0;
    double correction_attitude_rad = 0.0;
  };

  explicit OutputPredictor(const ImuNoise& noise,
                           double feedback_tau_s = 0.20,
                           FeedbackMode mode = FeedbackMode::IndependentFirstOrder)
      : noise_(noise), feedback_tau_s_(feedback_tau_s), feedback_mode_(mode)
  {
  }

  void reset(const Estimate& posterior, const ImuSample& imu);
  bool advance(const ImuSample& imu, const Estimate& aligned_posterior);
  bool at(int64_t stamp_ns, Estimate& output, ImuSample& held) const;
  /** Recompute one aligned output interval using a final same-Header posterior. */
  bool correctedAt(int64_t stamp_ns,
                   const Estimate& aligned_posterior,
                   Estimate& output,
                   ImuSample& held);

  /** Skip expired grid slots. Delayed feedback requires a strictly earlier snapshot. */
  int64_t reachableSlot(int64_t next, int64_t period_ns, bool delayed) const
  {
    if (history_.empty() || period_ns <= 0) {
      return next;
    }
    const int64_t oldest = history_.front().estimate.x.stamp_ns;
    if (next > oldest || (next == oldest && !delayed)) {
      return next;
    }
    const int64_t gap = oldest - next;
    return oldest - gap % period_ns + ((delayed || gap % period_ns != 0) ? period_ns : 0);
  }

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
    Eigen::Vector3d attitude_error = Eigen::Vector3d::Zero();
    Eigen::Vector3d attitude_error_rate = Eigen::Vector3d::Zero();
  };

  ImuNoise noise_;
  double feedback_tau_s_;
  FeedbackMode feedback_mode_;
  std::deque<Snapshot> history_;
  TrackingError error_;
  static constexpr int64_t kMaximumGapNs = 50000000LL;
  static constexpr int64_t kHistoryNs = 2000000000LL;
};

} // namespace eskf_localizer
