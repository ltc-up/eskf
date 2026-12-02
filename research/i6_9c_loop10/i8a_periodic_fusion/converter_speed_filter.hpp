#pragma once

#include <algorithm>
#include <cmath>
#include <Eigen/Dense>
#include <cstdint>

namespace eskf_localizer::i8b2 {

/**
 * Offline Converter-style velocity_sensor_filter candidate.
 *
 * Time is represented in the original Header's nanoseconds. The filter state
 * is [velocity, acceleration, jerk], with sigma_a=1 and sigma_r=0.01.
 * Unlike legacy C++ integer expressions (1/20, 1/8, ...), Q below uses the
 * full integrated continuous-noise coefficients. I8-B3 documents this existing
 * candidate/reference difference; do not claim bit-identical Converter replay.
 * A query only predicts a copy of the
 * state to the requested time. A gap >1s clears the initialized flag, as the
 * original get_velocity() does; reinitialization intentionally leaves P as-is.
 */
class ConverterSpeedFilter
{
public:
  struct Sample
  {
    double velocity = 0.0;
    double variance = 1.0;
    bool initialized = false;
    int64_t measurement_stamp_ns = 0;
    double query_age_s = 0.0;
  };

  ConverterSpeedFilter() = default;

  void push(int64_t stamp_ns, double velocity)
  {
    if (!initialized_) {
      last_stamp_ns_ = stamp_ns;
      last_velocity_ = velocity;
      state_.setZero();
      state_[0] = velocity;
      initialized_ = true;
      return;
    }

    const double dt = static_cast<double>(stamp_ns - last_stamp_ns_) * 1e-9;
    Eigen::Matrix3d A;
    A << 1.0, dt, 0.5 * dt * dt,
         0.0, 1.0, dt,
         0.0, 0.0, 1.0;
    Eigen::Matrix3d Q;
    Q << std::pow(dt, 5) / 20.0, std::pow(dt, 4) / 8.0, std::pow(dt, 3) / 6.0,
         std::pow(dt, 4) / 8.0, std::pow(dt, 3) / 3.0, std::pow(dt, 2) / 2.0,
         std::pow(dt, 3) / 6.0, std::pow(dt, 2) / 2.0, dt;
    state_ = A * state_;
    covariance_ = A * covariance_ * A.transpose() + Q;

    Eigen::Matrix<double, 1, 3> H;
    H << 1.0, 0.0, 0.0;
    const Eigen::Vector3d K = covariance_ * H.transpose() /
        (H * covariance_ * H.transpose() + kSigmaR * kSigmaR);
    state_ += K * (velocity - state_[0]);
    covariance_ = (Eigen::Matrix3d::Identity() - K * H) * covariance_;
    last_stamp_ns_ = stamp_ns;
    last_velocity_ = velocity;
  }

  /** Match get_velocity(t): on >1s age, clear initialization and return zero. */
  Sample query(int64_t stamp_ns)
  {
    Sample out;
    out.measurement_stamp_ns = last_stamp_ns_;
    if (!initialized_) return out;
    const double dt = static_cast<double>(stamp_ns - last_stamp_ns_) * 1e-9;
    out.query_age_s = dt;
    if (dt > kGapSeconds) {
      initialized_ = false;
      return out;
    }
    Eigen::Matrix3d A;
    A << 1.0, dt, 0.5 * dt * dt,
         0.0, 1.0, dt,
         0.0, 0.0, 1.0;
    out.velocity = state_[0] + state_[1] * dt + 0.5 * state_[2] * dt * dt;
    out.variance = std::max(0.0, (A * covariance_ * A.transpose())(0, 0));
    out.initialized = true;
    return out;
  }

  /** Non-mutating forecast used only to report the distinction in time bases. */
  Sample predictAt(int64_t stamp_ns) const
  {
    Sample out;
    out.measurement_stamp_ns = last_stamp_ns_;
    if (!initialized_) return out;
    const double dt = static_cast<double>(stamp_ns - last_stamp_ns_) * 1e-9;
    out.query_age_s = dt;
    if (dt > kGapSeconds) return out;
    Eigen::Matrix3d A;
    A << 1.0, dt, 0.5 * dt * dt,
         0.0, 1.0, dt,
         0.0, 0.0, 1.0;
    out.velocity = state_[0] + state_[1] * dt + 0.5 * state_[2] * dt * dt;
    out.variance = std::max(0.0, (A * covariance_ * A.transpose())(0, 0));
    out.initialized = true;
    return out;
  }

  Sample atMeasurementTime() const
  {
    Sample out;
    out.measurement_stamp_ns = last_stamp_ns_;
    out.initialized = initialized_;
    out.velocity = state_[0];
    out.variance = std::max(0.0, covariance_(0, 0));
    return out;
  }

  bool initialized() const { return initialized_; }
  int64_t measurementStampNs() const { return last_stamp_ns_; }
  const Eigen::Vector3d& state() const { return state_; }
  const Eigen::Matrix3d& covariance() const { return covariance_; }

private:
  static constexpr double kSigmaR = 0.01;
  static constexpr double kGapSeconds = 1.0;
  bool initialized_ = false;
  int64_t last_stamp_ns_ = 0;
  double last_velocity_ = 0.0;
  Eigen::Vector3d state_ = Eigen::Vector3d::Zero();
  Eigen::Matrix3d covariance_ = Eigen::Matrix3d::Identity();
};

} // namespace eskf_localizer::i8b2
