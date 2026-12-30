#pragma once
#include "eskf_localizer/kalman_filter/eskf_filter.hpp"
#include <Eigen/Core>
#include <cmath>
#include <cstdint>
#include <stdexcept>

namespace eskf_localizer {
// Header-time policy; retain this state inside each delayed replay snapshot.
struct LowSpeedGate
{
  using Time = int64_t;
  uint64_t applied = 0;
  Time velocity = 0, side = 0, imu = 0, ready = 0, last = 0;
  Time lateral_release = 0;
  double lateral_force_reference = 0.;

  bool priorDue(Time t) const
  {
    constexpr Time cadence = 47500000;
    constexpr Time release_duration = 1000000000;
    return directionalActive(t) && t - last >= cadence &&
           (!lateral_release || t - lateral_release >= release_duration + cadence);
  }

  double speed = 1e6, slip = 0;

  // Preserve existing diagnostic codes.
  enum Reason
  {
    Stale = 0,
    Conflict = 3,
    Waiting = 4,
    Enabled = 5
  } reason = Stale;

  static bool fresh(Time now, Time then, Time life)
  {
    return then > 0 && now >= then && now - then <= life;
  }

  void longitudinal(Time t, double vx)
  {
    velocity = t;
    speed = std::abs(vx);
  }

  void lateral(Time t, double vy)
  {
    double alpha = fresh(t, side, 50000000) ? 1 - std::exp(-(t - side) * 1e-9 / .15) : 1.;
    slip += alpha * (vy - slip);
    side = t;
  }

  // Directional rolling permits fresh lateral measurements and reverse motion.
  void
  directionalTick(Time t, double yawRate, double vy = 0., double ay = 0., bool transient = false)
  {
    // Release for one second so a slow ramp can accumulate inertial evidence.
    if (transient && directionalActive(imu)) {
      lateral_release = t;
    }
    bool on = ready && t - ready >= 250000000;
    bool good = !transient && fresh(t, imu, 25000000) && fresh(t, velocity, 100000000) &&
                speed < (on ? 8. : 7.) && std::abs(yawRate) < (on ? .14 : .09) &&
                std::abs(vy) < .04 && std::abs(ay) < .20 &&
                (!fresh(t, side, 100000000) || std::abs(slip) < .02);
    imu = t;
    if (!good) {
      ready = 0;
      reason = Conflict;
      return;
    }
    if (!ready) {
      ready = t;
    }
    reason = on ? Enabled : Waiting;
  }

  bool directionalActive(Time t) const
  {
    return reason == Enabled && fresh(t, imu, 25000000) && fresh(t, velocity, 100000000);
  }
};

inline LinearizedObservation rearConstraint(const EskfState& x,
                                            const Eigen::Vector3d& w,
                                            const Eigen::Vector3d& imuInBase,
                                            double stddev)
{
  if (!std::isfinite(stddev) || stddev < .02 || stddev > 1.) {
    throw std::invalid_argument("NHC stddev outside [0.02,1] m/s");
  }
  const Eigen::Vector3d v = x.R.transpose() * x.v;
  LinearizedObservation o;
  o.source = "NHC";
  o.nis_limit = 10.827566;
  o.residual = Eigen::VectorXd::Constant(1, -(v - (w - x.bg).cross(imuInBase)).y());
  o.H = Eigen::MatrixXd::Zero(1, 15);
  o.H.block<1, 3>(0, 3) = x.R.transpose().row(1);
  o.H.block<1, 3>(0, 6) = skew(v).row(1);
  o.H.block<1, 3>(0, 9) = -skew(imuInBase).row(1);
  o.R = Eigen::MatrixXd::Constant(1, 1, stddev * stddev);
  return o;
}
} // namespace eskf_localizer
