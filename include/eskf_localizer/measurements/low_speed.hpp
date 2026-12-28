#pragma once
#include "eskf_localizer/kalman_filter/eskf_filter.hpp"
#include <Eigen/Core>
#include <cmath>
#include <cstdint>
#include <stdexcept>
namespace eskf_localizer {
// Header-time policy; retain this state inside each delayed replay snapshot.
struct LowSpeedGate {
  using Time = int64_t;
  uint64_t applied = 0;
  Time lidar = 0, anchor = 0, velocity = 0, side = 0, imu = 0, ready = 0, last = 0, span = 0;
  Time lateral_release = 0;
  double lateral_force_reference = 0.;
  bool priorDue(Time t) const {
    constexpr Time cadence = 47500000;
    constexpr Time release_duration = 1000000000;
    return directionalActive(t) && t - last >= cadence &&
           (!lateral_release || t - lateral_release >= release_duration + cadence);
  }
  Eigen::Vector2d start = Eigen::Vector2d::Zero();
  double translation = 1e6, speed = 1e6, slip = 0;
  enum Reason { Stale, MovingFast, Turn, Conflict, Waiting, Enabled } reason = Stale;
  static bool fresh(Time now, Time then, Time life) { return then > 0 && now >= then && now - then <= life; }
  void scan(Time t, const Eigen::Vector2d &p) {
    if (!fresh(t, lidar, 150000000)) {
      anchor = t;
      start = p;
      span = 0;
      translation = 1e6;
    }
    if (t - anchor >= 350000000) {
      translation = (p - start).norm() / ((t - anchor) * 1e-9);
      span = t;
      anchor = t;
      start = p;
    }
    lidar = t;
  }
  void longitudinal(Time t, double vx) {
    velocity = t;
    speed = std::abs(vx);
  }
  void lateral(Time t, double vy) {
    double alpha = fresh(t, side, 50000000) ? 1 - std::exp(-(t - side) * 1e-9 / .15) : 1.;
    slip += alpha * (vy - slip);
    side = t;
  }
  // Independent of delayed scan arrivals. A fresh lateral measurement owns vy.
  void vehicleTick(Time t, double yawRate) {
    const bool gap = !fresh(t, imu, 25000000);
    imu = t;
    const bool on = ready && t - ready >= 250000000;
    if (gap || !fresh(t, velocity, 60000000))
      reason = Stale;
    else if (speed > (on ? 8. : 7.))
      reason = MovingFast;
    else if (std::abs(yawRate) > (on ? .14 : .09))
      reason = Turn;
    else if (fresh(t, side, 100000000))
      reason = Conflict;
    else {
      if (!ready) ready = t;
      reason = on ? Enabled : Waiting;
      return;
    }
    ready = 0;
  }
  // Directional rolling permits fresh lateral measurements and reverse motion.
  void directionalTick(Time t, double yawRate, double vy = 0., double ay = 0., bool transient = false) {
    // Release for one second so a slow ramp can accumulate inertial evidence.
    if (transient && directionalActive(imu)) lateral_release = t;
    bool on = ready && t-ready >= 250000000;
    bool good = !transient && fresh(t, imu, 25000000) && fresh(t, velocity, 100000000) &&
                speed < (on ? 8. : 7.) && std::abs(yawRate) < (on ? .14 : .09) &&
                std::abs(vy) < .04 && std::abs(ay) < .20 &&
                (!fresh(t, side, 100000000) || std::abs(slip) < .02);
    imu=t;
    if (!good) { ready=0; reason=Conflict; return; }
    if (!ready) ready=t;
    reason=on ? Enabled : Waiting;
  }
  bool directionalActive(Time t) const {
    return reason==Enabled && fresh(t,imu,25000000) && fresh(t,velocity,100000000);
  }
  bool vehicleActive(Time t) const {
    return reason == Enabled && fresh(t, imu, 25000000) &&
           fresh(t, velocity, 60000000) && speed <= 8. && !fresh(t, side, 100000000);
  }
  bool tick(Time t, double yawRate, bool independent = false) {
    bool gap = !fresh(t, imu, 25000000);
    imu = t;
    bool on = ready && t - ready >= 250000000;
    if (gap || !fresh(t, velocity, 60000000) ||
        (!independent && (!fresh(t, lidar, 150000000) || !fresh(t, span, 500000000))))
      reason = Stale;
    else if (speed > (on ? 8. : 7.) || (!independent && translation > (on ? 8.5 : 7.5)))
      reason = MovingFast;
    else if (std::abs(yawRate) > (on ? .14 : .09))
      reason = Turn;
    else if ((!independent && std::abs(speed - translation) > 1.5) || (fresh(t, side, 100000000) && std::abs(slip) > .35))
      reason = Conflict;
    else {
      if (!ready)
        ready = t;
      reason = on ? Enabled : Waiting;
      if (on && t - last >= 47500000) {
        last = t;
        return true;
      }
      return false;
    }
    ready = 0;
    return false;
  }
};
inline LinearizedObservation rearConstraint(const EskfState &x, const Eigen::Vector3d &w,
                                            const Eigen::Vector3d &imuInBase, double stddev) {
  if (!std::isfinite(stddev) || stddev < .02 || stddev > 1.)
    throw std::invalid_argument("NHC stddev outside [0.02,1] m/s");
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
