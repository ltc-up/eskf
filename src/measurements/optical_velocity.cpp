#include "eskf_localizer/measurements/optical_velocity.hpp"

namespace eskf_localizer {

/** @brief Require a usable status and finite positive variance for Kistler data. */
bool OpticalVelocityObservation::valid(const OpticalVelocityMeasurement& z) const
{
  return z.status_good && z.xy.allFinite() && z.variance > 0. && std::isfinite(z.variance) &&
         (std::isnan(z.variance_x) || (std::isfinite(z.variance_x) && z.variance_x > 0.)) &&
         (std::isnan(z.variance_y) || (std::isfinite(z.variance_y) && z.variance_y > 0.));
}

/**
 * @brief Linearize Kistler vx/vy at its sensor point with angular-rate lever compensation.
 * @param x IMU-origin state; velocity is map-frame and rotation maps body to map.
 * @param omega Held body angular rate in rad/s at the same replay time.
 * @param z Raw Kistler velocity in m/s with independent-axis selection flags.
 * @return Selected residual rows and Jacobian in `[dp,dv,dtheta,dbg,dba]` order.
 */
LinearizedObservation OpticalVelocityObservation::linearize(
    const EskfState& x, const Eigen::Vector3d& omega, const OpticalVelocityMeasurement& z) const
{
  const Eigen::Vector3d vb = x.R.transpose() * x.v;
  // Predict sensor-plane velocity from IMU-origin body velocity plus angular
  // lever-arm motion, then rotate into the Kistler's two measurement axes.
  const Eigen::Vector2d h = A_ * (vb + (omega - x.bg).cross(lever_));
  const Eigen::Matrix<double, 2, 3> Hv = A_ * x.R.transpose();
  const Eigen::Matrix<double, 2, 3> Htheta = A_ * skew(vb);
  const Eigen::Matrix<double, 2, 3> Hbg = A_ * skew(lever_);
  const int n = static_cast<int>(z.use_x) + static_cast<int>(z.use_y);
  // Kistler vx and vy may be separate events at the same timestamp so the
  // velocity arbiter can keep lateral data while selecting Wheel for vx.
  LinearizedObservation o;
  o.source = "KISTLER";
  o.H = Eigen::MatrixXd::Zero(n, 15);
  o.residual = Eigen::VectorXd::Zero(n);
  for (int i = 0; i < n; ++i) {
    const int axis = z.use_x ? i : 1;
    o.residual[i] = z.xy[axis] - h[axis];
    o.H.block<1, 3>(i, 3) = Hv.row(axis);
    o.H.block<1, 3>(i, 6) = Htheta.row(axis);
    o.H.block<1, 3>(i, 9) = Hbg.row(axis);
  }
  o.R = Eigen::MatrixXd::Zero(n, n);
  for (int i = 0; i < n; ++i) {
    const int axis = z.use_x ? i : 1;
    const double axis_variance = axis == 0 ? z.variance_x : z.variance_y;
    o.R(i, i) = std::isnan(axis_variance) ? z.variance : axis_variance;
  }
  return o;
}
} // namespace eskf_localizer
