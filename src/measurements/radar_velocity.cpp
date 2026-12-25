#include "eskf_localizer/measurements/radar_velocity.hpp"

namespace eskf_localizer {
using namespace Eigen;

bool RadarPolicy::valid() const
{
  return (mode == "B" || mode == "C" || mode == "D" || mode == "E" || mode == "F") && axes >= 1 &&
         axes <= 3 && frames >= 1 && frames <= 100 && enter > 0 && enter <= exit && exit <= 1 &&
         max_x > 0 && max_x <= 1 && max_y > 0 && max_y <= 1 && max_rate > 0 && max_rate <= .5 &&
         max_accel > 0 && max_accel <= 5 && fresh > 0 && fresh <= .2 && sx >= .05 && sy >= .05 &&
         sx <= 1 && sy <= 1 && std::abs(rho) < 1 && gyro_std >= 0 && gyro_std <= 1;
}

bool RadarHandoffConfig::valid(std::string* reason) const
{
  const auto fail = [&](const char* why) {
    if (reason) *reason = why;
    return false;
  };
  if (ready_scans < 1 || ready_scans > ramp_scans || ramp_scans > 20)
    return fail("invalid handoff scan window");
  if (!(std::isfinite(strong_variance) && strong_variance > 0. &&
        std::isfinite(conservative_variance) && conservative_variance >= strong_variance))
    return fail("invalid handoff variance floor");
  if (!(std::isfinite(direction_budget_mps) && direction_budget_mps > 0.))
    return fail("invalid directional budget");
  if (!(continuity_ns >= 1000000LL && wheel_freshness_ns >= 1000000LL))
    return fail("invalid continuity/freshness window");
  if (continuous_weight && mode != RadarHandoffMode::Decoupled)
    return fail("continuous weighting requires decoupled handoff");
  return true;
}

RadarLateralMeasurement RadarGate::select(const RadarPolicy& p,
                                          const RadarMotion& fit,
                                          int64_t t,
                                          double age,
                                          double wheel,
                                          const Vector3d& v,
                                          double displacement,
                                          const Vector3d& rate,
                                          double acceleration,
                                          bool kistler,
                                          std::string& reason)
{
  auto reject = [&](const std::string& why) {
    reason = why;
    streak = {};
    return RadarLateralMeasurement{};
  };
  if (!p.valid() || p.mode == "B") {
    return reject("RADAR_CONFIG");
  }
  if (t <= last || !(age >= 0 && age <= p.fresh)) {
    return reject("RADAR_TIME");
  }
  if (t - last > 120000000) {
    streak = {};
  }
  last = t;
  if (kistler) {
    return reject("RADAR_KISTLER_PRIORITY");
  }
  if (fit.axes < 1 || fit.axes > 3) {
    return reject(fit.reason);
  }
  if (!(wheel >= 0 && wheel <= .8)) {
    return reject("RADAR_RAW_WHEEL_GUARD");
  }
  if (!(rate.norm() <= p.max_rate && acceleration >= 0 && acceleration <= p.max_accel)) {
    return reject("RADAR_IMU");
  }
  if (!v.allFinite() || !(displacement >= 0 && displacement <= p.exit)) {
    return reject("RADAR_PRIOR");
  }
  double speed = std::max({wheel, v.head<2>().norm(), displacement});
  for (int j = 0; j < 2; ++j) {
    if (fit.axes & (1 << j)) {
      if (!std::isfinite(fit.motion[j])) {
        return reject("RADAR_NONFINITE");
      }
    }
  }
  const double observed =
      fit.axes == 3 ? fit.motion.head<2>().norm() : std::abs(fit.motion[fit.axes - 1]);
  speed = std::max(speed, observed);
  if (speed > p.exit) {
    return reject("RADAR_EXIT_SPEED");
  }
  int wanted = p.mode == "C" ? 1 : p.mode == "F" ? p.axes : 3;
  int selected = 0;
  for (int j = 0; j < 2; ++j) {
    const int bit = 1 << j;
    if (!(fit.axes & wanted & bit) || speed > (streak[j] >= p.frames ? p.exit : p.enter) ||
        speed > (j ? p.max_y : p.max_x)) {
      streak[j] = 0;
      continue;
    }
    streak[j] = std::min(streak[j] + 1, p.frames);
    if (streak[j] >= p.frames) {
      selected |= bit;
    }
  }
  if (!selected || (p.mode != "F" && selected != wanted)) {
    reason = "RADAR_AXIS_OR_WARMUP";
    return {};
  }
  auto z = std::make_shared<RadarUpdate>();
  z->policy = p;
  z->axes = selected;
  z->covariance << p.sx * p.sx, p.sx * p.sy * p.rho, p.sx * p.sy * p.rho, p.sy * p.sy;
  for (int i = 0; i < 2; ++i) {
    if (selected & (1 << i)) {
      z->velocity[i] = fit.motion[i];
      if (p.add_fit) {
        for (int j = 0; j < 2; ++j) {
          if (selected & (1 << j)) {
            z->covariance(i, j) += fit.covariance(i, j);
          }
        }
      }
    }
  }
  reason = "RADAR_READY";
  return {z->velocity.y(), z->covariance(1, 1), t, z};
}

LinearizedObservation
radarObservation(const EskfState& x, const Vector3d& omega, const Vector3d& l, const RadarUpdate& z)
{
  const Vector3d v = x.R.transpose() * x.v, w = omega - x.bg;
  const Vector2d residual =
      z.velocity - z.sensitivity * (w - z.reference_rate) - (v - w.cross(l)).head<2>();
  Matrix<double, 2, 15> H = Matrix<double, 2, 15>::Zero();
  H.middleCols<3>(3) = x.R.transpose().topRows<2>();
  H.middleCols<3>(6) = skew(v).topRows<2>();
  H.middleCols<3>(9) = -skew(l).topRows<2>() - z.sensitivity;
  const auto G = H.middleCols<3>(9);
  Matrix2d R = z.covariance + z.policy.gyro_std * z.policy.gyro_std * G * G.transpose();
  LinearizedObservation o;
  o.source = "RADAR";
  if (z.axes == 3) {
    o.H = H;
    o.residual = residual;
    o.R = R;
    o.nis_limit = 13.815511;
  } else if (z.axes == 1 || z.axes == 2) {
    int i = z.axes - 1;
    o.H = H.row(i);
    o.residual = residual.segment(i, 1);
    o.R = R.block(i, i, 1, 1);
    o.nis_limit = 10.827566;
  }
  return o;
}
} // namespace eskf_localizer
