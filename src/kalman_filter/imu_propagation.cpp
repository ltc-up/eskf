#include "eskf_localizer/kalman_filter/nominal_validity.hpp"
#include <cmath>
#include <limits>

#include "eskf_localizer/kalman_filter/imu_propagation.hpp"

namespace eskf_localizer {

/**
 * @brief Integrate one zero-order-held IMU interval and propagate the 15D covariance.
 * @param e Map-frame IMU-origin state with right-multiplicative attitude error.
 * @param s Body-frame angular rate (rad/s), specific force (m/s^2), and source time.
 * @param dt Positive interval in seconds, derived from consecutive Header stamps.
 * @param c Frozen process-noise densities and map-frame gravity.
 * @param reason Optional failure label for invalid intervals or samples.
 * @param out Optional discrete F/G/Q matrices for numeric diagnostics.
 * @return False without propagation when input validation fails.
 */
bool propagate(Estimate& e,
               const ImuSample& s,
               double dt,
               const ImuNoise& c,
               std::string* reason,
               PropagationMatrices* out)
{
  auto fail = [&](const char* why) {
    if (reason) {
      *reason = why;
    }
    return false;
  };
  if (!(dt > 0. && dt <= c.max_interval_s) || !std::isfinite(dt)) {
    return fail("IMU_INTERVAL");
  }
  if (!s.omega.allFinite() || !s.force.allFinite()) {
    return fail("IMU_NONFINITE");
  }

  if (!validNominal(e.x)) {
    return fail("INVALID_NOMINAL");
  }
  const double interval_ns = dt * 1e9;
  if (interval_ns >= static_cast<double>(std::numeric_limits<int64_t>::max())) {
    return fail("IMU_INTERVAL");
  }
  const auto step_ns = static_cast<int64_t>(std::llround(interval_ns));
  if (e.x.stamp_ns > std::numeric_limits<int64_t>::max() - step_ns) {
    return fail("IMU_INTERVAL");
  }

  // Midpoint rotation evaluates body specific force at the interval centre,
  // while the right-multiplicative attitude integrates the full angular step.
  const Eigen::Vector3d angular_rate_body = s.omega - e.x.bg;
  const Eigen::Vector3d specific_force_body = s.force - e.x.ba;
  const Eigen::Matrix3d rotation_increment = so3Exp(angular_rate_body * dt);
  const Eigen::Matrix3d half_rotation_increment = so3Exp(angular_rate_body * dt * 0.5);
  const Eigen::Matrix3d midpoint_rotation = e.x.R * half_rotation_increment;
  // Gravity is expressed in map ENU; accelerometer input is specific force.
  const Eigen::Vector3d acceleration_map =
      midpoint_rotation * specific_force_body + c.gravity_map_m_s2;
  const Eigen::Matrix3d attitude_accel_jacobian =
      -midpoint_rotation * skew(specific_force_body) * half_rotation_increment.transpose();
  const Eigen::Matrix3d gyro_bias_accel_jacobian = midpoint_rotation * skew(specific_force_body) *
                                                   rightJacobian(angular_rate_body * dt * 0.5) *
                                                   dt * 0.5;
  // F maps [dp,dv,dtheta,dbg,dba] to the next right-error state. G maps
  // gyro/accelerometer white noise and both bias random walks into that error.
  PropagationMatrices m;
  m.F.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity() * dt;
  m.F.block<3, 3>(0, 6) = 0.5 * dt * dt * attitude_accel_jacobian;
  m.F.block<3, 3>(3, 6) = dt * attitude_accel_jacobian;
  m.F.block<3, 3>(0, 9) = 0.5 * dt * dt * gyro_bias_accel_jacobian;
  m.F.block<3, 3>(3, 9) = dt * gyro_bias_accel_jacobian;
  m.F.block<3, 3>(0, 12) = -0.5 * dt * dt * midpoint_rotation;
  m.F.block<3, 3>(3, 12) = -dt * midpoint_rotation;
  m.F.block<3, 3>(6, 6) = rotation_increment.transpose();
  m.F.block<3, 3>(6, 9) = -rightJacobian(angular_rate_body * dt) * dt;
  m.G.block<3, 3>(0, 0) = -0.5 * dt * dt * gyro_bias_accel_jacobian;
  m.G.block<3, 3>(3, 0) = -dt * gyro_bias_accel_jacobian;
  m.G.block<3, 3>(6, 0) = rightJacobian(angular_rate_body * dt) * dt;
  m.G.block<3, 3>(0, 3) = 0.5 * dt * dt * midpoint_rotation;
  m.G.block<3, 3>(3, 3) = dt * midpoint_rotation;
  m.G.block<3, 3>(9, 6) = Eigen::Matrix3d::Identity();
  m.G.block<3, 3>(12, 9) = Eigen::Matrix3d::Identity();
  // White-noise densities are discretized with 1/dt; bias random walks scale
  // with dt. Their channel ordering matches the 12 columns of G.
  const double noise_variance[] = {
      c.gyro_density_rad_s_sqrt_hz * c.gyro_density_rad_s_sqrt_hz / dt,
      c.accel_density_m_s2_sqrt_hz * c.accel_density_m_s2_sqrt_hz / dt,
      c.gyro_bias_rw_rad_s2_sqrt_hz * c.gyro_bias_rw_rad_s2_sqrt_hz * dt,
      c.accel_bias_rw_m_s3_sqrt_hz * c.accel_bias_rw_m_s3_sqrt_hz * dt};
  for (int i = 0; i < 4; ++i) {
    m.Q.block<3, 3>(3 * i, 3 * i) = noise_variance[i] * Eigen::Matrix3d::Identity();
  }

  // Advance the nominal IMU-origin state, then propagate and symmetrize P.
  Estimate next;
  next.x = e.x;
  next.x.p += next.x.v * dt + 0.5 * acceleration_map * dt * dt;
  next.x.v += acceleration_map * dt;
  next.x.R = Eigen::Quaterniond(next.x.R * rotation_increment).normalized().toRotationMatrix();
  next.x.stamp_ns += step_ns;
  next.P = (m.F * e.P * m.F.transpose() + m.G * m.Q * m.G.transpose()).eval();
  next.P = (0.5 * (next.P + next.P.transpose())).eval();
  if (!validNominal(next.x) || !next.P.allFinite()) {
    return fail("INVALID_PROPAGATION");
  }
  e = next;
  if (out) {
    *out = m;
  }
  return true;
}

// Rear velocity is expressed in body axes. Transport includes the rotating
// frame term. Angular acceleration at the lever is held zero over each step.
bool propagateKinematic(Estimate& e, const ImuSample& imu, double dt,
                        const ImuNoise& noise, const Eigen::Vector3d& lever,
                        double sigma, std::string* why, PropagationMatrices* out)
{
  Estimate native=e;
  PropagationMatrices base;
  if (!lever.allFinite() || !(sigma >= .02 && sigma <= 1.) ||
      !propagate(native,imu,dt,noise,why,&base)) return false;
  auto mean = [&](const EskfState& x, const ImuSample& u) {
    EskfState z=x;
    const Eigen::Vector3d w=u.omega-x.bg;
    const Eigen::Matrix3d mid=x.R*so3Exp(w*(dt*.5));
    z.R=x.R*so3Exp(w*dt);
    Eigen::Vector3d v=x.R.transpose()*x.v-w.cross(lever);
    const Eigen::Vector3d acc=u.force-x.ba+mid.transpose()*noise.gravity_map_m_s2;
    // Integrate the body-frame transport and acceleration. The lateral
    // component follows the low-speed rolling prior with finite time constant.
    const Eigen::Vector3d d=acc-w.cross(v);
    Eigen::Vector3d next=v+dt*d;
    const double tau=.07630461214661015;
    const double a=-std::expm1(-dt/tau);
    next.y()=(1.-a)*v.y()+(dt*(1.-a*.5))*d.y();
    const Eigen::Vector3d rear=x.p-x.R*lever+mid*(.5*dt*(v+next));
    z.p=rear+z.R*lever;
    z.v=z.R*(next+w.cross(lever));
    z.stamp_ns=native.x.stamp_ns;
    return z;
  };
  const EskfState nominal=mean(e.x,imu);
  auto difference = [](const EskfState& a,const EskfState& b) {
    Vector15 d;
    d<<a.p-b.p,a.v-b.v,so3Log(b.R.transpose()*a.R),a.bg-b.bg,a.ba-b.ba;
    return d;
  };
  constexpr double eps=1e-6;
  PropagationMatrices m=base;
  for(int j=0;j<15;++j) {
    Vector15 d=Vector15::Zero();d[j]=eps;
    auto a=e.x,b=e.x;inject(a,d);inject(b,-d);
    m.F.col(j)=(difference(mean(a,imu),nominal)-difference(mean(b,imu),nominal))/(2*eps);
  }
  m.G.setZero();
  for(int j=0;j<6;++j) {
    auto a=imu,b=imu;
    if(j<3) { a.omega[j]+=eps;b.omega[j]-=eps; }
    else { a.force[j-3]+=eps;b.force[j-3]-=eps; }
    m.G.col(j)=(difference(mean(e.x,a),nominal)-difference(mean(e.x,b),nominal))/(2*eps);
  }
  m.G.block<3,3>(9,6)=Eigen::Matrix3d::Identity();
  m.G.block<3,3>(12,9)=Eigen::Matrix3d::Identity();
  Vector15 l=Vector15::Zero();
  l.head<3>()=.5*dt*nominal.R.col(1);
  l.segment<3>(3)=nominal.R.col(1);
  const double q=sigma*sigma*(-std::expm1(-2*dt/.07630461214661015));
  Matrix15 P=m.F*e.P*m.F.transpose()+m.G*m.Q*m.G.transpose()+q*l*l.transpose();
  P=(.5*(P+P.transpose())).eval();
  if(!validNominal(nominal) || !P.allFinite()) return false;
  e.x=nominal;e.P=P;if(out)*out=m;
  return true;
}

// Split step: inertial forcing and frame transport first, then rear lateral
// relaxation in the endpoint frame. Do not apply a second NHC likelihood.
bool propagateRear(Estimate& e, const ImuSample& held, double dt, const ImuNoise& noise,
                   const Eigen::Vector3d& lever, double sigma, std::string* reason,
                   PropagationMatrices* matrices, Matrix15* vehicle_q)
{
  if (!lever.allFinite() || !(sigma >= .02 && sigma <= 1.)) return false;
  Estimate next = e;
  PropagationMatrices m;
  if (!propagate(next, held, dt, noise, reason, &m)) return false;
  auto& x = next.x;
  constexpr double tau = .07630461214661015; // FA61 low-speed SIM training split
  const double a = std::expm1(-dt / tau);
  const Eigen::Vector3d n = x.R.col(1);
  const Eigen::Vector3d body = x.R.transpose() * x.v;
  const double y = (body - (held.omega - x.bg).cross(lever)).y();
  Eigen::Matrix<double, 1, 15> h = Eigen::Matrix<double, 1, 15>::Zero();
  h.segment<3>(3) = n.transpose();
  h.segment<3>(6) = skew(body).row(1);
  h.segment<3>(9) = -skew(lever).row(1);
  Eigen::Matrix<double, 3, 15> D = n * h;
  D.middleCols<3>(6) -= y * x.R * skew(Eigen::Vector3d::UnitY());
  Matrix15 J = Matrix15::Identity();
  J.middleRows<3>(3) += a * D;
  J.topRows<3>() += .5 * dt * a * D;
  m.F = (J * m.F).eval();
  m.G = (J * m.G).eval();
  // The held gyro noise acts through both INS rotation and the lever.
  const Eigen::Matrix3d direct = a * n * skew(lever).row(1);
  m.G.block<3, 3>(3, 0) += direct;
  m.G.topLeftCorner<3, 3>() += .5 * dt * direct;
  Vector15 L = Vector15::Zero();
  L.head<3>() = .5 * dt * n;
  L.segment<3>(3) = n;
  const Matrix15 Qv = (-std::expm1(-2. * dt / tau) * sigma * sigma) * L * L.transpose();
  x.p += .5 * dt * a * y * n;
  x.v += a * y * n;
  next.P = m.F * e.P * m.F.transpose() + m.G * m.Q * m.G.transpose() + Qv;
  next.P = (.5 * (next.P + next.P.transpose())).eval();
  if (!validNominal(x) || !next.P.allFinite()) return false;
  e = next;
  if (matrices) *matrices = m;
  if (vehicle_q) *vehicle_q = Qv;
  return true;
}
} // namespace eskf_localizer
