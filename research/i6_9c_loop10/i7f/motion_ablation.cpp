#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <map>
#include <stdexcept>
#include <vector>

#include <Eigen/Cholesky>

#include "eskf_localizer/delayed_replay.hpp"
#include "eskf_localizer/kalman_filter/covariance.hpp"

using namespace eskf_localizer;
namespace {
constexpr int kTicks = 600;
constexpr int64_t kDtNs = 5000000;
const Eigen::Vector3d kLever(1.0, 0.15, 0.05);
void require(bool ok, const char* message)
{
  if (!ok) throw std::runtime_error(message);
}
double p95(std::vector<double> x)
{
  std::sort(x.begin(), x.end());
  return x[static_cast<size_t>(.95 * (x.size() - 1))];
}
double yaw(const Eigen::Matrix3d& R) { return std::atan2(R(1, 0), R(0, 0)); }

struct Model {
  const char* name;
  bool fir = false;
  bool vy = true;
  bool noisy = true;
  std::unique_ptr<DelayedReplay> replay;
  std::vector<ImuSample> raw_history;
  Eigen::Vector3d previous_p = Eigen::Vector3d::Zero();
  Eigen::Vector3d previous_truth_p = Eigen::Vector3d::Zero();
  std::vector<double> lateral_step_error, lateral_position_error, velocity_error;
  std::vector<double> yaw_error, position_velocity_mismatch, lidar_nis, lidar_lateral_gain;
  std::vector<double> lidar_projected_P_over_R, lidar_lateral_innovation;
  std::array<std::vector<double>, 3> lateral_correction, velocity_correction;
  int lidar_accepted = 0;
  Model(const char* label, bool use_fir, bool use_vy, bool inject_noise)
      : name(label), fir(use_fir), vy(use_vy), noisy(inject_noise) {}
  ImuSample selected(const ImuSample& measured, const ImuSample& perfect)
  {
    if (!noisy) return perfect;
    raw_history.push_back(measured);
    if (!fir) return measured;
    ImuSample output = measured;
    output.omega.setZero();
    output.force.setZero();
    const int count = std::min(5, static_cast<int>(raw_history.size()));
    for (int i = 0; i < count; ++i) {
      output.omega += raw_history[raw_history.size() - 1 - i].omega / count;
      output.force += raw_history[raw_history.size() - 1 - i].force / count;
    }
    return output; // original Header preserved; group delay is physical
  }
};

ImuSample physicalSample(int tick, const EskfState& truth)
{
  ImuSample s;
  s.stamp_ns = int64_t(tick) * kDtNs;
  s.omega.z() = tick < 150 ? 0.0 : (tick < 320 ? 0.11 : (tick < 450 ? -0.07 : 0.0));
  s.omega.x() = 0.001 * std::sin(tick * .01);
  s.omega.y() = 0.001 * std::cos(tick * .012);
  const Eigen::Vector3d vb = truth.R.transpose() * truth.v;
  const double ax = tick >= 75 && tick < 130 ? 1.0 : (tick >= 440 && tick < 490 ? -1.0 : 0.0);
  const double desired_dvy = 0.015 * std::sin(tick * .015);
  s.force = {ax - s.omega.z() * vb.y(), desired_dvy + s.omega.z() * vb.x(), 9.80665};
  return s;
}

ImuSample addNoise(const ImuSample& ideal, int tick)
{
  ImuSample measured = ideal;
  const double fast = std::sin(2.0 * M_PI * .4 * tick); // 80 Hz at 200 Hz sampling
  const double slow = std::sin(2.0 * M_PI * .035 * tick);
  measured.omega += Eigen::Vector3d(.0012 * fast, .0010 * slow, .0020 * fast);
  measured.force += Eigen::Vector3d(.20 * fast + .05 * slow,
                                     .27 * fast - .04 * slow, .11 * fast);
  return measured;
}

int run(const std::string& prefix)
{
  Estimate truth;
  truth.x.R = so3Exp(Eigen::Vector3d(0., 0., .3));
  truth.x.v = truth.x.R * Eigen::Vector3d(15., .25, 0.);
  truth.P = initialCovariance();
  Estimate initial = truth;
  initial.x.p = {0.35, -0.20, 0.05};
  initial.x.R *= so3Exp(Eigen::Vector3d(.002, -.002, .01));
  initial.x.v += Eigen::Vector3d(.1, .06, 0.);
  ImuNoise noise;
  std::array<Model, 4> models{{{"raw+vy", false, true, true},
                                {"fir5+vy", true, true, true},
                                {"raw-no-vy", false, false, true},
                                {"ideal-imu+vy", false, true, false}}};
  ImuSample ideal0 = physicalSample(0, truth.x);
  for (auto& m : models) {
    m.replay = std::make_unique<DelayedReplay>(initial, m.selected(addNoise(ideal0, 0), ideal0),
                                                noise, kLever, Eigen::Vector3d::Zero(),
                                                Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity());
    m.replay->setHorizon(500000000);
  }
  std::vector<Estimate> truth_history{truth};
  std::vector<ImuSample> ideal_history{ideal0};
  std::ofstream csv(prefix + ".csv");
  require(bool(csv), "motion CSV");
  csv << "tick,time_s,mode,x,y,z,vx,vy,vz,yaw,truth_x,truth_y,truth_vx,truth_vy,truth_yaw\n";
  csv << std::setprecision(16);
  uint64_t event_id = 1;
  for (int tick = 1; tick <= kTicks; ++tick) {
    const ImuSample held = ideal_history.back();
    require(propagate(truth, held, .005, noise), "truth propagation");
    truth_history.push_back(truth);
    const ImuSample ideal = physicalSample(tick, truth.x);
    ideal_history.push_back(ideal);
    const ImuSample raw = addNoise(ideal, tick);
    auto recordCorrection = [&](Model& m, int source, const Estimate& before,
                                const ReplayResult& result) {
      if (!result.update.accepted || tick < 200) return;
      const Estimate after = m.replay->current();
      const double heading = yaw(truth.x.R);
      const Eigen::Vector3d lateral(-std::sin(heading), std::cos(heading), 0.);
      m.lateral_correction[source].push_back(
        std::abs(lateral.dot(after.x.p - before.x.p)));
      m.velocity_correction[source].push_back((after.x.v - before.x.v).norm());
    };
    for (size_t n = 0; n < models.size(); ++n) {
      auto& m = models[n];
      auto selected = m.selected(raw, ideal);
      require(m.replay->ingest({selected.stamp_ns, event_id++, selected}).accepted,
              "IMU ingest");
      if (tick % 4 == 0) {
        WheelVelocityMeasurement z;
        z.stamp_ns = ideal.stamp_ns;
        z.valid = true;
        z.variance = .01;
        z.speed_m_s = (truth.x.R.transpose() * truth.x.v -
                       ideal.omega.cross(kLever)).x() + .02 * std::sin(.34 * tick);
        const Estimate before = m.replay->current();
        auto result = m.replay->ingest({z.stamp_ns, event_id++, z});
        require(result.accepted, "wheel ingest");
        recordCorrection(m, 0, before, result);
      }
      if (tick % 4 == 2 && m.vy) {
        OpticalVelocityMeasurement z;
        z.stamp_ns = ideal.stamp_ns;
        z.status_good = true;
        z.use_x = false;
        z.use_y = true;
        z.variance = .26;
        z.xy = (truth.x.R.transpose() * truth.x.v).head<2>();
        z.xy.y() += .025 * std::sin(.22 * tick);
        const Estimate before = m.replay->current();
        auto result = m.replay->ingest({z.stamp_ns, event_id++, z});
        require(result.accepted, "optical ingest");
        recordCorrection(m, 1, before, result);
      }
      if (tick >= 16 && (tick - 6) % 10 == 0) {
        const auto& past = truth_history[tick - 6];
        LidarPoseMeasurement z;
        z.stamp_ns = int64_t(tick - 6) * kDtNs;
        z.p_base = past.x.p - past.x.R * kLever +
                   Eigen::Vector3d(.025 * std::sin(.1 * tick), .025 * std::cos(.1 * tick), 0.);
        z.R_base = past.x.R * so3Exp(Eigen::Vector3d(0., 0., .001 * std::sin(.2 * tick)));
        Estimate prior;
        if (m.replay->at(z.stamp_ns, prior)) {
          const auto o = LidarPoseObservation(kLever).linearize(prior.x, z);
          const auto S = o.H * prior.P * o.H.transpose() + o.R;
          Eigen::MatrixXd K = S.ldlt().solve(o.H * prior.P).transpose();
          // Map lateral position correction per metre of lateral innovation.
          const double heading = yaw(prior.x.R);
          const Eigen::Vector2d lateral(-std::sin(heading), std::cos(heading));
          const Eigen::MatrixXd projected = o.H * prior.P * o.H.transpose();
          m.lidar_lateral_gain.push_back(std::abs(
            lateral.dot(K.topLeftCorner<2, 2>() * lateral)));
          m.lidar_projected_P_over_R.push_back(
            lateral.dot(projected.topLeftCorner<2, 2>() * lateral) /
            lateral.dot(o.R.topLeftCorner<2, 2>() * lateral));
          m.lidar_lateral_innovation.push_back(
            std::abs(lateral.dot(o.residual.head<2>())));
        }
        const Estimate before = m.replay->current();
        auto result = m.replay->ingest({z.stamp_ns, event_id++, z});
        require(result.accepted, "LiDAR ingest");
        m.lidar_accepted += result.update.accepted;
        if (result.update.accepted) m.lidar_nis.push_back(result.update.nis);
        recordCorrection(m, 2, before, result);
      }
      const Estimate current = m.replay->current();
      require(current.x.stamp_ns == ideal.stamp_ns && current.P.llt().info() == Eigen::Success,
              "frontier or covariance");
      const Eigen::Vector3d lateral(-std::sin(yaw(truth.x.R)),
                                     std::cos(yaw(truth.x.R)), 0.);
      if (tick >= 200) {
        m.lateral_position_error.push_back(std::abs(lateral.dot(current.x.p - truth.x.p)));
        m.velocity_error.push_back((current.x.v - truth.x.v).norm());
        m.yaw_error.push_back(std::abs(yaw(current.x.R) - yaw(truth.x.R)));
        m.lateral_step_error.push_back(std::abs(lateral.dot(
          (current.x.p - m.previous_p) - (truth.x.p - m.previous_truth_p))));
        m.position_velocity_mismatch.push_back(
          ((current.x.p - m.previous_p) / .005 - current.x.v).norm());
      }
      m.previous_p = current.x.p;
      m.previous_truth_p = truth.x.p;
      csv << tick << ',' << tick * .005 << ',' << m.name << ',' << current.x.p.x() << ','
          << current.x.p.y() << ',' << current.x.p.z() << ',' << current.x.v.x() << ','
          << current.x.v.y() << ',' << current.x.v.z() << ',' << yaw(current.x.R) << ','
          << truth.x.p.x() << ',' << truth.x.p.y() << ',' << truth.x.v.x() << ','
          << truth.x.v.y() << ',' << yaw(truth.x.R) << '\n';
    }
  }
  std::ofstream json(prefix + ".json");
  require(bool(json), "motion JSON");
  json << std::setprecision(12) << "{\n  \"status\": \"PASS\",\n"
       << "  \"synthetic_imu_rate_hz\": 200,\n"
       << "  \"fir5_group_delay_ms\": 10,\n"
       << "  \"metrics_after_1s\": {\n";
  for (size_t n = 0; n < models.size(); ++n) {
    const auto& m = models[n];
    json << "    \"" << m.name << "\": {\"lateral_step_error_p95_m\":"
         << p95(m.lateral_step_error) << ",\"lateral_position_error_p95_m\":"
         << p95(m.lateral_position_error) << ",\"velocity_error_p95_mps\":"
         << p95(m.velocity_error) << ",\"yaw_error_p95_rad\":" << p95(m.yaw_error)
         << ",\"position_velocity_mismatch_p95_mps\":"
         << p95(m.position_velocity_mismatch) << ",\"lidar_accepted\":"
         << m.lidar_accepted << ",\"lidar_nis_p95\":" << p95(m.lidar_nis)
         << ",\"lidar_lateral_gain_p95\":" << p95(m.lidar_lateral_gain)
         << ",\"lidar_projected_P_over_R_p95\":" << p95(m.lidar_projected_P_over_R)
         << ",\"lidar_lateral_innovation_p95_m\":" << p95(m.lidar_lateral_innovation)
         << ",\"source_lateral_correction_p95_m\":{\"Wheel\":"
         << p95(m.lateral_correction[0]) << ",\"Kistler\":";
    if (m.lateral_correction[1].empty()) json << "null";
    else json << p95(m.lateral_correction[1]);
    json << ",\"LiDAR\":" << p95(m.lateral_correction[2])
         << "},\"source_velocity_correction_p95_mps\":{\"Wheel\":"
         << p95(m.velocity_correction[0]) << ",\"Kistler\":";
    if (m.velocity_correction[1].empty()) json << "null";
    else json << p95(m.velocity_correction[1]);
    json << ",\"LiDAR\":" << p95(m.velocity_correction[2]) << "}}"
         << (n + 1 < models.size() ? "," : "") << '\n';
  }
  json << "  }\n}\n";
  std::cout << "PASS motion ablation " << prefix << '\n';
  return 0;
}
} // namespace

int main(int argc, char** argv)
{
  try {
    if (argc != 2) throw std::runtime_error("usage: i7f_motion OUTPUT_PREFIX");
    return run(argv[1]);
  } catch (const std::exception& e) {
    std::cerr << "FAIL: " << e.what() << '\n';
    return 1;
  }
}
