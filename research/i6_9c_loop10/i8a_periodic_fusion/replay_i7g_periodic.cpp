#include <algorithm>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "eskf_localizer/periodic_fusion_candidate.hpp"

using namespace eskf_localizer;
namespace {
std::vector<std::string> split(const std::string& line)
{
  std::vector<std::string> fields;
  std::stringstream stream(line);
  std::string field;
  while (std::getline(stream, field, ',')) fields.push_back(field);
  return fields;
}
struct Row
{
  const std::map<std::string, size_t>& index;
  std::vector<std::string> fields;
  double d(const std::string& key) const { return std::stod(fields.at(index.at(key))); }
  int64_t i(const std::string& key) const { return std::stoll(fields.at(index.at(key))); }
};
std::map<std::string, size_t> columns(const std::string& header)
{
  std::map<std::string, size_t> index;
  const auto fields = split(header);
  for (size_t i = 0; i < fields.size(); ++i) index.emplace(fields[i], i);
  return index;
}
Estimate loadSeed(const std::string& path, ImuSample& held)
{
  std::ifstream input(path);
  std::string header, line;
  if (!std::getline(input, header) || !std::getline(input, line))
    throw std::runtime_error("missing 15D seed");
  const auto index = columns(header);
  Row row{index, split(line)};
  Estimate estimate;
  estimate.x.stamp_ns = row.i("stamp_ns");
  estimate.x.p = {row.d("px"), row.d("py"), row.d("pz")};
  estimate.x.v = {row.d("vx"), row.d("vy"), row.d("vz")};
  const Eigen::Quaterniond q(row.d("qw"), row.d("qx"), row.d("qy"), row.d("qz"));
  estimate.x.R = q.normalized().toRotationMatrix();
  estimate.x.bg = {row.d("bgx"), row.d("bgy"), row.d("bgz")};
  estimate.x.ba = {row.d("bax"), row.d("bay"), row.d("baz")};
  for (int i = 0; i < 225; ++i) estimate.P(i / 15, i % 15) = row.d("P" + std::to_string(i));
  held.stamp_ns = row.i("held_imu_stamp_ns");
  held.omega = {row.d("imu_wx"), row.d("imu_wy"), row.d("imu_wz")};
  held.force = {row.d("imu_fx"), row.d("imu_fy"), row.d("imu_fz")};
  return estimate;
}
void write(std::ostream& output, const std::string& name, int64_t tick,
           const Estimate& state, const Eigen::Vector3d& base,
           const Eigen::Vector3d& velocity_body, size_t accepted)
{
  const Eigen::Quaterniond q(state.x.R);
  output << name << ',' << tick << ',' << base.x() << ',' << base.y() << ',' << base.z()
         << ',' << velocity_body.x() << ',' << velocity_body.y() << ',' << velocity_body.z()
         << ',' << q.x() << ',' << q.y() << ',' << q.z() << ',' << q.w()
         << ',' << state.P(0, 0) << ',' << state.P(1, 1) << ',' << state.P(2, 2)
         << ',' << accepted << '\n';
}
} // namespace

int main(int argc, char** argv) try
{
  if (argc != 4) {
    std::cerr << "usage: i8a2_replay TRACE_CSV SEED_CSV OUTPUT_CSV\n";
    return 2;
  }
  ImuSample held;
  const Estimate seed = loadSeed(argv[2], held);
  const Eigen::Vector3d imu_in_base(1.465, 0.172, 0.0403);
  const Eigen::Vector3d optical_in_imu(1.601, -0.172, 0.1487);
  const Eigen::Vector3d zero = Eigen::Vector3d::Zero();
  const Eigen::Matrix3d identity = Eigen::Matrix3d::Identity();
  const ImuNoise noise;
  DelayedReplay baseline(seed, held, noise, imu_in_base, zero, optical_in_imu, identity);
  baseline.setHorizon(1020000000LL);
  using Config = PeriodicFusionCandidate::Config;
  struct Variant { std::string name; std::unique_ptr<PeriodicFusionCandidate> candidate; };
  std::vector<Variant> variants;
  auto add = [&](const std::string& name, Config::ReuseMode pose,
                 Config::ReuseMode speed, SensorEvent::RobustMode robust) {
    Config config;
    config.reuse_mode = pose;
    config.velocity_reuse_mode = speed;
    config.robust_mode = robust;
    variants.push_back({name, std::make_unique<PeriodicFusionCandidate>(
        seed, held, noise, imu_in_base, zero, optical_in_imu, identity, config)});
  };
  add("periodic_single", Config::ReuseMode::SingleUse,
      Config::ReuseMode::SingleUse, SensorEvent::RobustMode::RawGateConservative);
  add("periodic_far_reference", Config::ReuseMode::FarReferenceRepeated,
      Config::ReuseMode::FarReferenceRepeated, SensorEvent::RobustMode::FarReference);
  add("periodic_bounded", Config::ReuseMode::BoundedInformation,
      Config::ReuseMode::SingleUse, SensorEvent::RobustMode::RawGateConservative);
  add("periodic_bounded_speed_repeat", Config::ReuseMode::BoundedInformation,
      Config::ReuseMode::BoundedInformation, SensorEvent::RobustMode::RawGateConservative);
  std::ifstream trace(argv[1]);
  std::ofstream output(argv[3]);
  if (!trace || !output) throw std::runtime_error("cannot open input or output");
  std::string header, line;
  if (!std::getline(trace, header)) throw std::runtime_error("missing trace header");
  const auto index = columns(header);
  output << std::setprecision(17);
  output << "mode,tick_ns,base_px,base_py,base_pz,body_vx,body_vy,body_vz,"
            "qx,qy,qz,qw,Pxx,Pyy,Pzz,accepted_updates\n";
  int64_t next_tick = seed.x.stamp_ns + 10000000;
  int64_t real_imu_frontier = held.stamp_ns;
  while (std::getline(trace, line)) {
    if (line.empty()) continue;
    Row row{index, split(line)};
    if (!row.i("accepted")) continue;
    const int type = static_cast<int>(row.i("type"));
    const int64_t stamp = row.i("event_stamp_ns");
    const uint64_t id = static_cast<uint64_t>(row.i("event_id"));
    EventData event;
    if (type == 0) {
      ImuSample z;
      z.stamp_ns = stamp;
      z.omega = {row.d("payload0"), row.d("payload1"), row.d("payload2")};
      z.force = {row.d("payload3"), row.d("payload4"), row.d("payload5")};
      event = z;
      for (auto& variant : variants)
        if (!variant.candidate->ingestImu(z).accepted)
          throw std::runtime_error("candidate IMU replay rejected at row " + std::to_string(row.i("row")));
      real_imu_frontier = std::max(real_imu_frontier, stamp);
    } else if (type == 1) {
      LidarPoseMeasurement z;
      z.stamp_ns = stamp;
      z.p_base = {row.d("payload0"), row.d("payload1"), row.d("payload2")};
      Eigen::Quaterniond q(row.d("payload6"), row.d("payload3"),
                           row.d("payload4"), row.d("payload5"));
      z.R_base = q.normalized().toRotationMatrix();
      event = z;
      // The G2 production observation model uses fixed R, independent of NDT Hessians.
      for (auto& variant : variants) variant.candidate->cacheLidar(
          z, {0.25, 0.25, 0.25, 0.00030461741978670857,
              0.00030461741978670857, 0.00030461741978670857});
    } else if (type == 3) {
      OpticalVelocityMeasurement z;
      z.stamp_ns = stamp;
      z.xy = {row.d("payload0"), row.d("payload1")};
      z.variance = row.d("payload2");
      z.status_good = row.d("payload3") > 0.5;
      z.use_x = row.d("payload4") > 0.5;
      z.use_y = row.d("payload5") > 0.5;
      event = z;
      for (auto& variant : variants) variant.candidate->cacheOptical(z);
    } else if (type == 4) {
      WheelVelocityMeasurement z;
      z.stamp_ns = stamp;
      z.speed_m_s = row.d("payload0");
      z.variance = row.d("payload1");
      z.valid = row.d("payload2") > 0.5;
      event = z;
      for (auto& variant : variants) variant.candidate->cacheWheel(z);
    } else {
      continue; // GNSS is disabled in the frozen I7-G capture.
    }
    if (!baseline.ingest({stamp, id, event}).accepted)
      throw std::runtime_error("baseline replay rejected at row " + std::to_string(row.i("row")));
    while (next_tick <= real_imu_frontier) {
      Estimate a;
      ImuSample imu;
      if (!baseline.atAfterEvents(next_tick, a, &imu))
        throw std::runtime_error("baseline history unavailable at tick " + std::to_string(next_tick));
      const Eigen::Vector3d base = a.x.p - a.x.R * imu_in_base;
      const Eigen::Vector3d body_v = a.x.R.transpose() * a.x.v -
          (imu.omega - a.x.bg).cross(imu_in_base);
      write(output, "A", next_tick, a, base, body_v, 0);
      for (auto& variant : variants) {
        const auto result = variant.candidate->tick(next_tick);
        if (!result.advanced)
          throw std::runtime_error(variant.name + " stalled at tick " + std::to_string(next_tick));
        write(output, variant.name, next_tick, result.posterior,
              result.p_base_map, result.v_base_body, result.accepted_updates);
      }
      next_tick += 10000000;
    }
  }
  return 0;
} catch (const std::exception& e) {
  std::cerr << "i8a2_replay: " << e.what() << '\n';
  return 1;
}
