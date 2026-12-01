#include <algorithm>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "eskf_localizer/periodic_fusion_candidate.hpp"
#include "fusion_candidates.hpp"

using namespace eskf_localizer;
using Clock = std::chrono::steady_clock;
namespace {
std::vector<std::string> split(const std::string& line)
{
  std::vector<std::string> fields;
  std::stringstream stream(line);
  std::string field;
  while (std::getline(stream, field, ',')) fields.push_back(field);
  return fields;
}
struct CsvRow
{
  const std::map<std::string, size_t>& index;
  std::vector<std::string> fields;
  double d(const std::string& key) const { return std::stod(fields.at(index.at(key))); }
  int64_t i(const std::string& key) const { return std::stoll(fields.at(index.at(key))); }
  std::string s(const std::string& key) const { return fields.at(index.at(key)); }
};
struct TimeWindow
{
  int64_t begin_ns = 0;
  int64_t end_ns = 0;
  double begin_s = 0.;
  double end_s = 0.;
};
std::vector<TimeWindow> parseWindows(const std::string& value, int64_t origin_ns)
{
  std::vector<TimeWindow> result;
  for (const auto& token : split(value)) {
    const auto colon = token.find(':');
    if (colon == std::string::npos) throw std::runtime_error("window requires START:END");
    const double begin = std::stod(token.substr(0, colon));
    const double end = std::stod(token.substr(colon + 1));
    if (!(begin >= 0.) || !(end > begin)) throw std::runtime_error("invalid evaluation window");
    result.push_back({origin_ns + static_cast<int64_t>(begin * 1e9),
                      origin_ns + static_cast<int64_t>(end * 1e9), begin, end});
  }
  std::sort(result.begin(), result.end(), [](const auto& a, const auto& b) {
    return a.begin_ns < b.begin_ns;
  });
  for (size_t i = 1; i < result.size(); ++i)
    if (result[i].begin_ns < result[i - 1].end_ns)
      throw std::runtime_error("evaluation windows must not overlap");
  return result;
}
bool inWindows(int64_t stamp_ns, const std::vector<TimeWindow>& windows)
{
  if (windows.empty()) return true;
  return std::any_of(windows.begin(), windows.end(), [stamp_ns](const auto& w) {
    return stamp_ns >= w.begin_ns && stamp_ns < w.end_ns;
  });
}
bool inDiagnosticWindows(int64_t physical_ns, int64_t virtual_ns,
                         const std::vector<TimeWindow>& windows)
{
  return windows.empty() || inWindows(physical_ns, windows) ||
         inWindows(virtual_ns, windows);
}
std::map<std::string, size_t> columns(const std::string& header)
{
  std::map<std::string, size_t> result;
  const auto fields = split(header);
  for (size_t i = 0; i < fields.size(); ++i) result.emplace(fields[i], i);
  return result;
}
Estimate loadSeed(const std::string& path, ImuSample& held,
                  int64_t checkpoint_ns = 0)
{
  std::ifstream input(path);
  std::string header, line;
  if (!std::getline(input, header))
    throw std::runtime_error("missing 15D seed");
  const auto index = columns(header);
  std::vector<std::string> selected;
  while (std::getline(input, line)) {
    if (line.empty()) continue;
    auto fields = split(line);
    CsvRow candidate{index, fields};
    if (checkpoint_ns == 0) {
      selected = std::move(fields);
      break;
    }
    if (!index.count("tracking_state") || !index.count("publication_active"))
      throw std::runtime_error("checkpoint selection requires checkpoints.csv");
    if (candidate.s("tracking_state") == "TRACKING" &&
        candidate.i("publication_active") == 1 &&
        candidate.i("stamp_ns") <= checkpoint_ns) selected = std::move(fields);
    if (candidate.i("stamp_ns") > checkpoint_ns) break;
  }
  if (selected.empty()) throw std::runtime_error("no valid TRACKING checkpoint at requested time");
  CsvRow row{index, selected};
  Estimate estimate;
  estimate.x.stamp_ns = row.i("stamp_ns");
  estimate.x.p = {row.d("px"), row.d("py"), row.d("pz")};
  estimate.x.v = {row.d("vx"), row.d("vy"), row.d("vz")};
  estimate.x.R = Eigen::Quaterniond(row.d("qw"), row.d("qx"), row.d("qy"), row.d("qz"))
                     .normalized().toRotationMatrix();
  estimate.x.bg = {row.d("bgx"), row.d("bgy"), row.d("bgz")};
  estimate.x.ba = {row.d("bax"), row.d("bay"), row.d("baz")};
  for (int n = 0; n < 225; ++n) estimate.P(n / 15, n % 15) = row.d("P" + std::to_string(n));
  held.stamp_ns = row.i("held_imu_stamp_ns");
  held.omega = {row.d("imu_wx"), row.d("imu_wy"), row.d("imu_wz")};
  held.force = {row.d("imu_fx"), row.d("imu_fy"), row.d("imu_fz")};
  return estimate;
}
std::set<std::string> parseModes(const std::string& value)
{
  std::set<std::string> modes;
  for (const auto& mode : split(value)) modes.insert(mode);
  return modes;
}
void writeStateHeader(std::ostream& out)
{
  out << "mode,tick_ns,imu_frontier_ns,state_age_ns,base_px,base_py,base_pz,"
         "base_vx,base_vy,base_vz,omega_x,omega_y,omega_z,px,py,pz,vx,vy,vz,"
         "qx,qy,qz,qw,bgx,bgy,bgz,bax,bay,baz,accepted_updates,compute_ns";
  for (int n = 0; n < 225; ++n) out << ",P" << n;
  out << '\n';
}
void writeState(std::ostream& out, const std::string& mode, int64_t tick,
                int64_t frontier, const Estimate& state, const ImuSample& held,
                const Eigen::Vector3d& imu_in_base, size_t accepted,
                uint64_t compute_ns)
{
  const Eigen::Quaterniond q(state.x.R);
  const Eigen::Vector3d omega = held.omega - state.x.bg;
  const Eigen::Vector3d velocity_body = state.x.R.transpose() * state.x.v -
      omega.cross(imu_in_base);
  const Eigen::Vector3d base = state.x.p - state.x.R * imu_in_base;
  out << mode << ',' << tick << ',' << frontier << ',' << frontier - tick << ','
      << base.x() << ',' << base.y() << ',' << base.z() << ','
      << velocity_body.x() << ',' << velocity_body.y() << ',' << velocity_body.z() << ','
      << omega.x() << ',' << omega.y() << ',' << omega.z() << ','
      << state.x.p.x() << ',' << state.x.p.y() << ',' << state.x.p.z() << ','
      << state.x.v.x() << ',' << state.x.v.y() << ',' << state.x.v.z() << ','
      << q.x() << ',' << q.y() << ',' << q.z() << ',' << q.w() << ','
      << state.x.bg.x() << ',' << state.x.bg.y() << ',' << state.x.bg.z() << ','
      << state.x.ba.x() << ',' << state.x.ba.y() << ',' << state.x.ba.z() << ','
      << accepted << ',' << compute_ns;
  for (int n = 0; n < 225; ++n) out << ',' << state.P(n / 15, n % 15);
  out << '\n';
}
void writeDiagHeader(std::ostream& out)
{
  out << "mode,kind,event_id,channel,physical_header_ns,virtual_header_ns,physical_uses,"
         "nominal_precision_used,accepted,"
         "update_accepted,reason,nis,raw_nis,robust_distance,compute_ns,"
         "innovation,raw_innovation,R_update,R_gate,correction_15,Pdiag_before_15,Pdiag_after_15\n";
}
void vectorCsv(std::ostream& out, const Eigen::VectorXd& value)
{
  for (Eigen::Index i = 0; i < value.size(); ++i) out << (i ? ";" : "") << value[i];
}
void matrixCsv(std::ostream& out, const Eigen::MatrixXd& value)
{
  for (Eigen::Index r = 0; r < value.rows(); ++r)
    for (Eigen::Index c = 0; c < value.cols(); ++c)
      out << ((r || c) ? ";" : "") << value(r, c);
}
void writeObservationUpdate(std::ostream& out, const std::string& channel,
                            uint64_t event_id, int64_t header_ns,
                            int64_t frontier_before_ns, int64_t frontier_after_ns,
                            size_t replayed, const ReplayResult& result,
                            const ObservationUpdateTrace& trace,
                            const Eigen::Vector3d& imu_in_base)
{
  const auto& update = result.update;
  out << std::setprecision(17) << channel << ',' << event_id << ',' << header_ns << ','
      << frontier_before_ns << ',' << frontier_after_ns << ','
      << (frontier_before_ns - header_ns) * 1e-6 << ',' << replayed << ','
      << result.accepted << ',' << update.accepted << ','
      << (update.reason.empty() ? result.reason : update.reason) << ','
      << trace.available << ',' << update.nis << ',' << update.raw_nis << ',';
  if (!trace.available) {
    for (int i = 0; i < 18; ++i) out << "nan,";
    for (int i = 0; i < 9; ++i) out << "nan,";
    out << "nan\n";
    return;
  }
  const auto& before = trace.before;
  const auto& after = trace.after;
  const Eigen::Vector3d dp_imu_map = after.x.p - before.x.p;
  const Eigen::Vector3d dp_base_map =
      (after.x.p - after.x.R * imu_in_base) - (before.x.p - before.x.R * imu_in_base);
  const Eigen::Vector3d dp_base_body = before.x.R.transpose() * dp_base_map;
  const Eigen::Vector3d dv_map = after.x.v - before.x.v;
  const Eigen::Vector3d dtheta_right = so3Log(before.x.R.transpose() * after.x.R);
  const Eigen::Vector3d dbg = after.x.bg - before.x.bg;
  const Eigen::Vector3d dba = after.x.ba - before.x.ba;
  for (const auto* v : {&dp_imu_map, &dp_base_body, &dv_map, &dtheta_right, &dbg, &dba})
    for (int i = 0; i < 3; ++i) out << (*v)[i] << ',';
  matrixCsv(out, Eigen::MatrixXd(before.P)); out << ',';
  matrixCsv(out, Eigen::MatrixXd(after.P)); out << ',';
  matrixCsv(out, trace.observation.H); out << ',';
  vectorCsv(out, update.innovation); out << ',';
  vectorCsv(out, update.raw_innovation); out << ',';
  matrixCsv(out, update.measurement_covariance); out << ',';
  matrixCsv(out, update.gate_measurement_covariance); out << ',';
  matrixCsv(out, update.innovation_covariance); out << ',';
  matrixCsv(out, Eigen::MatrixXd(before.x.R)); out << ',';
  out << imu_in_base.x() << ';' << imu_in_base.y() << ';' << imu_in_base.z() << '\n';
}
void writeDiag(std::ostream& out, const std::string& mode, const std::string& kind,
               uint64_t id, const std::string& channel, int64_t physical_ns,
               int64_t virtual_ns, const ReplayResult& result, uint64_t compute_ns,
               const Eigen::Matrix<double, 15, 1>* correction = nullptr,
               const Eigen::Matrix<double, 15, 1>* p_before = nullptr,
               const Eigen::Matrix<double, 15, 1>* p_after = nullptr,
               uint32_t physical_uses = 0, double precision_used = 0.)
{
  const auto& u = result.update;
  out << mode << ',' << kind << ',' << id << ',' << channel << ',' << physical_ns << ','
      << virtual_ns << ',' << physical_uses << ',' << precision_used << ','
      << result.accepted << ',' << u.accepted << ','
      << (u.reason.empty() ? result.reason : u.reason) << ',' << u.nis << ','
      << u.raw_nis << ',' << u.robust_distance << ',' << compute_ns << ',';
  vectorCsv(out, u.innovation); out << ',';
  vectorCsv(out, u.raw_innovation); out << ',';
  matrixCsv(out, u.measurement_covariance); out << ',';
  matrixCsv(out, u.gate_measurement_covariance); out << ',';
  if (correction) for (int i = 0; i < 15; ++i) out << (i ? ";" : "") << (*correction)[i];
  out << ',';
  if (p_before) for (int i = 0; i < 15; ++i) out << (i ? ";" : "") << (*p_before)[i];
  out << ',';
  if (p_after) for (int i = 0; i < 15; ++i) out << (i ? ";" : "") << (*p_after)[i];
  out << '\n';
}
struct Periodic
{
  std::string name;
  std::unique_ptr<PeriodicFusionCandidate> filter;
  uint64_t tick_compute_ns = 0;
  size_t cache_drops = 0;
  size_t imu_refusals = 0;
  size_t raw_velocity_refusals = 0;
  size_t virtual_updates = 0;
  size_t accepted_updates = 0;
};
struct F5
{
  i7f::ReplayCandidate filter;
  ImuSample held;
  std::map<uint64_t, int64_t> pending;
  size_t released = 0, rejected = 0;
  size_t imu_refusals = 0;
  size_t speed_refusals = 0;
  explicit F5(const Estimate& seed, const ImuSample& imu, const ImuNoise& noise,
              const Eigen::Vector3d& lever, const Eigen::Vector3d& optical)
      : filter(seed, noise, lever, optical, Eigen::Matrix3d::Identity(), imu), held(imu) {}
  void release(int64_t frontier, std::ostream& diag,
               const std::vector<TimeWindow>& windows)
  {
    for (auto it = pending.begin(); it != pending.end();) {
      if (frontier < it->second) { ++it; continue; }
      const uint64_t id = it->first;
      const Estimate before = filter.current();
      const bool ok = filter.release(id);
      if (ok) {
        ++released;
        auto factor = filter.factors().find(id);
        Eigen::Matrix<double, 15, 1> correction =
            Eigen::Matrix<double, 15, 1>::Zero();
        const Estimate after = filter.current();
        correction.segment<3>(0) = after.x.p - before.x.p;
        correction.segment<3>(3) = after.x.v - before.x.v;
        correction.segment<3>(6) = so3Log(before.x.R.transpose() * after.x.R);
        correction.segment<3>(9) = after.x.bg - before.x.bg;
        correction.segment<3>(12) = after.x.ba - before.x.ba;
        ReplayResult result; result.accepted = true;
        result.update.accepted = true;
        result.update.reason = "F5_SHARE_RELEASED";
        Eigen::Matrix<double, 15, 1> p_before = before.P.diagonal();
        Eigen::Matrix<double, 15, 1> p_after = after.P.diagonal();
        if (factor != filter.factors().end()) {
          result.update.nis = factor->second.gate_nis;
          result.update.measurement_covariance = Eigen::Matrix<double, 6, 6>::Zero();
          result.update.gate_measurement_covariance = Eigen::Matrix<double, 6, 6>::Zero();
          for (int n = 0; n < 6; ++n) {
            const double base_r = n < 3 ? 0.25 : 0.00030461741978670857;
            result.update.gate_measurement_covariance(n, n) = base_r;
            result.update.measurement_covariance(n, n) = base_r * factor->second.shares;
          }
        }
        if (inDiagnosticWindows(factor == filter.factors().end() ? 0 : factor->second.header_ns,
                                before.x.stamp_ns, windows))
          writeDiag(diag, "F5", "share", id, "LIDAR",
                  factor == filter.factors().end() ? 0 : factor->second.header_ns,
                  before.x.stamp_ns, result,
                  filter.cost().replay_samples_ns.empty() ? 0 :
                    filter.cost().replay_samples_ns.back(), &correction,
                  &p_before, &p_after,
                  factor == filter.factors().end() ? 0 :
                    static_cast<uint32_t>(factor->second.released),
                  factor == filter.factors().end() ? 0. :
                    static_cast<double>(factor->second.released) / factor->second.shares);
        if (factor != filter.factors().end() && factor->second.released >= factor->second.shares)
          it = pending.erase(it);
        else { it->second += 10000000LL; ++it; }
      } else { ++rejected; it = pending.erase(it); }
    }
  }
};
} // namespace

int main(int argc, char** argv) try
{
  if (argc < 4) {
    std::cerr << "usage: i8a3_replay TRACE_CSV SEED_OR_CHECKPOINTS_CSV OUT_PREFIX "
                 "[--duration-s=10] [--wall-timeout-s=3600] [--windows=START:END,...] "
                 "[--modes=A,F5,periodic_single,periodic_far_reference,"
                 "periodic_bounded,periodic_bounded_raw_hf_speed] [--checkpoint-ns=HEADER_NS]\n"
                 "window times are seconds after the selected seed Header; omitted means all output\n";
    return 2;
  }
  double duration_s = 10.;
  double wall_timeout_s = 3600.;
  std::string window_arg;
  int64_t checkpoint_ns = 0;
  std::set<std::string> modes{"A", "F5", "periodic_single", "periodic_far_reference",
      "periodic_bounded", "periodic_bounded_raw_hf_speed"};
  for (int i = 4; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg.rfind("--duration-s=", 0) == 0) duration_s = std::stod(arg.substr(13));
    else if (arg.rfind("--wall-timeout-s=", 0) == 0)
      wall_timeout_s = std::stod(arg.substr(17));
    else if (arg.rfind("--windows=", 0) == 0) window_arg = arg.substr(10);
    else if (arg.rfind("--modes=", 0) == 0) modes = parseModes(arg.substr(8));
    else if (arg.rfind("--checkpoint-ns=", 0) == 0)
      checkpoint_ns = std::stoll(arg.substr(16));
    else throw std::runtime_error("unknown option " + arg);
  }
  if (!(duration_s > 0.) || duration_s > 1200.)
    throw std::runtime_error("duration must be in (0,1200] seconds");
  if (!(wall_timeout_s > 0.) || wall_timeout_s > 7200.)
    throw std::runtime_error("wall timeout must be in (0,7200] seconds");

  ImuSample held;
  const Estimate seed = loadSeed(argv[2], held, checkpoint_ns);
  const auto windows = window_arg.empty() ? std::vector<TimeWindow>{} :
      parseWindows(window_arg, seed.x.stamp_ns);
  for (const auto& window : windows)
    if (window.end_s > duration_s)
      throw std::runtime_error("evaluation window extends beyond --duration-s");
  if (checkpoint_ns > 0)
    std::cerr << "selected TRACKING checkpoint ns=" << seed.x.stamp_ns << '\n';
  const Eigen::Vector3d imu_in_base(1.465, 0.172, 0.0403);
  const Eigen::Vector3d optical_in_imu(1.601, -0.172, 0.1487);
  const Eigen::Vector3d zero = Eigen::Vector3d::Zero();
  const Eigen::Matrix3d identity = Eigen::Matrix3d::Identity();
  const ImuNoise noise;
  DelayedReplay baseline(seed, held, noise, imu_in_base, zero, optical_in_imu, identity);
  baseline.setHorizon(500000000LL); // match I7-G A replay horizon

  using Config = PeriodicFusionCandidate::Config;
  std::vector<Periodic> candidates;
  auto add = [&](const std::string& name, Config::ReuseMode pose,
                 Config::ReuseMode speed, SensorEvent::RobustMode robust,
                 Config::VelocityMode velocity_mode = Config::VelocityMode::PeriodicCache) {
    if (!modes.count(name)) return;
    Config config;
    config.reuse_mode = pose;
    config.velocity_reuse_mode = speed;
    config.velocity_mode = velocity_mode;
    config.robust_mode = robust;
    config.tick_phase_ns = 0;
    candidates.push_back({name, std::make_unique<PeriodicFusionCandidate>(
        seed, held, noise, imu_in_base, zero, optical_in_imu, identity, config)});
  };
  add("periodic_single", Config::ReuseMode::SingleUse,
      Config::ReuseMode::SingleUse, SensorEvent::RobustMode::RawGateConservative);
  add("periodic_far_reference", Config::ReuseMode::FarReferenceRepeated,
      Config::ReuseMode::FarReferenceRepeated, SensorEvent::RobustMode::FarReference);
  add("periodic_bounded", Config::ReuseMode::BoundedInformation,
      Config::ReuseMode::SingleUse, SensorEvent::RobustMode::RawGateConservative);
  add("periodic_bounded_raw_hf_speed", Config::ReuseMode::BoundedInformation,
      Config::ReuseMode::SingleUse, SensorEvent::RobustMode::RawGateConservative,
      Config::VelocityMode::RawHeaderSingleUse);
  F5 f5(seed, held, noise, imu_in_base, optical_in_imu);

  std::ifstream trace(argv[1]);
  const std::string prefix = argv[3];
  std::ofstream states(prefix + ".states.csv"), diagnostics(prefix + ".diagnostics.csv"),
                summary(prefix + ".summary.csv"),
                observation_updates(prefix + ".observation_updates.csv");
  std::ofstream reconstruction(prefix + ".reconstruction.csv");
  if (!trace || !states || !diagnostics || !summary || !reconstruction ||
      !observation_updates)
    throw std::runtime_error("cannot open trace or output files");
  std::string header, line;
  if (!std::getline(trace, header)) throw std::runtime_error("missing trace header");
  const auto index = columns(header);
  states << std::setprecision(17); diagnostics << std::setprecision(17);
  summary << std::setprecision(17); reconstruction << std::setprecision(17);
  writeStateHeader(states); writeDiagHeader(diagnostics);
  observation_updates << "channel,event_id,header_ns,frontier_before_ns,frontier_after_ns,"
      "frontier_age_ms,replayed,committed,update_accepted,reason,update_available,nis,raw_nis,"
      "dp_imu_map_x,dp_imu_map_y,dp_imu_map_z,dp_base_body_forward,dp_base_body_lateral,"
      "dp_base_body_z,dv_map_x,dv_map_y,dv_map_z,dtheta_right_x,dtheta_right_y,dtheta_right_z,"
      "dbg_x,dbg_y,dbg_z,dba_x,dba_y,dba_z,P_before_225,P_after_225,H,innovation,"
      "raw_innovation,R_update,R_gate,S,R_before_9,imu_in_base_xyz\n";
  reconstruction << "metric,value\n";
  summary << "mode,rows,accepted_mismatch,fused_mismatch,max_state_position_error_m,"
        "max_state_velocity_error_mps,imu_refusals,raw_velocity_refusals,"
        "cache_drops,updates_attempted,"
        "accepted_updates,tick_compute_total_ns\n";

  uint64_t rows = 0, accepted_mismatch = 0, fused_mismatch = 0;
  uint64_t a_updates = 0, a_accepted_updates = 0;
  double max_position_error = 0., max_velocity_error = 0.;
  double max_attitude_error = 0., max_gyro_bias_error = 0., max_accel_bias_error = 0.;
  double max_covariance_abs_error = 0.;
  uint64_t covariance_rows_compared = 0;
  int64_t end_ns = seed.x.stamp_ns + static_cast<int64_t>(duration_s * 1e9);
  int64_t next_a_tick = ((seed.x.stamp_ns / 10000000LL) + 1) * 10000000LL;
  int64_t next_f_tick = next_a_tick;
  auto stateCorrection = [](const Estimate& before, const Estimate& after) {
    Eigen::Matrix<double, 15, 1> correction = Eigen::Matrix<double, 15, 1>::Zero();
    correction.segment<3>(0) = after.x.p - before.x.p;
    correction.segment<3>(3) = after.x.v - before.x.v;
    correction.segment<3>(6) = so3Log(before.x.R.transpose() * after.x.R);
    correction.segment<3>(9) = after.x.bg - before.x.bg;
    correction.segment<3>(12) = after.x.ba - before.x.ba;
    return correction;
  };

  std::ifstream covariance(std::string(argv[1]) + ".covariance.csv");
  std::string covariance_header, covariance_line;
  std::map<std::string, size_t> covariance_index;
  bool have_covariance = static_cast<bool>(covariance) &&
                         static_cast<bool>(std::getline(covariance, covariance_header));
  if (have_covariance) covariance_index = columns(covariance_header);
  std::unique_ptr<CsvRow> covariance_row;
  auto advanceCovariance = [&]() {
    covariance_row.reset();
    while (std::getline(covariance, covariance_line)) {
      if (covariance_line.empty()) continue;
      covariance_row = std::make_unique<CsvRow>(CsvRow{covariance_index,
                                                        split(covariance_line)});
      return;
    }
  };
  if (have_covariance) advanceCovariance();
  const auto wall_start = Clock::now();
  uint64_t next_progress = 50000;
  bool timed_out = false;

  while (std::getline(trace, line)) {
    if (std::chrono::duration<double>(Clock::now() - wall_start).count() >= wall_timeout_s) {
      timed_out = true;
      break;
    }
    if (line.empty()) continue;
    CsvRow row{index, split(line)};
    const int64_t stamp = row.i("event_stamp_ns");
    if (row.i("frontier_before_ns") < seed.x.stamp_ns) continue;
    if (stamp > end_ns) break;
    ++rows;
    const int type = static_cast<int>(row.i("type"));
    const uint64_t id = static_cast<uint64_t>(row.i("event_id"));
    const int64_t reported_frontier = row.i("frontier_after_ns");
    EventData payload;
    if (type == 0) {
      ImuSample z; z.stamp_ns = stamp;
      z.omega = {row.d("payload0"), row.d("payload1"), row.d("payload2")};
      z.force = {row.d("payload3"), row.d("payload4"), row.d("payload5")}; payload = z;
    } else if (type == 1) {
      LidarPoseMeasurement z; z.stamp_ns = stamp;
      z.p_base = {row.d("payload0"), row.d("payload1"), row.d("payload2")};
      z.R_base = Eigen::Quaterniond(row.d("payload6"), row.d("payload3"),
          row.d("payload4"), row.d("payload5")).normalized().toRotationMatrix(); payload = z;
    } else if (type == 3) {
      OpticalVelocityMeasurement z; z.stamp_ns = stamp;
      z.xy = {row.d("payload0"), row.d("payload1")}; z.variance = row.d("payload2");
      z.status_good = row.d("payload3") > .5; z.use_x = row.d("payload4") > .5;
      z.use_y = row.d("payload5") > .5; payload = z;
    } else if (type == 4) {
      WheelVelocityMeasurement z; z.stamp_ns = stamp;
      z.speed_m_s = row.d("payload0"); z.variance = row.d("payload1");
      z.valid = row.d("payload2") > .5; payload = z;
    } else continue;

    const Estimate before_a = baseline.current();
    const auto begin_a = Clock::now();
    ObservationUpdateTrace observation_trace;
    const bool capture_observation = modes.count("A") && type != 0 && inWindows(stamp, windows);
    const ReplayResult a_result = baseline.ingest({stamp, id, payload},
        capture_observation ? &observation_trace : nullptr);
    const uint64_t a_ns = static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
        Clock::now() - begin_a).count());
    if (a_result.accepted != (row.i("accepted") != 0)) ++accepted_mismatch;
    if (type != 0 && a_result.update.accepted != (row.i("fused") != 0)) ++fused_mismatch;
    if (type != 0) {
      ++a_updates;
      if (a_result.update.accepted) ++a_accepted_updates;
    }
    const Estimate after_a = baseline.current();
    if (capture_observation)
      writeObservationUpdate(observation_updates,
          type == 3 ? (std::get<OpticalVelocityMeasurement>(payload).use_x &&
                       std::get<OpticalVelocityMeasurement>(payload).use_y ? "KISTLER_VX_VY" :
                       (std::get<OpticalVelocityMeasurement>(payload).use_x ? "KISTLER_VX" :
                                                                             "KISTLER_VY"))
                    : row.s("source"), id, stamp,
          before_a.x.stamp_ns, after_a.x.stamp_ns, a_result.replayed,
          a_result, observation_trace, imu_in_base);
    max_position_error = std::max(max_position_error,
        (after_a.x.p - Eigen::Vector3d(row.d("px"), row.d("py"), row.d("pz"))).norm());
    max_velocity_error = std::max(max_velocity_error,
        (after_a.x.v - Eigen::Vector3d(row.d("vx"), row.d("vy"), row.d("vz"))).norm());
    const Eigen::Quaterniond trace_q(row.d("qw"), row.d("qx"), row.d("qy"), row.d("qz"));
    max_attitude_error = std::max(max_attitude_error,
        so3Log(trace_q.normalized().toRotationMatrix().transpose() * after_a.x.R).norm());
    max_gyro_bias_error = std::max(max_gyro_bias_error,
        (after_a.x.bg - Eigen::Vector3d(row.d("bgx"), row.d("bgy"), row.d("bgz"))).norm());
    max_accel_bias_error = std::max(max_accel_bias_error,
        (after_a.x.ba - Eigen::Vector3d(row.d("bax"), row.d("bay"), row.d("baz"))).norm());
    if (have_covariance) {
      const int64_t event_row = row.i("row");
      while (covariance_row && covariance_row->i("event_row") < event_row) advanceCovariance();
      if (covariance_row && covariance_row->i("event_row") == event_row) {
        double error = 0.;
        for (int n = 0; n < 225; ++n)
          error = std::max(error, std::abs(after_a.P(n / 15, n % 15) -
                                           covariance_row->d("P" + std::to_string(n))));
        max_covariance_abs_error = std::max(max_covariance_abs_error, error);
        ++covariance_rows_compared;
        advanceCovariance();
      }
    }
    Eigen::Matrix<double, 15, 1> a_correction = Eigen::Matrix<double, 15, 1>::Zero();
    a_correction.segment<3>(0) = after_a.x.p - before_a.x.p;
    a_correction.segment<3>(3) = after_a.x.v - before_a.x.v;
    a_correction.segment<3>(6) = so3Log(before_a.x.R.transpose() * after_a.x.R);
    a_correction.segment<3>(9) = after_a.x.bg - before_a.x.bg;
    a_correction.segment<3>(12) = after_a.x.ba - before_a.x.ba;
    const Eigen::Matrix<double, 15, 1> a_p_before = before_a.P.diagonal();
    const Eigen::Matrix<double, 15, 1> a_p_after = after_a.P.diagonal();
    if (modes.count("A") && inDiagnosticWindows(stamp, reported_frontier, windows))
      writeDiag(diagnostics, "A", "physical", id, row.s("source"), stamp, stamp,
          a_result, a_ns, &a_correction, &a_p_before, &a_p_after,
          a_result.update.accepted ? 1U : 0U,
          a_result.update.accepted ? 1.0 : 0.0);

    if (type == 0) {
      const auto& z = std::get<ImuSample>(payload);
      if (modes.count("F5")) {
        const bool advanced = f5.filter.advance(f5.held, z);
        if (advanced) f5.held = z;
        else { ++f5.imu_refusals; }
      }
      for (auto& candidate : candidates) {
        const ReplayResult result = candidate.filter->ingestImu(z);
        if (!result.accepted) {
          ++candidate.imu_refusals;
          if (inDiagnosticWindows(stamp, reported_frontier, windows))
            writeDiag(diagnostics, candidate.name, "input", id,
                      "IMU", stamp, stamp, result, 0);
        }
      }
    } else if (type == 1) {
      const auto& z = std::get<LidarPoseMeasurement>(payload);
      if (modes.count("F5")) {
        i7f::PoseFactor factor; factor.id = id; factor.header_ns = stamp;
        factor.z = z; factor.shares = 5;
        if (f5.filter.schedule(factor)) f5.pending[id] = reported_frontier;
        else ++f5.rejected;
      }
      const std::array<double, 6> variance{0.25, 0.25, 0.25,
          0.00030461741978670857, 0.00030461741978670857, 0.00030461741978670857};
      for (auto& candidate : candidates) {
        const bool cached = candidate.filter->cacheLidar(z, variance);
        if (!cached) {
          ++candidate.cache_drops;
          if (inDiagnosticWindows(stamp, reported_frontier, windows))
            writeDiag(diagnostics, candidate.name, "cache", id, "LIDAR", stamp, stamp,
                {false, "INVALID_OR_DUPLICATE_PHYSICAL_HEADER", 0, {}}, 0);
        }
      }
    } else if (type == 3) {
      const auto& z = std::get<OpticalVelocityMeasurement>(payload);
      if (modes.count("F5")) {
        const Estimate before = f5.filter.current();
        const bool accepted = f5.filter.updateOptical(z);
        const Estimate after = f5.filter.current();
        if (!accepted) ++f5.speed_refusals;
        ReplayResult result; result.accepted = accepted; result.update.accepted = accepted;
        result.reason = accepted ? "F5_RAW_HEADER_SPEED_ACCEPTED" :
            "F5_RAW_HEADER_SPEED_REFUSED";
        const auto correction = stateCorrection(before, after);
        const Eigen::Matrix<double, 15, 1> pb = before.P.diagonal(), pa = after.P.diagonal();
        if (inDiagnosticWindows(stamp, reported_frontier, windows))
          writeDiag(diagnostics, "F5", "input", id, "KISTLER", stamp, stamp,
                    result, 0, &correction, &pb, &pa, accepted ? 1U : 0U,
                    accepted ? 1.0 : 0.0);
      }
      for (auto& candidate : candidates) {
        const Estimate before = candidate.filter->current();
        const auto start = Clock::now();
        ReplayResult result;
        if (candidate.name == "periodic_bounded_raw_hf_speed")
          result = candidate.filter->ingestOpticalHeader(z);
        else {
          const bool cached = candidate.filter->cacheOptical(z);
          result = {cached, cached ? "CACHED_FOR_PERIODIC_TICK" :
                                  "INVALID_OR_DUPLICATE_PHYSICAL_HEADER", 0, {}};
        }
        if (!result.accepted) {
          if (candidate.name == "periodic_bounded_raw_hf_speed") {
            ++candidate.raw_velocity_refusals;
          }
          ++candidate.cache_drops;
        }
        const Estimate after = candidate.filter->current();
        const uint64_t elapsed_ns = static_cast<uint64_t>(std::chrono::duration_cast<
            std::chrono::nanoseconds>(Clock::now() - start).count());
        const auto correction = stateCorrection(before, after);
        const Eigen::Matrix<double, 15, 1> pb = before.P.diagonal(), pa = after.P.diagonal();
        if (inDiagnosticWindows(stamp, reported_frontier, windows))
          writeDiag(diagnostics, candidate.name, "input", id, "KISTLER", stamp,
                    stamp, result, elapsed_ns, &correction, &pb, &pa,
                    result.update.accepted ? 1U : 0U,
                    result.update.accepted ? 1.0 : 0.0);
      }
    } else if (type == 4) {
      const auto& z = std::get<WheelVelocityMeasurement>(payload);
      if (modes.count("F5")) {
        const Estimate before = f5.filter.current();
        const bool accepted = f5.filter.updateWheel(z);
        const Estimate after = f5.filter.current();
        if (!accepted) ++f5.speed_refusals;
        ReplayResult result; result.accepted = accepted; result.update.accepted = accepted;
        result.reason = accepted ? "F5_RAW_HEADER_SPEED_ACCEPTED" :
            "F5_RAW_HEADER_SPEED_REFUSED";
        const auto correction = stateCorrection(before, after);
        const Eigen::Matrix<double, 15, 1> pb = before.P.diagonal(), pa = after.P.diagonal();
        if (inDiagnosticWindows(stamp, reported_frontier, windows))
          writeDiag(diagnostics, "F5", "input", id, "WHEEL", stamp, stamp,
                    result, 0, &correction, &pb, &pa, accepted ? 1U : 0U,
                    accepted ? 1.0 : 0.0);
      }
      for (auto& candidate : candidates) {
        const Estimate before = candidate.filter->current();
        const auto start = Clock::now();
        ReplayResult result;
        if (candidate.name == "periodic_bounded_raw_hf_speed")
          result = candidate.filter->ingestWheelHeader(z);
        else {
          const bool cached = candidate.filter->cacheWheel(z);
          result = {cached, cached ? "CACHED_FOR_PERIODIC_TICK" :
                                  "INVALID_OR_DUPLICATE_PHYSICAL_HEADER", 0, {}};
        }
        if (!result.accepted) {
          if (candidate.name == "periodic_bounded_raw_hf_speed") {
            ++candidate.raw_velocity_refusals;
          }
          ++candidate.cache_drops;
        }
        const Estimate after = candidate.filter->current();
        const uint64_t elapsed_ns = static_cast<uint64_t>(std::chrono::duration_cast<
            std::chrono::nanoseconds>(Clock::now() - start).count());
        const auto correction = stateCorrection(before, after);
        const Eigen::Matrix<double, 15, 1> pb = before.P.diagonal(), pa = after.P.diagonal();
        if (inDiagnosticWindows(stamp, reported_frontier, windows))
          writeDiag(diagnostics, candidate.name, "input", id, "WHEEL", stamp,
                    stamp, result, elapsed_ns, &correction, &pb, &pa,
                    result.update.accepted ? 1U : 0U,
                    result.update.accepted ? 1.0 : 0.0);
      }
    }

    if (modes.count("F5")) {
      f5.release(reported_frontier, diagnostics, windows);
      while (next_f_tick <= reported_frontier) {
        Estimate sample;
        if (!f5.filter.at(next_f_tick, sample)) break;
        ImuSample sample_imu;
        Estimate a_sample;
        if (inWindows(next_f_tick, windows) &&
            baseline.atAfterEvents(next_f_tick, a_sample, &sample_imu))
          writeState(states, "F5", next_f_tick, reported_frontier, sample,
                     sample_imu, imu_in_base, 0, 0);
        next_f_tick += 10000000LL;
      }
      if (reported_frontier - seed.x.stamp_ns > 500000000LL)
        (void)f5.filter.pruneBefore(reported_frontier - 500000000LL);
    }
    if (a_result.accepted) {
      while (next_a_tick <= reported_frontier) {
        Estimate a_sample; ImuSample sample_imu;
        if (inWindows(next_a_tick, windows) &&
            baseline.atAfterEvents(next_a_tick, a_sample, &sample_imu))
          writeState(states, "A", next_a_tick, reported_frontier, a_sample,
                     sample_imu, imu_in_base, 0, a_ns);
        next_a_tick += 10000000LL;
      }
    }
    for (auto& candidate : candidates) {
      while (true) {
        static std::map<std::string, int64_t> next_ticks;
        if (!next_ticks.count(candidate.name))
          next_ticks[candidate.name] = ((seed.x.stamp_ns / 10000000LL) + 1) * 10000000LL;
        int64_t& next_tick = next_ticks[candidate.name];
        if (next_tick > reported_frontier) break;
        const auto begin = Clock::now();
        auto result = candidate.filter->tick(next_tick);
        const uint64_t compute_ns = static_cast<uint64_t>(std::chrono::duration_cast<
            std::chrono::nanoseconds>(Clock::now() - begin).count());
        if (!result.advanced) break;
        candidate.tick_compute_ns += compute_ns;
        candidate.cache_drops += result.cache_drops.size();
        for (const auto& drop : result.cache_drops) {
          ReplayResult dropped{false, drop.reason, 0, {}};
          if (inDiagnosticWindows(drop.physical_header_ns, next_tick, windows))
            writeDiag(diagnostics, candidate.name, "cache_drop", 0,
                      drop.channel, drop.physical_header_ns, next_tick, dropped, 0);
        }
        if (modes.count(candidate.name) && inWindows(next_tick, windows)) {
          ImuSample candidate_imu;
          candidate_imu.stamp_ns = next_tick;
          candidate_imu.omega = result.omega_body + result.posterior.x.bg;
          writeState(states, candidate.name, next_tick, reported_frontier,
              result.posterior, candidate_imu, imu_in_base,
              result.accepted_updates, compute_ns);
        }
        for (const auto& d : result.update_diagnostics) {
          if (inDiagnosticWindows(d.physical_header_ns, d.virtual_header_ns, windows))
            writeDiag(diagnostics, candidate.name, "virtual", 0, d.channel,
              d.physical_header_ns, d.virtual_header_ns, d.replay, d.compute_ns,
              &d.correction, &d.P_diagonal_before, &d.P_diagonal_after,
              d.channel == "LIDAR" ? result.physical_usage[0].accepted_shares :
              (d.channel == "KISTLER_VX" ? result.physical_usage[1].accepted_shares :
              (d.channel == "KISTLER_VY" ? result.physical_usage[2].accepted_shares :
              (d.channel == "WHEEL_VX" ? result.physical_usage[3].accepted_shares : 0))),
              d.channel == "LIDAR" ? result.physical_usage[0].nominal_precision_used :
              (d.channel == "KISTLER_VX" ? result.physical_usage[1].nominal_precision_used :
              (d.channel == "KISTLER_VY" ? result.physical_usage[2].nominal_precision_used :
              (d.channel == "WHEEL_VX" ? result.physical_usage[3].nominal_precision_used : 0.))));
          ++candidate.virtual_updates;
          if (d.replay.update.accepted) ++candidate.accepted_updates;
        }
        next_tick += 10000000LL;
      }
    }
    if (rows >= next_progress) {
      const double elapsed_s = std::chrono::duration<double>(Clock::now() - wall_start).count();
      std::cerr << "progress rows=" << rows << " trace_s="
                << static_cast<double>(stamp - seed.x.stamp_ns) / 1e9
                << " wall_s=" << elapsed_s << " A_mismatch=" << accepted_mismatch
                << '/' << fused_mismatch << '\n';
      states.flush(); diagnostics.flush(); summary.flush();
      next_progress += 50000;
    }
  }
  for (const auto& candidate : candidates)
    summary << candidate.name << ',' << rows << ',' << accepted_mismatch << ','
        << fused_mismatch << ',' << max_position_error << ',' << max_velocity_error
        << ',' << candidate.imu_refusals << ',' << candidate.raw_velocity_refusals << ','
        << candidate.cache_drops << ',' << candidate.virtual_updates << ',' << candidate.accepted_updates
        << ',' << candidate.tick_compute_ns << '\n';
  if (modes.count("A")) summary << "A," << rows << ',' << accepted_mismatch << ','
      << fused_mismatch << ',' << max_position_error << ',' << max_velocity_error
      << ",0,0,0," << a_updates
      << ',' << a_accepted_updates << ",0\n";
  if (modes.count("F5")) summary << "F5," << rows << ',' << accepted_mismatch << ','
      << fused_mismatch << ',' << max_position_error << ',' << max_velocity_error
      << ',' << f5.imu_refusals << ',' << f5.speed_refusals << ',' << f5.rejected
      << "," << f5.released << ',' << f5.released
      << ',' << f5.filter.cost().replay_ns << '\n';
  reconstruction << "rows," << rows << '\n'
      << "accepted_flag_mismatches," << accepted_mismatch << '\n'
      << "fused_flag_mismatches," << fused_mismatch << '\n'
      << "max_position_error_m," << max_position_error << '\n'
      << "max_velocity_error_mps," << max_velocity_error << '\n'
      << "max_attitude_error_rad," << max_attitude_error << '\n'
      << "max_gyro_bias_error_radps," << max_gyro_bias_error << '\n'
      << "max_accel_bias_error_mps2," << max_accel_bias_error << '\n'
      << "covariance_rows_compared," << covariance_rows_compared << '\n'
      << "max_covariance_abs_error," << max_covariance_abs_error << '\n'
      << "wall_timeout_reached," << (timed_out ? 1 : 0) << '\n';
  std::cerr << "processed rows=" << rows << " duration_s=" << duration_s
            << " A_accept_mismatch=" << accepted_mismatch
            << " A_fused_mismatch=" << fused_mismatch
            << " A_max_p_error=" << max_position_error
            << " A_max_v_error=" << max_velocity_error
            << " A_max_R_error=" << max_attitude_error
            << " A_max_bg_error=" << max_gyro_bias_error
            << " A_max_ba_error=" << max_accel_bias_error
            << " A_cov_rows=" << covariance_rows_compared
            << " A_max_P_error=" << max_covariance_abs_error
            << " timed_out=" << timed_out << '\n';
  if (timed_out) return 3;
  return 0;
} catch (const std::exception& e) {
  std::cerr << "i8a3_replay: " << e.what() << '\n';
  return 1;
}
