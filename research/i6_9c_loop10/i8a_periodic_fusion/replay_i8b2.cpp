#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <vector>

#include "converter_speed_filter.hpp"
#include "eskf_localizer/delayed_replay.hpp"

using namespace eskf_localizer;
namespace {
std::vector<std::string> split(const std::string& line)
{
  std::vector<std::string> out;
  std::stringstream stream(line);
  std::string value;
  while (std::getline(stream, value, ',')) out.push_back(value);
  return out;
}
std::map<std::string, size_t> makeColumns(const std::string& header)
{
  std::map<std::string, size_t> out;
  const auto names = split(header);
  for (size_t i = 0; i < names.size(); ++i) out.emplace(names[i], i);
  return out;
}
struct Row
{
  const std::map<std::string, size_t>& columns;
  std::vector<std::string> fields;
  double d(const std::string& key) const { return std::stod(fields.at(columns.at(key))); }
  int64_t i(const std::string& key) const { return std::stoll(fields.at(columns.at(key))); }
};
struct Window { double begin, end; };
std::vector<Window> parseWindows(const std::string& value)
{
  std::vector<Window> out;
  std::stringstream stream(value);
  std::string token;
  while (std::getline(stream, token, ',')) {
    const auto colon = token.find(':');
    if (colon == std::string::npos) throw std::runtime_error("window requires START:END");
    const Window w{std::stod(token.substr(0, colon)), std::stod(token.substr(colon + 1))};
    if (!(w.begin >= 0.) || !(w.end > w.begin)) throw std::runtime_error("invalid window");
    out.push_back(w);
  }
  return out;
}
bool selected(int64_t stamp, int64_t origin, const std::vector<Window>& windows)
{
  if (windows.empty()) return true;
  const double t = static_cast<double>(stamp - origin) * 1e-9;
  return std::any_of(windows.begin(), windows.end(), [t](const auto& w) {
    return t >= w.begin && t < w.end;
  });
}
Estimate loadSeed(const std::string& path, ImuSample& held)
{
  std::ifstream in(path);
  std::string header, line;
  if (!std::getline(in, header)) throw std::runtime_error("missing seed header");
  const auto c = makeColumns(header);
  if (!std::getline(in, line)) throw std::runtime_error("missing seed row");
  Row r{c, split(line)};
  Estimate e;
  e.x.stamp_ns = r.i("stamp_ns");
  e.x.p = {r.d("px"), r.d("py"), r.d("pz")};
  e.x.v = {r.d("vx"), r.d("vy"), r.d("vz")};
  e.x.R = Eigen::Quaterniond(r.d("qw"), r.d("qx"), r.d("qy"), r.d("qz"))
              .normalized().toRotationMatrix();
  e.x.bg = {r.d("bgx"), r.d("bgy"), r.d("bgz")};
  e.x.ba = {r.d("bax"), r.d("bay"), r.d("baz")};
  for (int n = 0; n < 225; ++n) e.P(n / 15, n % 15) = r.d("P" + std::to_string(n));
  held.stamp_ns = r.i("held_imu_stamp_ns");
  held.omega = {r.d("imu_wx"), r.d("imu_wy"), r.d("imu_wz")};
  held.force = {r.d("imu_fx"), r.d("imu_fy"), r.d("imu_fz")};
  return e;
}
void stateHeader(std::ostream& out)
{
  out << "mode,tick_ns,imu_frontier_ns,state_age_ns,base_px,base_py,base_pz,"
         "base_vx,base_vy,base_vz,omega_x,omega_y,omega_z,px,py,pz,vx,vy,vz,"
         "qx,qy,qz,qw,bgx,bgy,bgz,bax,bay,baz,accepted_updates,compute_ns";
  for (int n = 0; n < 225; ++n) out << ",P" << n;
  out << '\n';
}
void writeState(std::ostream& out, const char* mode, int64_t tick, int64_t frontier,
                const Estimate& e, const ImuSample& held,
                const Eigen::Vector3d& imu_in_base)
{
  const Eigen::Quaterniond q(e.x.R);
  const Eigen::Vector3d omega = held.omega - e.x.bg;
  const Eigen::Vector3d body_v = e.x.R.transpose() * e.x.v -
      omega.cross(imu_in_base);
  const Eigen::Vector3d base_p = e.x.p - e.x.R * imu_in_base;
  out << mode << ',' << tick << ',' << frontier << ',' << frontier - tick << ','
      << base_p.x() << ',' << base_p.y() << ',' << base_p.z() << ','
      << body_v.x() << ',' << body_v.y() << ',' << body_v.z() << ','
      << omega.x() << ',' << omega.y() << ',' << omega.z() << ','
      << e.x.p.x() << ',' << e.x.p.y() << ',' << e.x.p.z() << ','
      << e.x.v.x() << ',' << e.x.v.y() << ',' << e.x.v.z() << ','
      << q.x() << ',' << q.y() << ',' << q.z() << ',' << q.w() << ','
      << e.x.bg.x() << ',' << e.x.bg.y() << ',' << e.x.bg.z() << ','
      << e.x.ba.x() << ',' << e.x.ba.y() << ',' << e.x.ba.z() << ",0,0";
  for (int n = 0; n < 225; ++n) out << ',' << e.P(n / 15, n % 15);
  out << '\n';
}
}

int main(int argc, char** argv) try
{
  if (argc < 5) {
    std::cerr << "usage: i8b2_replay TRACE SEED OUT_PREFIX A|V1H|ADS|V1HDS|V1 "
                 "[--duration-s=1145] [--windows=836:870,...] [--wall-timeout-s=3600] "
                 "[--i8b3-stress]\n";
    return 2;
  }
  const std::string mode = argv[4];
  if (mode != "A" && mode != "V1H" && mode != "ADS" && mode != "V1HDS" && mode != "V1")
    throw std::runtime_error("mode must be A, V1H, ADS, V1HDS, or V1");
  double duration_s = 1145., timeout_s = 3600.;
  bool stress = false;
  std::string window_arg;
  for (int i = 5; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg.rfind("--duration-s=", 0) == 0) duration_s = std::stod(arg.substr(13));
    else if (arg == "--i8b3-stress") stress = true;
    else if (arg.rfind("--windows=", 0) == 0) window_arg = arg.substr(10);
    else if (arg.rfind("--wall-timeout-s=", 0) == 0) timeout_s = std::stod(arg.substr(17));
    else throw std::runtime_error("unknown option " + arg);
  }
  if (!(duration_s > 0.) || duration_s > 1200. || !(timeout_s > 0.) || timeout_s > 7200.)
    throw std::runtime_error("duration or timeout outside valid range");

  ImuSample held;
  const Estimate seed = loadSeed(argv[2], held);
  const auto windows = window_arg.empty() ? std::vector<Window>{} : parseWindows(window_arg);
  const Eigen::Vector3d imu_in_base(1.465, 0.172, 0.0403);
  const Eigen::Vector3d zero = Eigen::Vector3d::Zero();
  const Eigen::Vector3d optical_in_imu(1.601, -0.172, 0.1487);
  const Eigen::Matrix3d identity = Eigen::Matrix3d::Identity();
  ImuNoise noise;
  DelayedReplay a(seed, held, noise, imu_in_base, zero, optical_in_imu, identity);
  a.setHorizon(500000000LL);
  DelayedReplay candidate(seed, held, noise, imu_in_base, zero, optical_in_imu, identity);
  candidate.setHorizon(500000000LL);
  i8b2::ConverterSpeedFilter fx, fy;
  i8b2::ConverterSpeedFilter causal_fx, causal_fy;
  struct PendingKistler { int64_t stamp; uint64_t id; OpticalVelocityMeasurement z; };
  std::deque<PendingKistler> pending_kistler;
  uint64_t selected_id = 0, last_v1_id = 0;
  int64_t selected_stamp = 0, next_decimation = ((seed.x.stamp_ns / 10000000LL) + 1) * 10000000LL;
  double selected_raw_x = 0.0, selected_raw_y = 0.0;
  bool selected_use_x = false, selected_use_y = false;
  uint64_t candidate_velocity_updates = 0, candidate_velocity_accepts = 0;
  uint64_t unique_physical_ids = 0, repeated_physical_ids = 0, invalid_forecasts = 0;
  std::unordered_set<uint64_t> used_physical_ids;
  uint64_t overwritten_unfused_samples = 0;
  uint64_t selected_decimated = 0;

  std::ifstream trace(argv[1]);
  const std::string prefix = argv[3];
  std::ofstream states(prefix + ".states.csv"), calib(prefix + ".converter.csv"),
      predictions(prefix + ".predictions.csv"), events(prefix + ".events.csv"),
      updates(prefix + ".updates.csv"),
      summary(prefix + ".summary.csv");
  std::ofstream velocity_audit(prefix + ".velocity.csv");
  std::string header, line;
  if (!trace || !states || !calib || !predictions || !events || !updates || !summary ||
      !velocity_audit || !std::getline(trace, header))
    throw std::runtime_error("cannot open trace or output");
  const auto c = makeColumns(header);
  states << std::setprecision(17); calib << std::setprecision(17);
  updates << std::setprecision(17);
  events << std::setprecision(17); summary << std::setprecision(17);
  stateHeader(states);
  calib << "stamp_ns,frontier_ns,age_ms,use_x,use_y,raw_x,raw_y,filtered_x,filtered_y,"
           "forecast_x,forecast_y,Pxx,Pyy,forecast_Pxx,forecast_Pyy,innovation_x,"
           "innovation_y,HPHT_x,HPHT_y,A_accepted,A_nis\n";
  predictions << "output_stamp_ns,measurement_stamp_ns,age_ms,use_x,use_y,raw_measurement_x,"
                 "raw_measurement_y,predicted_x,predicted_y,Pxx,Pyy,innovation_x,innovation_y,"
                 "HPHT_x,HPHT_y,A_update_available\n";
  events << "mode,stamp_ns,source,accepted,fused,reason,nis,innovation,raw_innovation,"
            "R_update,Pdiag_before,Pdiag_after,compute_ns\n";
  updates << "mode,stamp_ns,source,accepted,reason,nis,raw_nis,dp_base_body_x,dp_base_body_y,"
             "dp_base_body_z,dv_map_x,dv_map_y,dv_map_z,dtheta_right_x,dtheta_right_y,"
             "dtheta_right_z,dbg_x,dbg_y,dbg_z,dba_x,dba_y,dba_z,Pdiag_before,Pdiag_after,"
             "Ppv_before,Ppv_after,PpTheta_before,PpTheta_after,H,innovation,R,HPHT\n";
  velocity_audit << std::setprecision(17)
      << "mode,physical_id,measurement_stamp_ns,fusion_stamp_ns,age_ms,raw_vx,raw_vy,"
         "filtered_vx,filtered_vy,used_vx,used_vy,accepted,raw_nis,reason\n";
  auto writeEvent = [&](const char* which, int64_t stamp, const std::string& source,
                        const ReplayResult& r, uint64_t ns,
                        const Eigen::Matrix<double, 15, 1>* before,
                        const Eigen::Matrix<double, 15, 1>* after) {
    events << which << ',' << stamp << ',' << source << ',' << r.accepted << ','
        << r.update.accepted << ',' << (r.update.reason.empty() ? r.reason : r.update.reason)
        << ',' << r.update.nis << ',';
    for (Eigen::Index i = 0; i < r.update.innovation.size(); ++i)
      events << (i ? ";" : "") << r.update.innovation[i];
    events << ',';
    for (Eigen::Index i = 0; i < r.update.raw_innovation.size(); ++i)
      events << (i ? ";" : "") << r.update.raw_innovation[i];
    events << ',';
    for (Eigen::Index i = 0; i < r.update.measurement_covariance.rows(); ++i)
      events << (i ? ";" : "") << r.update.measurement_covariance(i, i);
    events << ',';
    if (before) for (int i = 0; i < 15; ++i) events << (i ? ";" : "") << (*before)[i];
    events << ',';
    if (after) for (int i = 0; i < 15; ++i) events << (i ? ";" : "") << (*after)[i];
    events << ',' << ns << '\n';
  };
  auto writeUpdate = [&](const char* which, int64_t stamp, const std::string& source,
                         const ReplayResult& result,
                         const ObservationUpdateTrace& trace_update) {
    if (!trace_update.available) return;
    const auto& before = trace_update.before;
    const auto& after = trace_update.after;
    const Eigen::Vector3d dp_base_map =
        (after.x.p - after.x.R * imu_in_base) - (before.x.p - before.x.R * imu_in_base);
    const Eigen::Vector3d dp_body = before.x.R.transpose() * dp_base_map;
    const Eigen::Vector3d dv = after.x.v - before.x.v;
    const Eigen::Vector3d dtheta = so3Log(before.x.R.transpose() * after.x.R);
    const Eigen::Vector3d dbg = after.x.bg - before.x.bg;
    const Eigen::Vector3d dba = after.x.ba - before.x.ba;
    updates << which << ',' << stamp << ',' << source << ',' << result.update.accepted << ','
        << (result.update.reason.empty() ? result.reason : result.update.reason) << ','
        << result.update.nis << ',' << result.update.raw_nis << ','
        << dp_body.x() << ',' << dp_body.y() << ',' << dp_body.z() << ','
        << dv.x() << ',' << dv.y() << ',' << dv.z() << ','
        << dtheta.x() << ',' << dtheta.y() << ',' << dtheta.z() << ','
        << dbg.x() << ',' << dbg.y() << ',' << dbg.z() << ','
        << dba.x() << ',' << dba.y() << ',' << dba.z() << ',';
    for (int i = 0; i < 15; ++i) updates << (i ? ";" : "") << before.P(i, i);
    updates << ',';
    for (int i = 0; i < 15; ++i) updates << (i ? ";" : "") << after.P(i, i);
    updates << ',';
    for (int r = 0; r < 3; ++r) for (int c = 3; c < 6; ++c)
      updates << ((r || c != 3) ? ";" : "") << before.P(r, c);
    updates << ',';
    for (int r = 0; r < 3; ++r) for (int c = 3; c < 6; ++c)
      updates << ((r || c != 3) ? ";" : "") << after.P(r, c);
    updates << ',';
    for (int r = 0; r < 3; ++r) for (int c = 6; c < 9; ++c)
      updates << ((r || c != 6) ? ";" : "") << before.P(r, c);
    updates << ',';
    for (int r = 0; r < 3; ++r) for (int c = 6; c < 9; ++c)
      updates << ((r || c != 6) ? ";" : "") << after.P(r, c);
    auto write_matrix = [&](const Eigen::MatrixXd& m) {
      for (Eigen::Index r = 0; r < m.rows(); ++r)
        for (Eigen::Index c = 0; c < m.cols(); ++c)
          updates << ((r || c) ? ";" : "") << m(r, c);
    };
    updates << ','; write_matrix(trace_update.observation.H);
    updates << ',';
    for (Eigen::Index i = 0; i < result.update.innovation.size(); ++i)
      updates << (i ? ";" : "") << result.update.innovation[i];
    updates << ','; write_matrix(result.update.measurement_covariance);
    updates << ','; write_matrix(result.update.projected_state_covariance);
    updates << '\n';
  };

  uint64_t rows = 0, a_accept_mismatch = 0, a_fused_mismatch = 0;
  uint64_t v1_accept_mismatch = 0, v1_updates = 0, v1_fused = 0;
  double max_a_dp = 0., max_a_dv = 0., max_a_dR = 0., max_a_dbg = 0., max_a_dba = 0.;
  double max_dp = 0., max_dv = 0., max_dR = 0., max_dP = 0.;
  int64_t end_ns = seed.x.stamp_ns + static_cast<int64_t>(duration_s * 1e9);
  int64_t next_tick = ((seed.x.stamp_ns / 10000000LL) + 1) * 10000000LL;
  int64_t next_candidate_state_tick = next_tick;
  const auto wall_start = std::chrono::steady_clock::now();
  bool timed_out = false;
  while (std::getline(trace, line)) {
    if (std::chrono::duration<double>(std::chrono::steady_clock::now() - wall_start).count() > timeout_s) {
      timed_out = true; break;
    }
    if (line.empty()) continue;
    Row row{c, split(line)};
    const int64_t stamp = row.i("event_stamp_ns");
    if (row.i("frontier_before_ns") < seed.x.stamp_ns) continue;
    if (stamp > end_ns) break;
    ++rows;
    const int type = static_cast<int>(row.i("type"));
    const uint64_t id = static_cast<uint64_t>(row.i("event_id"));
    const int64_t frontier = row.i("frontier_after_ns");
    const double relative_s = (stamp - seed.x.stamp_ns) * 1e-9;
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
      // Isolated offline stress: induce a lateral state error with a short,
      // physically plausible pose bias, then resume the original fixed NDT.
      if (stress && relative_s >= 840. && relative_s < 840.3) {
        z.p_base += z.R_base * Eigen::Vector3d(0., 0.3, 0.);
        payload = z;
      }
      if (stress && relative_s >= 1030. && relative_s < 1030.5) continue;
    } else if (type == 3) {
      if (stress && relative_s >= 925. && relative_s < 926.2) continue;
      OpticalVelocityMeasurement z; z.stamp_ns = stamp;
      z.xy = {row.d("payload0"), row.d("payload1")}; z.variance = row.d("payload2");
      z.status_good = row.d("payload3") > .5; z.use_x = row.d("payload4") > .5;
      z.use_y = row.d("payload5") > .5; payload = z;
      if (stress && relative_s >= 895. && relative_s < 895.2) {
        z.xy.y() += 0.5;
        payload = z;
      }
      if (z.status_good) {
        fx.push(stamp, z.xy.x()); fy.push(stamp, z.xy.y());
        pending_kistler.push_back({stamp, id, z});
      }
    } else if (type == 4) {
      WheelVelocityMeasurement z; z.stamp_ns = stamp; z.speed_m_s = row.d("payload0");
      z.variance = row.d("payload1"); z.valid = row.d("payload2") > .5; payload = z;
    } else continue;

    ObservationUpdateTrace a_trace;
    const bool trace_update = type != 0 && selected(stamp, seed.x.stamp_ns, windows);
    const auto start_a = std::chrono::steady_clock::now();
    const ReplayResult a_result = a.ingest({stamp, id, payload}, trace_update ? &a_trace : nullptr);
    const uint64_t a_ns = static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now() - start_a).count());
    const Estimate a_after = a.current();
    const std::string event_source = row.fields[c.at("source")];
    if (trace_update) writeUpdate("A", stamp, event_source, a_result, a_trace);
    if (a_result.accepted != (row.i("accepted") != 0)) ++a_accept_mismatch;
    if (type != 0 && a_result.update.accepted != (row.i("fused") != 0)) ++a_fused_mismatch;
    max_a_dp = std::max(max_a_dp, (a_after.x.p - Eigen::Vector3d(
        row.d("px"), row.d("py"), row.d("pz"))).norm());
    max_a_dv = std::max(max_a_dv, (a_after.x.v - Eigen::Vector3d(
        row.d("vx"), row.d("vy"), row.d("vz"))).norm());
    const Eigen::Quaterniond trace_q(row.d("qw"), row.d("qx"), row.d("qy"), row.d("qz"));
    max_a_dR = std::max(max_a_dR, so3Log(trace_q.normalized().toRotationMatrix().transpose() *
                                         a_after.x.R).norm());
    max_a_dbg = std::max(max_a_dbg, (a_after.x.bg - Eigen::Vector3d(
        row.d("bgx"), row.d("bgy"), row.d("bgz"))).norm());
    max_a_dba = std::max(max_a_dba, (a_after.x.ba - Eigen::Vector3d(
        row.d("bax"), row.d("bay"), row.d("baz"))).norm());
    if (type == 3 && trace_update && a_trace.available) {
      const auto& raw = std::get<OpticalVelocityMeasurement>(payload);
      const auto sample_x = fx.atMeasurementTime(), sample_y = fy.atMeasurementTime();
      const auto forecast_x = fx.predictAt(frontier), forecast_y = fy.predictAt(frontier);
      const auto& obs = a_trace.observation;
      const Eigen::Vector2d delta(sample_x.velocity - raw.xy.x(), sample_y.velocity - raw.xy.y());
      Eigen::VectorXd residual_delta(obs.residual.size());
      Eigen::Index measurement_row = 0;
      if (raw.use_x) residual_delta[measurement_row++] = delta.x();
      if (raw.use_y) residual_delta[measurement_row++] = delta.y();
      const Eigen::VectorXd residual = obs.residual + residual_delta;
      const Eigen::MatrixXd hpht = obs.H * a_trace.before.P * obs.H.transpose();
      const int ix = raw.use_x ? 0 : -1, iy = raw.use_y ? (raw.use_x ? 1 : 0) : -1;
      calib << stamp << ',' << frontier << ',' << (frontier - stamp) * 1e-6 << ','
          << raw.use_x << ',' << raw.use_y << ',' << raw.xy.x() << ',' << raw.xy.y() << ','
          << sample_x.velocity << ',' << sample_y.velocity << ','
          << forecast_x.velocity << ',' << forecast_y.velocity << ','
          << sample_x.variance << ',' << sample_y.variance << ','
          << forecast_x.variance << ',' << forecast_y.variance << ','
          << (ix >= 0 ? residual[ix] : std::numeric_limits<double>::quiet_NaN()) << ','
          << (iy >= 0 ? residual[iy] : std::numeric_limits<double>::quiet_NaN()) << ','
          << (ix >= 0 ? hpht(ix, ix) : std::numeric_limits<double>::quiet_NaN()) << ','
          << (iy >= 0 ? hpht(iy, iy) : std::numeric_limits<double>::quiet_NaN()) << ','
          << a_result.update.accepted << ',' << a_result.update.raw_nis << '\n';
    }
    if (type != 0 && selected(stamp, seed.x.stamp_ns, windows))
      writeEvent("A", stamp, row.fields[c.at("source")], a_result, a_ns, nullptr, nullptr);

    if (mode != "A" && type != 3) {
      SensorEvent v1_event{stamp, id, payload};
      const Estimate v1_before = candidate.current();
      const auto start_v1 = std::chrono::steady_clock::now();
      ObservationUpdateTrace v1_trace;
      const bool capture_v1 = type != 0 && selected(stamp, seed.x.stamp_ns, windows);
      const ReplayResult v1_result = candidate.ingest(v1_event, capture_v1 ? &v1_trace : nullptr);
      const uint64_t v1_ns = static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::steady_clock::now() - start_v1).count());
      const Estimate v1_after = candidate.current();
      if (capture_v1) writeUpdate(mode.c_str(), stamp, event_source, v1_result, v1_trace);
      if (type != 0) {
        ++v1_updates;
        if (v1_result.update.accepted) ++v1_fused;
        if (v1_result.accepted != a_result.accepted) ++v1_accept_mismatch;
      }
      Eigen::Matrix<double, 15, 1> pb = v1_before.P.diagonal(), pa = v1_after.P.diagonal();
      if (type != 0 && selected(stamp, seed.x.stamp_ns, windows))
        writeEvent(mode.c_str(), stamp, row.fields[c.at("source")], v1_result, v1_ns, &pb, &pa);
      max_dp = std::max(max_dp, (v1_after.x.p - a_after.x.p).norm());
      max_dv = std::max(max_dv, (v1_after.x.v - a_after.x.v).norm());
      max_dR = std::max(max_dR, so3Log(a_after.x.R.transpose() * v1_after.x.R).norm());
      max_dP = std::max(max_dP, (v1_after.P - a_after.P).cwiseAbs().maxCoeff());
    }

    if (type == 3 && mode != "A") {
      const auto& raw = std::get<OpticalVelocityMeasurement>(payload);
      if (mode == "V1H" && raw.status_good) {
        auto z = raw; z.xy = {fx.atMeasurementTime().velocity, fy.atMeasurementTime().velocity};
        z.variance = 0.26;
        SensorEvent event{stamp, id | (uint64_t{1} << 63), z};
        ObservationUpdateTrace tr;
        const auto result = candidate.ingest(event, selected(stamp, seed.x.stamp_ns, windows) ? &tr : nullptr);
        ++candidate_velocity_updates;
        if (used_physical_ids.insert(id).second) ++unique_physical_ids;
        else ++repeated_physical_ids;
        if (result.update.accepted) ++candidate_velocity_accepts;
        if (selected(stamp, seed.x.stamp_ns, windows))
          writeUpdate(mode.c_str(), stamp, "KISTLER_FILTERED_HEADER", result, tr);
        velocity_audit << mode << ',' << id << ',' << stamp << ',' << stamp << ",0," << raw.xy.x() << ',' << raw.xy.y()
          << ',' << z.xy.x() << ',' << z.xy.y() << ',' << z.xy.x() << ',' << z.xy.y() << ','
          << result.update.accepted << ',' << result.update.raw_nis << ',' << result.update.reason << '\n';
      }
      if ((mode == "ADS" || mode == "V1HDS") && raw.status_good && stamp >= next_decimation) {
        do { next_decimation += 10000000LL; } while (stamp >= next_decimation);
        ++selected_decimated;
        auto z = raw;
        if (mode == "V1HDS") z.xy = {fx.atMeasurementTime().velocity, fy.atMeasurementTime().velocity};
        z.variance = 0.26;
        SensorEvent event{stamp, id | (uint64_t{1} << 63), z};
        ObservationUpdateTrace tr;
        const auto result = candidate.ingest(event, selected(stamp, seed.x.stamp_ns, windows) ? &tr : nullptr);
        ++candidate_velocity_updates;
        if (used_physical_ids.insert(id).second) ++unique_physical_ids;
        else ++repeated_physical_ids;
        if (result.update.accepted) ++candidate_velocity_accepts;
        if (selected(stamp, seed.x.stamp_ns, windows))
          writeUpdate(mode.c_str(), stamp, mode == "ADS" ? "KISTLER_RAW_DECIMATED" : "KISTLER_FILTERED_DECIMATED", result, tr);
        selected_id = id; selected_stamp = stamp; selected_raw_x = raw.xy.x(); selected_raw_y = raw.xy.y();
        selected_use_x = raw.use_x; selected_use_y = raw.use_y;
        velocity_audit << mode << ',' << id << ',' << stamp << ',' << stamp << ",0," << raw.xy.x() << ',' << raw.xy.y()
          << ',' << z.xy.x() << ',' << z.xy.y() << ',' << z.xy.x() << ',' << z.xy.y() << ','
          << result.update.accepted << ',' << result.update.raw_nis << ',' << result.update.reason << '\n';
      }
    }
    if (type == 0 && mode == "V1") {
      while (!pending_kistler.empty() && pending_kistler.front().stamp <= stamp) {
        const auto item = pending_kistler.front(); pending_kistler.pop_front();
        if (item.z.status_good) {
          causal_fx.push(item.stamp, item.z.xy.x()); causal_fy.push(item.stamp, item.z.xy.y());
        }
        if (item.z.status_good && item.stamp >= next_decimation) {
          do { next_decimation += 10000000LL; } while (item.stamp >= next_decimation);
          ++selected_decimated;
          if (selected_id != 0 && selected_id != last_v1_id) ++overwritten_unfused_samples;
          selected_id = item.id; selected_stamp = item.stamp;
          selected_raw_x = item.z.xy.x(); selected_raw_y = item.z.xy.y();
          selected_use_x = item.z.use_x; selected_use_y = item.z.use_y;
        }
      }
      if (selected_id != 0 && selected_id != last_v1_id && selected_stamp <= stamp &&
            (selected_use_x || selected_use_y)) {
          const auto px = causal_fx.predictAt(stamp), py = causal_fy.predictAt(stamp);
          if (px.initialized && py.initialized && px.query_age_s >= 0.0 && py.query_age_s >= 0.0) {
            OpticalVelocityMeasurement z; z.stamp_ns = stamp; z.xy = {px.velocity, py.velocity};
            z.variance = 0.26; z.status_good = true; z.use_x = selected_use_x; z.use_y = selected_use_y;
            SensorEvent event{stamp, selected_id | (uint64_t{1} << 63), z};
            ObservationUpdateTrace tr;
            const auto result = candidate.ingest(event, selected(stamp, seed.x.stamp_ns, windows) ? &tr : nullptr);
            ++candidate_velocity_updates;
            if (used_physical_ids.insert(selected_id).second) ++unique_physical_ids;
            else ++repeated_physical_ids;
            if (result.update.accepted) ++candidate_velocity_accepts;
            last_v1_id = selected_id; ++v1_updates;
            if (selected(stamp, seed.x.stamp_ns, windows))
              writeUpdate(mode.c_str(), stamp, "KISTLER_FILTERED_AT_IMU_HEADER", result, tr);
            velocity_audit << mode << ',' << selected_id << ',' << selected_stamp << ',' << stamp << ','
              << (stamp - selected_stamp) * 1e-6 << ',' << selected_raw_x << ',' << selected_raw_y << ','
              << causal_fx.atMeasurementTime().velocity << ',' << causal_fy.atMeasurementTime().velocity << ','
              << px.velocity << ',' << py.velocity << ',' << result.update.accepted << ',' << result.update.raw_nis
              << ',' << result.update.reason << '\n';
          } else ++invalid_forecasts;
      }
    }
    while (next_tick <= frontier) {
      Estimate a_sample; ImuSample a_held;
      if (selected(next_tick, seed.x.stamp_ns, windows) && a.atAfterEvents(next_tick, a_sample, &a_held))
        writeState(states, "A_REFERENCE", next_tick, frontier, a_sample, a_held, imu_in_base);
      next_tick += 10000000LL;
    }
    if (mode != "A") {
      const int64_t candidate_frontier = candidate.current().x.stamp_ns;
      while (next_candidate_state_tick <= candidate_frontier) {
        Estimate candidate_sample; ImuSample candidate_held;
        if (selected(next_candidate_state_tick, seed.x.stamp_ns, windows) &&
            candidate.atAfterEvents(next_candidate_state_tick, candidate_sample, &candidate_held))
          writeState(states, mode.c_str(), next_candidate_state_tick, candidate_frontier,
                     candidate_sample, candidate_held, imu_in_base);
        next_candidate_state_tick += 10000000LL;
      }
    }
    if (rows % 50000 == 0) {
      std::cerr << "rows=" << rows << " t=" << (stamp - seed.x.stamp_ns) * 1e-9 << "s\n";
      states.flush(); calib.flush(); events.flush();
    }
  }
  summary << "metric,value\ni8b3_stress," << stress << "\nrows," << rows
      << "\nA_accept_mismatches," << a_accept_mismatch
      << "\nA_fused_mismatches," << a_fused_mismatch << "\nA_max_position_error_m," << max_a_dp
      << "\nA_max_velocity_error_mps," << max_a_dv << "\nA_max_attitude_error_rad," << max_a_dR
      << "\nA_max_gyro_bias_error," << max_a_dbg << "\nA_max_accel_bias_error," << max_a_dba
      << "\nV1_accept_mismatches," << v1_accept_mismatch
      << "\nV1_updates," << v1_updates << "\nV1_fused_updates," << v1_fused
      << "\ncandidate_mode," << mode
      << "\ncandidate_velocity_updates," << candidate_velocity_updates
      << "\ncandidate_velocity_accepted," << candidate_velocity_accepts
      << "\nselected_decimated_physical_samples," << selected_decimated
      << "\nunique_physical_samples_used," << unique_physical_ids
      << "\nrepeated_physical_sample_attempts," << repeated_physical_ids
      << "\noverwritten_unfused_physical_samples," << overwritten_unfused_samples
      << "\ninvalid_forecasts," << invalid_forecasts
      << "\nmax_position_delta_m," << max_dp << "\nmax_velocity_delta_mps," << max_dv
      << "\nmax_attitude_delta_rad," << max_dR << "\nmax_covariance_delta," << max_dP
      << "\nwall_timeout," << timed_out << '\n';
  if (timed_out) return 3;
  return 0;
} catch (const std::exception& e) {
  std::cerr << "i8b2_replay: " << e.what() << '\n';
  return 1;
}
