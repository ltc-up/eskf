#include "fusion_candidates.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <Eigen/Eigenvalues>

#include "eskf_localizer/delayed_replay.hpp"
#include "eskf_localizer/kalman_filter/covariance.hpp"

using namespace eskf_localizer;
using namespace i7f;

namespace {
constexpr int64_t kStepNs = 10000000;
constexpr int kTicks = 130;
constexpr int kShares = 5;
const Eigen::Vector3d kLever(1.0, 0.15, 0.05);

void require(bool ok, const std::string& what)
{
  if (!ok) throw std::runtime_error(what);
}

ImuSample sample(int tick)
{
  ImuSample s;
  s.stamp_ns = int64_t(tick) * kStepNs;
  s.omega = {0.002 * std::sin(0.1 * tick), 0.001 * std::cos(0.07 * tick),
             tick < 30 ? 0.0 : (tick < 65 ? 0.12 : (tick < 95 ? -0.08 : 0.0))};
  s.force = {tick >= 10 && tick < 25 ? 1.5 : (tick >= 90 && tick < 110 ? -1.5 : 0.0),
             0.25 * std::sin(0.05 * tick), 9.80665};
  return s;
}

struct Row {
  int tick;
  char mode;
  Eigen::Vector3d p;
  Eigen::Vector3d v;
  double yaw;
  double position_error;
  double nees;
};

double yawOf(const Eigen::Matrix3d& R);

struct Correction {
  int tick = 0;
  char mode = 'A';
  uint64_t id = 0;
  int share = 0;
  double age_ms = 0.;
  double lateral_m = 0.;
  double position_m = 0.;
  double velocity_mps = 0.;
  double attitude_rad = 0.;
};

Correction correction(int tick, char mode, uint64_t id, int share, int header_tick,
                      const Estimate& before, const Estimate& after)
{
  const Eigen::Vector3d dp = after.x.p - before.x.p;
  const double yaw = yawOf(before.x.R);
  return {tick, mode, id, share, 10.0 * (tick - header_tick),
          -std::sin(yaw) * dp.x() + std::cos(yaw) * dp.y(),
          dp.norm(), (after.x.v - before.x.v).norm(),
          so3Log(before.x.R.transpose() * after.x.R).norm()};
}

double yawOf(const Eigen::Matrix3d& R)
{
  return std::atan2(R(1, 0), R(0, 0));
}

Row row(int tick, char mode, const Estimate& e, const Estimate& truth)
{
  Vector15 d = Vector15::Zero();
  d.segment<3>(0) = e.x.p - truth.x.p;
  d.segment<3>(3) = e.x.v - truth.x.v;
  d.segment<3>(6) = so3Log(truth.x.R.transpose() * e.x.R);
  d.segment<3>(9) = e.x.bg - truth.x.bg;
  d.segment<3>(12) = e.x.ba - truth.x.ba;
  double nees = d.dot(e.P.ldlt().solve(d));
  return {tick, mode, e.x.p, e.x.v, yawOf(e.x.R), d.head<3>().norm(), nees};
}

void writeRows(const std::vector<Row>& rows, const std::string& path)
{
  std::ofstream file(path);
  require(bool(file), "cannot open output CSV");
  file << "tick,time_s,mode,x,y,z,vx,vy,vz,yaw,position_error_m,nees\n";
  file << std::setprecision(16);
  for (const auto& r : rows) {
    file << r.tick << ',' << r.tick * 0.01 << ',' << r.mode << ',' << r.p.x() << ',' << r.p.y()
         << ',' << r.p.z() << ',' << r.v.x() << ',' << r.v.y() << ',' << r.v.z() << ','
         << r.yaw << ',' << r.position_error << ',' << r.nees << '\n';
  }
}

double maxStateDifference(const Estimate& a, const Estimate& b)
{
  return std::max({(a.x.p - b.x.p).norm(), (a.x.v - b.x.v).norm(),
                   so3Log(a.x.R.transpose() * b.x.R).norm(), (a.x.bg - b.x.bg).norm(),
                   (a.x.ba - b.x.ba).norm()});
}

void checkSubtickReplay()
{
  ImuNoise noise;
  const int64_t t0 = 1000000000LL;
  Estimate initial;
  initial.x.stamp_ns = t0;
  initial.x.p = {-10., 20., 0.2};
  initial.x.v = {12., 0.4, 0.};
  initial.x.R = so3Exp(Eigen::Vector3d(0.01, -0.02, 0.2));
  initial.P = initialCovariance();
  ImuSample held = sample(0);
  held.stamp_ns = t0;
  held.force = {0.1, -0.05, 9.80665};
  const Eigen::Vector3d lever(1., 0.15, 0.05);
  ReplayCandidate F(initial, noise, lever, Eigen::Vector3d::Zero(),
                   Eigen::Matrix3d::Identity(), held);
  DelayedReplay A(initial, held, noise, lever, Eigen::Vector3d::Zero(),
                  Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity());
  A.setHorizon(500000000);
  uint64_t id = 1;
  for (int tick = 1; tick <= 4; ++tick) {
    ImuSample current_imu = sample(tick);
    current_imu.stamp_ns = t0 + tick * kStepNs;
    current_imu.force = {0.1, -0.05, 9.80665};
    require(A.ingest({current_imu.stamp_ns, id++, current_imu}).accepted,
            "subtick A IMU");
    require(F.advance(held, current_imu), "subtick F IMU");
    held = current_imu;
  }

  const int64_t optical_stamp = t0 + 25000000LL;
  Estimate at_optical;
  require(A.at(optical_stamp, at_optical), "subtick A optical Header query");
  OpticalVelocityMeasurement optical;
  optical.stamp_ns = optical_stamp;
  optical.status_good = true;
  optical.xy = (at_optical.x.R.transpose() * at_optical.x.v).head<2>() +
      Eigen::Vector2d(0.08, -0.03);
  optical.variance = 0.26;
  require(A.ingest({optical_stamp, id++, optical}).accepted, "subtick A delayed Kistler");
  require(F.updateOptical(optical), "subtick F delayed Kistler");

  const int64_t lidar_stamp = t0 + 35000000LL;
  Estimate at_lidar;
  require(A.at(lidar_stamp, at_lidar), "subtick A LiDAR Header query");
  PoseFactor factor;
  factor.id = id++;
  factor.header_ns = lidar_stamp;
  factor.shares = 1;
  factor.z.stamp_ns = lidar_stamp;
  factor.z.p_base = at_lidar.x.p - at_lidar.x.R * lever + Eigen::Vector3d(0.01, -0.004, 0.002);
  factor.z.R_base = at_lidar.x.R * so3Exp(Eigen::Vector3d(0.0002, -0.0001, 0.0003));
  require(F.schedule(factor), "subtick F LiDAR schedule");
  require(A.ingest({lidar_stamp, factor.id, factor.z}).accepted, "subtick A delayed LiDAR");
  require(F.release(factor.id), "subtick F LiDAR release");
  require(maxStateDifference(A.current(), F.current()) < 2e-7 &&
          (A.current().P - F.current().P).cwiseAbs().maxCoeff() < 2e-7,
          "subtick delayed velocity/LiDAR must match single-update replay");

  const int64_t wheel_stamp = t0 + 15000000LL;
  Estimate at_wheel;
  require(A.at(wheel_stamp, at_wheel), "subtick A Wheel Header query");
  WheelVelocityMeasurement wheel;
  wheel.stamp_ns = wheel_stamp;
  wheel.speed_m_s = (at_wheel.x.R.transpose() * at_wheel.x.v -
      (held.omega - at_wheel.x.bg).cross(lever)).x() + 0.02;
  wheel.variance = 0.01;
  wheel.valid = true;
  require(A.ingest({wheel_stamp, id++, wheel}).accepted, "subtick A delayed Wheel");
  require(F.updateWheel(wheel), "subtick F delayed Wheel");
  require(maxStateDifference(A.current(), F.current()) < 2e-7 &&
          (A.current().P - F.current().P).cwiseAbs().maxCoeff() < 2e-7,
          "late Wheel must repropagate at its original Header");
}

double percentile(std::vector<double> x, double fraction)
{
  std::sort(x.begin(), x.end());
  return x[std::min(x.size() - 1, static_cast<size_t>(fraction * (x.size() - 1)))];
}

struct Metrics {
  std::vector<double> lateral_step, speed_error, yaw_step, position_error, nees;
  Row previous{};
  bool has_previous = false;
  void add(const Row& r)
  {
    position_error.push_back(r.position_error);
    nees.push_back(r.nees);
    if (has_previous) {
      Eigen::Vector2d dp = (r.p - previous.p).head<2>();
      lateral_step.push_back(std::abs(-std::sin(previous.yaw) * dp.x() +
                                      std::cos(previous.yaw) * dp.y()));
      speed_error.push_back(std::abs((r.p - previous.p).norm() / 0.01 - r.v.norm()));
      yaw_step.push_back(std::abs(std::atan2(std::sin(r.yaw - previous.yaw),
                                              std::cos(r.yaw - previous.yaw))));
    }
    previous = r;
    has_previous = true;
  }
};

int run(const std::string& prefix, bool wrong_match)
{
  checkSubtickReplay();
  ImuNoise noise;
  Estimate truth;
  truth.x.v = {14.5, 0.5, 0.0};
  truth.x.R = so3Exp(Eigen::Vector3d(0., 0., 0.3));
  truth.x.bg = {0.0005, -0.0002, 0.0007};
  truth.x.ba = {0.02, -0.01, 0.03};
  truth.P = initialCovariance();
  Estimate initial = truth;
  initial.x.p += Eigen::Vector3d(0.35, -0.25, 0.06);
  initial.x.v += Eigen::Vector3d(0.15, 0.1, 0.0);
  initial.x.R = initial.x.R * so3Exp(Eigen::Vector3d(0.003, -0.002, 0.012));
  initial.x.bg += Eigen::Vector3d(0.0002, 0.0001, -0.0002);
  initial.x.ba += Eigen::Vector3d(0.01, -0.01, 0.005);
  CloneCandidate E(initial, noise, kLever);
  ReplayCandidate F(initial, noise, kLever);
  DelayedReplay A(initial, sample(0), noise, kLever, Eigen::Vector3d::Zero(),
                  Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity());
  A.setHorizon(500000000);
  std::vector<Estimate> truths{truth};
  std::vector<Row> rows;
  std::ofstream gate_csv(prefix + "_gates.csv");
  require(bool(gate_csv), "cannot open gates CSV");
  gate_csv << "physical_id,header_tick,arrival_tick,accepted_A,accepted_E,accepted_F,nis_A,nis_E,nis_F\n"
           << std::setprecision(16);
  std::array<std::vector<Correction>, 3> corrections;
  std::array<Metrics, 3> stats;
  std::map<uint64_t, PoseFactor> pending;
  size_t peak_pending = 0;
  const std::vector<int> pose_ticks{12, 14, 16, 19, 37, 43, 60, 68, 80, 100, 112};
  uint64_t next_event_id = 1;
  int pose_accept_a = 0, pose_accept_e = 0, pose_accept_f = 0;
  int prune_deferred = 0, prune_committed = 0;
  uint64_t a_ingest_ns = 0;
  using Clock = std::chrono::steady_clock;

  for (int tick = 1; tick <= kTicks; ++tick) {
    ImuSample held = sample(tick - 1), current_imu = sample(tick);
    require(propagate(truth, held, 0.01, noise), "truth propagation");
    truths.push_back(truth);
    SensorEvent imu_event{current_imu.stamp_ns, next_event_id++, current_imu};
    auto begin = Clock::now();
    require(A.ingest(imu_event).accepted, "A IMU ingest");
    a_ingest_ns += std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now()-begin).count();
    require(E.advance(held, current_imu.stamp_ns), "E propagate");
    require(F.advance(held, current_imu), "F propagate");

    if (tick % 3 == 0) {
      WheelVelocityMeasurement z;
      z.stamp_ns = current_imu.stamp_ns;
      z.valid = true;
      z.variance = 0.01;
      z.speed_m_s = (truth.x.R.transpose() * truth.x.v -
                    (current_imu.omega - truth.x.bg).cross(kLever)).x() + 0.018 * std::sin(tick);
      SensorEvent event{z.stamp_ns, next_event_id++, z};
      begin = Clock::now();
      require(A.ingest(event).accepted, "A wheel ingest");
      a_ingest_ns += std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now()-begin).count();
      require(E.updateWheel(current_imu, z), "E wheel");
      require(F.updateWheel(z), "F wheel");
    }
    if (tick % 4 == 1) {
      OpticalVelocityMeasurement z;
      z.stamp_ns = current_imu.stamp_ns;
      z.status_good = true;
      z.use_x = false;
      z.use_y = true;
      z.variance = 0.26;
      z.xy = (truth.x.R.transpose() * truth.x.v).head<2>();
      z.xy.y() += 0.015 * std::cos(tick * 0.7);
      SensorEvent event{z.stamp_ns, next_event_id++, z};
      begin = Clock::now();
      require(A.ingest(event).accepted, "A optical ingest");
      a_ingest_ns += std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now()-begin).count();
      require(E.updateOptical(current_imu, z), "E optical");
      require(F.updateOptical(z), "F optical");
    }

    for (int original : pose_ticks) {
      if (tick != original + 6) continue;
      const auto& true_at_header = truths.at(original);
      PoseFactor factor;
      factor.id = next_event_id++;
      factor.header_ns = int64_t(original) * kStepNs;
      factor.z.stamp_ns = factor.header_ns;
      factor.z.p_base = true_at_header.x.p - true_at_header.x.R * kLever +
                        Eigen::Vector3d(0.035 * std::sin(original),
                                        0.025 * std::cos(original * 0.8), 0.01);
      if (wrong_match && original == 43)
        factor.z.p_base += true_at_header.x.R * Eigen::Vector3d(0., .8, 0.);
      factor.z.R_base = true_at_header.x.R *
                        so3Exp(Eigen::Vector3d(0.0005, -0.0004, 0.002 * std::sin(original)));
      factor.shares = kShares;
      SensorEvent event{factor.header_ns, factor.id, factor.z};
      Estimate a_before = A.current();
      begin = Clock::now();
      auto a = A.ingest(event);
      a_ingest_ns += std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now()-begin).count();
      require(a.accepted, "A delayed pose ingest");
      pose_accept_a += a.update.accepted;
      if (a.update.accepted)
        corrections[0].push_back(correction(tick, 'A', factor.id, 1, original,
                                            a_before, A.current()));
      pose_accept_e += E.schedule(factor);
      pose_accept_f += F.schedule(factor);
      require(E.factors().count(factor.id) && F.factors().count(factor.id), "pose candidate gate");
      gate_csv << factor.id << ',' << original << ',' << tick << ',' << a.update.accepted
               << ',' << E.factors().at(factor.id).accepted << ','
               << F.factors().at(factor.id).accepted << ',' << a.update.nis << ','
               << E.factors().at(factor.id).gate_nis << ','
               << F.factors().at(factor.id).gate_nis << '\n';
      pending.emplace(factor.id, factor);
    }
    peak_pending = std::max(peak_pending, pending.size());
    for (auto it = pending.begin(); it != pending.end();) {
      Estimate e_before_share = E.current(), f_before_share = F.current();
      require(E.release(it->first), "E share release");
      require(F.release(it->first), "F share release");
      const int original = static_cast<int>(it->second.header_ns / kStepNs);
      corrections[1].push_back(correction(tick, 'E', it->first, it->second.released + 1,
                                          original, e_before_share, E.current()));
      corrections[2].push_back(correction(tick, 'F', it->first, it->second.released + 1,
                                          original, f_before_share, F.current()));
      ++it->second.released;
      if (it->second.released == it->second.shares) it = pending.erase(it);
      else ++it;
    }
    if (tick == 23) {
      const Estimate e_saved = E.current(), f_saved = F.current();
      require(!E.pruneBefore(17 * kStepNs) && !F.pruneBefore(17 * kStepNs),
              "pending factor prevents history prune");
      require(maxStateDifference(E.current(), e_saved) == 0. &&
              maxStateDifference(F.current(), f_saved) == 0., "deferred prune atomicity");
      ++prune_deferred;
    }
    if (tick > 35 && tick % 10 == 0) {
      const int64_t cutoff = int64_t(tick - 25) * kStepNs;
      bool e_pruned = E.pruneBefore(cutoff);
      bool f_pruned = F.pruneBefore(cutoff);
      require(e_pruned == f_pruned, "E/F prune decision");
      prune_committed += e_pruned;
    }
    const std::array<Estimate, 3> estimates{A.current(), E.current(), F.current()};
    for (size_t m = 0; m < 3; ++m) {
      Row r = row(tick, "AEF"[m], estimates[m], truth);
      rows.push_back(r);
      stats[m].add(r);
      require(estimates[m].P.llt().info() == Eigen::Success, "15D covariance SPD");
      require(estimates[m].x.stamp_ns == current_imu.stamp_ns, "frontier time");
    }
    rows.push_back(row(tick, 'T', truth, truth));
  }

  // A rejected physical observation must not create a pending factor.
  PoseFactor bad;
  bad.id = next_event_id++;
  bad.header_ns = 110 * kStepNs;
  bad.z.stamp_ns = bad.header_ns;
  bad.z.p_base = truths[110].x.p - truths[110].x.R * kLever;
  bad.z.R_base = truths[110].x.R * so3Exp(Eigen::Vector3d(0., 0., 0.25));
  bad.shares = 5;
  require(!E.schedule(bad) && !F.schedule(bad), "wrong pose physical gate");
  PoseFactor duplicate = E.factors().rbegin()->second;
  duplicate.id = next_event_id++;
  require(!E.schedule(duplicate) && !F.schedule(duplicate), "duplicate Header reject");
  Estimate e_before = E.current(), f_before = F.current();
  require(!E.release(999999) && !F.release(999999), "unknown factor reject");
  require(!E.pruneBefore(1) && !F.pruneBefore(1), "invalid prune reject");
  const uint64_t retained_id = E.factors().rbegin()->first;
  require(E.malformedShareRejectedForTest(retained_id) &&
          F.malformedShareRejectedForTest(retained_id), "malformed share rollback");
  require(maxStateDifference(E.current(), e_before) == 0. &&
          maxStateDifference(F.current(), f_before) == 0., "failure atomicity");
  require(pose_accept_a == int(pose_ticks.size()) && pose_accept_e == pose_accept_a &&
          pose_accept_f == pose_accept_a, "pose acceptance agreement");
  require(peak_pending >= 3 && prune_deferred == 1 && prune_committed > 0,
          "overlapping factors and history prune coverage");
  Estimate e_historical, f_historical;
  require(E.at(120 * kStepNs, e_historical) && F.at(120 * kStepNs, f_historical),
          "retained historical query");
  Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eigen(E.jointCovariance(), Eigen::EigenvaluesOnly);
  require(eigen.info() == Eigen::Success && eigen.eigenvalues().minCoeff() > -1e-8,
          "full clone covariance PSD");

  writeRows(rows, prefix + ".csv");
  {
    std::ofstream file(prefix + "_corrections.csv");
    require(bool(file), "cannot open corrections CSV");
    file << "tick,mode,physical_id,share,observation_age_ms,lateral_m,position_m,velocity_mps,attitude_rad\n";
    file << std::setprecision(16);
    for (const auto& by_mode : corrections)
      for (const auto& c : by_mode)
        file << c.tick << ',' << c.mode << ',' << c.id << ',' << c.share << ',' << c.age_ms
             << ',' << c.lateral_m << ',' << c.position_m << ',' << c.velocity_mps << ','
             << c.attitude_rad << '\n';
  }
  std::ofstream json(prefix + ".json");
  require(bool(json), "cannot open JSON");
  const Estimate end_e = E.current(), end_f = F.current();
  json << std::setprecision(16) << "{\n  \"status\": \"PASS\",\n"
       << "  \"wrong_match_injected\": " << (wrong_match ? "true" : "false") << ",\n"
       << "  \"poses_accepted_A_E_F\": [" << pose_accept_a << ',' << pose_accept_e << ','
       << pose_accept_f << "],\n  \"final_E_F_state_max_difference\": "
       << maxStateDifference(E.current(), F.current()) << ",\n"
       << "  \"final_A_E_state_max_difference\": "
       << maxStateDifference(A.current(), E.current()) << ",\n"
       << "  \"final_E_F_P_max_difference\": "
       << (E.current().P - F.current().P).cwiseAbs().maxCoeff() << ",\n"
       << "  \"final_E_F_component_difference\": {\"p_m\":"
       << (end_e.x.p - end_f.x.p).norm() << ",\"v_mps\":"
       << (end_e.x.v - end_f.x.v).norm() << ",\"R_rad\":"
       << so3Log(end_e.x.R.transpose() * end_f.x.R).norm() << ",\"bg_radps\":"
       << (end_e.x.bg - end_f.x.bg).norm() << ",\"ba_mps2\":"
       << (end_e.x.ba - end_f.x.ba).norm() << "},\n"
       << "  \"historical_120_E_F_state_max_difference\": "
       << maxStateDifference(e_historical, f_historical) << ",\n"
       << "  \"E_joint_P_min_eigenvalue\": " << eigen.eigenvalues().minCoeff() << ",\n"
       << "  \"failure_rollback_checks\": 4,\n"
       << "  \"prune_deferred_and_committed\": [" << prune_deferred << ','
       << prune_committed << "],\n"
       << "  \"peak_simultaneous_pending_pose_factors\": " << peak_pending << ",\n"
       << "  \"A_ingest_total_ms\": " << a_ingest_ns * 1e-6 << ",\n"
       << "  \"E_propagate_ms\": " << E.cost().propagate_ns * 1e-6 << ",\n"
       << "  \"E_update_ms\": " << E.cost().update_ns * 1e-6 << ",\n"
       << "  \"E_peak_covariance_bytes\": " << E.cost().peak_covariance_bytes << ",\n"
       << "  \"E_peak_snapshot_bytes\": " << E.cost().peak_snapshot_bytes << ",\n"
       << "  \"F_propagate_ms\": " << F.cost().propagate_ns * 1e-6 << ",\n"
       << "  \"F_peak_snapshot_bytes\": " << F.cost().peak_snapshot_bytes << ",\n"
       << "  \"F_replay_ms\": " << F.cost().replay_ns * 1e-6 << ",\n"
       << "  \"F_replay_events\": " << F.cost().replay_events << ",\n"
       << "  \"E_update_p95_ms\": "
       << percentile(std::vector<double>(E.cost().update_samples_ns.begin(),
                                         E.cost().update_samples_ns.end()), .95) * 1e-6 << ",\n"
       << "  \"E_update_max_ms\": "
       << *std::max_element(E.cost().update_samples_ns.begin(),
                            E.cost().update_samples_ns.end()) * 1e-6 << ",\n"
       << "  \"F_replay_p95_ms\": "
       << percentile(std::vector<double>(F.cost().replay_samples_ns.begin(),
                                         F.cost().replay_samples_ns.end()), .95) * 1e-6 << ",\n"
       << "  \"F_replay_max_ms\": "
       << *std::max_element(F.cost().replay_samples_ns.begin(),
                            F.cost().replay_samples_ns.end()) * 1e-6 << ",\n"
       << "  \"correction_lateral_abs_p95_m\": {";
  for (size_t m = 0; m < 3; ++m) {
    std::vector<double> x;
    for (const auto& c : corrections[m]) x.push_back(std::abs(c.lateral_m));
    json << (m ? "," : "") << "\"" << "AEF"[m] << "\":" << percentile(x, .95);
  }
  json << "},\n"
       << "  \"metrics\": {\n";
  for (size_t m = 0; m < 3; ++m) {
    const auto& s = stats[m];
    json << "    \"" << "AEF"[m] << "\": {\"lateral_step_p95_m\": "
         << percentile(s.lateral_step, .95) << ", \"speed_error_p95_mps\": "
         << percentile(s.speed_error, .95) << ", \"yaw_step_p95_rad\": "
         << percentile(s.yaw_step, .95) << ", \"position_error_p95_m\": "
         << percentile(s.position_error, .95) << ", \"nees_p95\": "
         << percentile(s.nees, .95) << "}" << (m < 2 ? "," : "") << "\n";
  }
  json << "  }\n}\n";
  std::cout << "PASS " << prefix << " accepted=" << pose_accept_a << " E/F final difference="
            << maxStateDifference(E.current(), F.current()) << '\n';
  return 0;
}
} // namespace

int main(int argc, char** argv)
{
  try {
    if (argc < 2 || argc > 3)
      throw std::runtime_error("usage: i7f_candidates OUTPUT_PREFIX [--wrong-match]");
    if (argc == 3 && std::string(argv[2]) != "--wrong-match")
      throw std::runtime_error("unknown option");
    return run(argv[1], argc == 3);
  } catch (const std::exception& e) {
    std::cerr << "FAIL: " << e.what() << '\n';
    return 1;
  }
}
