#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <limits>
#include <sstream>
#include <utility>

#include "eskf_localizer/ros/eskf_node.hpp"

namespace eskf_localizer {

EskfNode::~EskfNode()
{
  if (shadow_trace_file_) {
    shadow_trace_file_.flush();
  }
  if (shadow_event_file_) {
    shadow_event_file_.flush();
  }
  if (shadow_trace_path_.empty()) {
    return;
  }
  std::ofstream qualification(shadow_trace_path_ + ".qualification.json",
                              std::ios::out | std::ios::trunc);
  if (!qualification) {
    return;
  }
  qualification << "{\n  \"status\": \""
                << (shadow_expected_divergence_
                        ? (shadow_event_mismatch_count_ == 0 && shadow_comparison_count_ > 0
                               ? "DIAGNOSTIC_DIVERGENCE"
                               : "FAIL")
                        : (shadow_gain_mode_ != 0
                               ? "ABLATION"
                               : (shadow_mismatch_count_ == 0 && shadow_comparison_count_ > 0
                                      ? "PASS"
                                      : "FAIL")))
                << "\",\n  \"shadow_gain_mode\": " << shadow_gain_mode_
                << ",\n  \"comparisons\": " << shadow_comparison_count_
                << ",\n  \"mismatches\": " << shadow_mismatch_count_
                << ",\n  \"state_mismatches\": " << shadow_state_mismatch_count_
                << ",\n  \"event_identity_mismatches\": " << shadow_event_mismatch_count_
                << ",\n  \"expected_divergence\": "
                << (shadow_expected_divergence_ ? "true" : "false") << ",\n  \"first_mismatch\": \""
                << shadow_first_mismatch_ << "\"\n}\n";
}

/** @brief Emit one event-level record per initialization decision. */
void EskfNode::logInitializationReport()
{
  const auto& report = estimator_->initializationReport();
  if (report.serial == 0 || report.serial == last_init_report_serial_) {
    return;
  }
  last_init_report_serial_ = report.serial;
  if (!report.accepted) {
    RCLCPP_ERROR(get_logger(),
                 "ESKF_INITIALIZATION_REJECTED reason=%s pose_header_ns=%ld pose_age_ms=%.1f",
                 report.rejection.c_str(),
                 static_cast<long>(report.pose_stamp_ns),
                 report.pose_age_ns * 1e-6);
    return;
  }
  RCLCPP_INFO(get_logger(),
              "ESKF_INITIALIZED pose_header_ns=%ld state_stamp_ns=%ld pose_age_ms=%.1f "
              "repropagated=%d aligned=%d seed=%s seed_vx=%.2f",
              static_cast<long>(report.pose_stamp_ns),
              static_cast<long>(report.state_stamp_ns),
              report.pose_age_ns * 1e-6,
              report.repropagated ? 1 : 0,
              report.aligned ? 1 : 0,
              report.seed_source.c_str(),
              report.seed_vx);
}

/** @brief Update aggregate/source diagnostics and publish after accepted filter events. */
void EskfNode::recordEventResult(const StateEstimator::CompletedEvent& completed)
{
  const auto& event = completed.event;
  const auto& source = completed.source;
  const auto& result = completed.result;
  if (lidar_header_yaw_file_ && source == "LIDAR" && completed.header_update) {
    const auto& trace = *completed.header_update;
    const auto* match = std::get_if<LidarPoseMeasurement>(&event.data);
    const auto yaw_of = [](const Eigen::Matrix3d& R) { return std::atan2(R(1, 0), R(0, 0)); };
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const auto& u = result.update;
    lidar_header_yaw_file_
        << std::setprecision(17) << event.stamp_ns << ',' << (match ? match->observation_id : 0)
        << ',' << (completed.fused ? 1 : 0) << ',' << yaw_of(trace.before.x.R) << ','
        << (match ? yaw_of(match->R_base) : nan) << ',' << yaw_of(trace.after.x.R) << ','
        << trace.before.x.bg.z() << ',' << trace.after.x.bg.z() << ','
        << (u.innovation.size() > 5 ? u.innovation[5] : nan) << ','
        << (u.kalman_gain.rows() > 8 && u.kalman_gain.cols() > 5 ? u.kalman_gain(8, 5) : nan) << ','
        << (u.measurement_covariance.rows() > 5 ? u.measurement_covariance(5, 5) : nan) << ','
        << trace.before.x.p.x() << ',' << trace.before.x.p.y() << ',' << trace.after.x.p.x() << ','
        << trace.after.x.p.y() << '\n';
  }
  if (kistler_gain_file_) {
    if (const auto* optical = std::get_if<OpticalVelocityMeasurement>(&event.data)) {
      const auto& u = result.update;
      const bool valid_gain = u.kalman_gain.rows() == 15;
      for (int col = 0; col < static_cast<int>(optical->use_x) + static_cast<int>(optical->use_y);
           ++col) {
        const int axis = optical->use_x ? col : 1;
        const double nan = std::numeric_limits<double>::quiet_NaN();
        auto gain = [&](int row) {
          return valid_gain && col < u.kalman_gain.cols() ? u.kalman_gain(row, col) : nan;
        };
        kistler_gain_file_ << std::setprecision(17) << event.stamp_ns << ',' << axis << ','
                           << (completed.fused ? 1 : 0) << ','
                           << (col < u.innovation.size() ? u.innovation[col] : nan) << ','
                           << (col < u.measurement_covariance.rows()
                                   ? u.measurement_covariance(col, col)
                                   : nan)
                           << ',' << gain(0) << ',' << gain(1) << ',' << gain(3) << ',' << gain(4)
                           << ',' << gain(8) << ',' << gain(11) << ',' << u.nis << '\n';
      }
    }
  }
  // Enabling the optional trace writes in the compute path; keep it off for latency baselines.
  if (event_trace_file_ && completed.has_trace_before &&
      (event_trace_start_ns_ == 0 || event.stamp_ns >= event_trace_start_ns_) &&
      (event_trace_end_ns_ == 0 || event.stamp_ns <= event_trace_end_ns_)) {
    const auto& before_p = completed.p_before;
    const auto& after_p = completed.current.x.p;
    const auto& before_v = completed.v_before;
    const auto& after_v = completed.current.x.v;
    const Eigen::Quaterniond before_q = completed.q_before.normalized();
    const Eigen::Quaterniond after_q(completed.current.x.R);
    const double yaw_before = before_q.toRotationMatrix().eulerAngles(2, 1, 0)[0];
    const double yaw_after = after_q.toRotationMatrix().eulerAngles(2, 1, 0)[0];
    const double yaw_mid = yaw_before + 0.5 * std::remainder(yaw_after - yaw_before, 2.0 * M_PI);
    const double dx = after_p.x() - before_p.x();
    const double dy = after_p.y() - before_p.y();
    const double dz = after_p.z() - before_p.z();
    std::array<double, 6> innovation, covariance;
    std::array<double, 8> measurement;
    innovation.fill(std::numeric_limits<double>::quiet_NaN());
    covariance.fill(std::numeric_limits<double>::quiet_NaN());
    measurement.fill(std::numeric_limits<double>::quiet_NaN());
    const auto& update = completed.result.update;
    const auto n = std::min<size_t>(innovation.size(), update.innovation.size());
    for (size_t i = 0; i < n; ++i) {
      innovation[i] = update.innovation[i];
    }
    const auto rn = std::min<size_t>(covariance.size(), update.measurement_covariance.rows());
    for (size_t i = 0; i < rn; ++i) {
      covariance[i] = update.measurement_covariance(i, i);
    }
    if (const auto* imu = std::get_if<ImuSample>(&event.data)) {
      for (int i = 0; i < 3; ++i) {
        measurement[i] = imu->omega(i);
        measurement[i + 3] = imu->force(i);
      }
    } else if (const auto* lidar = std::get_if<LidarPoseMeasurement>(&event.data)) {
      measurement[0] = lidar->p_base.x();
      measurement[1] = lidar->p_base.y();
      measurement[2] = lidar->p_base.z();
      measurement[3] = Eigen::Quaterniond(lidar->R_base).toRotationMatrix().eulerAngles(2, 1, 0)[0];
    } else if (const auto* gnss = std::get_if<GnssMeasurement>(&event.data)) {
      measurement[0] = gnss->position_map.x();
      measurement[1] = gnss->position_map.y();
      measurement[2] = gnss->covariance(0, 0);
      measurement[3] = gnss->covariance(1, 1);
    } else if (const auto* optical = std::get_if<OpticalVelocityMeasurement>(&event.data)) {
      measurement[0] = optical->xy.x();
      measurement[1] = optical->xy.y();
      measurement[2] = optical->variance;
      measurement[3] = optical->variance;
      measurement[4] = optical->use_x ? 1.0 : 0.0;
      measurement[5] = optical->use_y ? 1.0 : 0.0;
    } else if (const auto* wheel = std::get_if<WheelVelocityMeasurement>(&event.data)) {
      measurement[0] = wheel->speed_m_s;
      measurement[1] = wheel->variance;
    }
    const double age_ms = (completed.frontier_before_ns - event.stamp_ns) * 1e-6;
    event_trace_file_ << std::setprecision(17) << source << ',' << event.stamp_ns << ','
                      << completed.frontier_before_ns << ',' << completed.current.x.stamp_ns << ','
                      << age_ms << ',' << (result.accepted ? 1 : 0) << ',' << result.reason << ','
                      << result.replayed << ',' << before_p.x() << ',' << before_p.y() << ','
                      << before_p.z() << ',' << after_p.x() << ',' << after_p.y() << ','
                      << after_p.z() << ',' << dx << ',' << dy << ',' << dz << ','
                      << dx * std::cos(yaw_mid) + dy * std::sin(yaw_mid) << ','
                      << -dx * std::sin(yaw_mid) + dy * std::cos(yaw_mid) << ','
                      << std::remainder(yaw_after - yaw_before, 2.0 * M_PI) << ',' << before_v.x()
                      << ',' << before_v.y() << ',' << before_v.z() << ',' << after_v.x() << ','
                      << after_v.y() << ',' << after_v.z() << ',' << update.nis;
    for (const auto value : innovation) {
      event_trace_file_ << ',' << value;
    }
    for (const auto value : covariance) {
      event_trace_file_ << ',' << value;
    }
    for (const auto value : measurement) {
      event_trace_file_ << ',' << value;
    }
    event_trace_file_ << ',' << result.revised_decisions.size() << ',' << event.id << ',';
    if (const auto* match = std::get_if<LidarPoseMeasurement>(&event.data)) {
      event_trace_file_ << match->observation_id;
    } else {
      event_trace_file_ << "-1";
    }
    event_trace_file_ << ',' << (completed.fused ? 1 : 0) << ','
                      << (source == "LIDAR" ? update.reason : result.reason) << ',';
    for (size_t i = 0; i < result.revised_decisions.size(); ++i) {
      const auto& revision = result.revised_decisions[i];
      if (i) {
        event_trace_file_ << ';';
      }
      event_trace_file_ << revision.id << '@' << revision.stamp_ns << '@'
                        << (revision.measurement_accepted ? 1 : 0) << '@' << revision.reason << '@'
                        << revision.nis;
    }
    event_trace_file_ << ',' << update.monitor_statistic << ',' << (update.monitor_faulted ? 1 : 0);
    event_trace_file_ << '\n';
  }
  if (source == "LIDAR") {
    logLidarEvent(completed.fused, result.reason);
    if (lidar_observation_pub_) {
      const auto& z = std::get<LidarPoseMeasurement>(event.data);
      const auto& u = result.update;
      diagnostic_msgs::msg::DiagnosticArray array;
      array.header.stamp = rclcpp::Time(z.stamp_ns);
      array.header.frame_id = z.frame_id;
      diagnostic_msgs::msg::DiagnosticStatus status;
      status.name = "eskf_localizer/lidar_observation";
      status.hardware_id = z.backend;
      status.level = completed.fused ? 0 : 1;
      status.message = result.reason;
      const auto put = [&](const std::string& key, const std::string& value) {
        diagnostic_msgs::msg::KeyValue kv;
        kv.key = key;
        kv.value = value;
        status.values.push_back(kv);
      };
      const auto matrix = [&](const std::string& key, const auto& value) {
        std::ostringstream text;
        text << std::setprecision(17) << value;
        put(key, text.str());
      };
      put("observation_id", std::to_string(z.observation_id));
      put("event_id", std::to_string(event.id));
      put("header_ns", std::to_string(z.stamp_ns));
      put("backend", z.backend);
      put("quality", u.quality);
      put("quality_reason", u.quality_reason);
      put("matcher_valid", z.matcher_valid ? (*z.matcher_valid ? "true" : "false") : "missing");
      put("converged", z.converged ? (*z.converged ? "true" : "false") : "missing");
      put("fitness", z.fitness ? std::to_string(*z.fitness) : "missing");
      put("match_score", z.match_score ? std::to_string(*z.match_score) : "missing");
      put("correspondences", z.correspondences ? std::to_string(*z.correspondences) : "missing");
      put("coverage", z.coverage ? std::to_string(*z.coverage) : "missing");
      put("inlier_ratio", z.inlier_ratio ? std::to_string(*z.inlier_ratio) : "missing");
      put("fusion_state", u.fusion_state);
      put("recovery_requested", u.recovery_requested ? "true" : "false");
      put("dimension", std::to_string(u.observation_dimension));
      put("nis", std::to_string(u.nis));
      put("raw_nis", std::to_string(u.raw_model_nis));
      put("reference_statistic", std::to_string(u.raw_nis));
      put("reference_gate_statistic", std::to_string(u.raw_nis));
      put("counterfactual_full6d_reference_nis", std::to_string(u.full_reference_nis));
      put("counterfactual_full6d_physical_gate", u.full_physical_gate_pass ? "pass" : "reject");
      put("downweighted_nis", std::to_string(u.nis));
      put("inflation_multiplier", std::to_string(u.inflation_multiplier));
      put("robust_applied", u.robust_applied ? "true" : "false");
      put("monitor_statistic", std::to_string(u.monitor_statistic));
      put("monitor_faulted", u.monitor_faulted ? "true" : "false");
      put("acceptance_reason",
          u.accepted && u.robust_applied ? "ACCEPT_ROBUST_INFLATION" : u.reason);
      put("reference_semantics",
          u.observation_dimension == 6 ? "fixed_6d_reference" : "projected_subspace_reference");
      put("residual_axes",
          z.horizontal_yaw_only ? "map_position_m,map_horizontal_yaw_rad"
                                : "map_position_m,prior_body_right_attitude_rad");
      matrix("input_covariance", u.input_measurement_covariance);
      matrix("base_R", u.base_measurement_covariance);
      matrix("update_R", u.measurement_covariance);
      matrix("reference_R", u.gate_measurement_covariance);
      matrix("projection", u.reliable_projection);
      matrix("raw_innovation", u.raw_innovation);
      matrix("kalman_gain", u.kalman_gain);
      if (u.prior_state_covariance.size() != 0) {
        matrix("prior_state_covariance", u.prior_state_covariance);
        matrix("observation_jacobian", u.observation_jacobian);
        matrix("innovation_covariance", u.innovation_covariance);
      }
      matrix("header_joseph_dp_map", u.position_correction);
      matrix("header_joseph_dp_body", u.body_position_correction);
      put("frontier_before_ns", std::to_string(completed.frontier_before_ns));
      put("frontier_after_ns", std::to_string(completed.current.x.stamp_ns));
      if (completed.has_trace_before) {
        matrix("frontier_delta_including_propagation_and_replay",
               completed.current.x.p - completed.p_before);
      }
      array.status.push_back(std::move(status));
      lidar_observation_pub_->publish(array);
    }
  }
  if (completed.imu_gap) {
    RCLCPP_WARN_THROTTLE(get_logger(),
                         *get_clock(),
                         1000,
                         "IMU replay gap: incoming=%ld current=%ld delta_ms=%.3f",
                         static_cast<long>(event.stamp_ns),
                         static_cast<long>(completed.current.x.stamp_ns),
                         (event.stamp_ns - completed.current.x.stamp_ns) * 1e-6);
  }
  if (completed.publish_estimate && !formal_100hz_) {
    output_->publishEstimate(completed.current, completed.current_imu);
  }
}

/** @brief Accumulate one final LiDAR event outcome for the one-second production summary. */
void EskfNode::logLidarEvent(bool fused, const std::string& reason)
{
  if (fused) {
    ++lidar_fused_window_;
  } else {
    ++lidar_rejected_window_;
    ++lidar_reject_reasons_window_[reason.empty() ? "UNKNOWN" : reason];
  }
}

void EskfNode::compareShadowState(const std::string& source,
                                  uint64_t event_id,
                                  bool accepted,
                                  const std::string& reason)
{
  if (!shadow_estimator_ || !shadow_trace_file_) {
    return;
  }
  const auto n0 = estimator_->current();
  const auto s0 = shadow_estimator_->current();
  const auto imu_n0 = estimator_->currentImu();
  const auto imu_s0 = shadow_estimator_->currentImu();
  const double p_error = (n0.x.p - s0.x.p).norm();
  const double v_error = (n0.x.v - s0.x.v).norm();
  const Eigen::Matrix3d dR = n0.x.R.transpose() * s0.x.R;
  const double attitude_error = Eigen::AngleAxisd(dR).angle();
  const double bias_error = std::max((n0.x.bg - s0.x.bg).cwiseAbs().maxCoeff(),
                                     (n0.x.ba - s0.x.ba).cwiseAbs().maxCoeff());
  const double p_fro = (n0.P - s0.P).norm() / std::max(1.0, n0.P.norm());
  const double p_max = (n0.P - s0.P).cwiseAbs().maxCoeff();
  const bool stamps_match = n0.x.stamp_ns == s0.x.stamp_ns && imu_n0.stamp_ns == imu_s0.stamp_ns;
  const bool state_match = stamps_match && p_error <= 1e-5 && v_error <= 1e-5 &&
                           attitude_error <= 1e-6 && bias_error <= 1e-6 && p_fro <= 1e-6;
  ++shadow_comparison_count_;
  if (!state_match && shadow_gain_mode_ == 0) {
    ++shadow_state_mismatch_count_;
    if (!shadow_expected_divergence_) {
      ++shadow_mismatch_count_;
    }
    if (shadow_first_mismatch_.empty()) {
      std::ostringstream first;
      first << source << ":" << event_id << "@" << n0.x.stamp_ns << " p=" << p_error
            << " v=" << v_error << " theta=" << attitude_error << " bias=" << bias_error
            << " P_rel=" << p_fro;
      shadow_first_mismatch_ = first.str();
    }
  }
  // Full P snapshots are expensive. Compare every submission in memory, but
  // persist on a configurable simulated-time cadence and optionally on mismatch.
  const bool checkpoint_due =
      shadow_last_trace_stamp_ns_ == std::numeric_limits<int64_t>::min() ||
      std::llabs(n0.x.stamp_ns - shadow_last_trace_stamp_ns_) >= shadow_trace_period_ns_;
  if (!checkpoint_due && (!shadow_trace_every_mismatch_ || state_match || shadow_gain_mode_ != 0)) {
    return;
  }
  shadow_last_trace_stamp_ns_ = n0.x.stamp_ns;
  shadow_trace_file_ << std::setprecision(17) << source << ',' << event_id << ','
                     << (accepted ? 1 : 0) << ',' << reason << ',' << n0.x.stamp_ns << ','
                     << s0.x.stamp_ns << ',' << imu_n0.stamp_ns << ',' << imu_s0.stamp_ns << ','
                     << p_error << ',' << v_error << ',' << attitude_error << ',' << bias_error
                     << ',' << p_fro << ',' << p_max << ',' << (estimator_->initialized() ? 1 : 0)
                     << ',' << (shadow_estimator_->initialized() ? 1 : 0);
  for (const Estimate* estimate : {&n0, &s0}) {
    const Eigen::Quaterniond q(estimate->x.R);
    const std::array<double, 16> x{estimate->x.p.x(),
                                   estimate->x.p.y(),
                                   estimate->x.p.z(),
                                   estimate->x.v.x(),
                                   estimate->x.v.y(),
                                   estimate->x.v.z(),
                                   q.x(),
                                   q.y(),
                                   q.z(),
                                   q.w(),
                                   estimate->x.bg.x(),
                                   estimate->x.bg.y(),
                                   estimate->x.bg.z(),
                                   estimate->x.ba.x(),
                                   estimate->x.ba.y(),
                                   estimate->x.ba.z()};
    for (double value : x) {
      shadow_trace_file_ << ',' << value;
    }
  }
  for (const Estimate* estimate : {&n0, &s0}) {
    for (int i = 0; i < 15; ++i) {
      for (int j = 0; j < 15; ++j) {
        shadow_trace_file_ << ',' << estimate->P(i, j);
      }
    }
  }
  shadow_trace_file_ << '\n';
}

void EskfNode::compareShadowSubmissions(const std::string& source,
                                        const std::vector<StateEstimator::Submission>& primary,
                                        const std::vector<StateEstimator::Submission>& shadow)
{
  if (!shadow_estimator_) {
    return;
  }
  bool outcomes_match = primary.size() == shadow.size();
  const bool enforce_equivalence = shadow_gain_mode_ == 0 && !shadow_expected_divergence_;
  const size_t count = std::min(primary.size(), shadow.size());
  for (size_t i = 0; i < count; ++i) {
    if (enforce_equivalence) {
      outcomes_match = outcomes_match && primary[i].accepted == shadow[i].accepted &&
                       primary[i].lidar_deferred == shadow[i].lidar_deferred &&
                       primary[i].deferred_reason == shadow[i].deferred_reason;
    }
    outcomes_match = outcomes_match && primary[i].completed.size() == shadow[i].completed.size();
    const size_t completed = std::min(primary[i].completed.size(), shadow[i].completed.size());
    for (size_t j = 0; j < completed; ++j) {
      const auto& a = primary[i].completed[j];
      const auto& b = shadow[i].completed[j];
      const auto& au = a.result.update;
      const auto& bu = b.result.update;
      outcomes_match = outcomes_match && a.event.id == b.event.id &&
                       a.event.stamp_ns == b.event.stamp_ns && a.source == b.source;
      if (enforce_equivalence) {
        outcomes_match =
            outcomes_match && a.fused == b.fused && a.result.accepted == b.result.accepted &&
            a.result.reason == b.result.reason && au.accepted == bu.accepted &&
            au.reason == bu.reason && au.observation_dimension == bu.observation_dimension;
      }
      auto vec = [](const Eigen::VectorXd& value) {
        std::ostringstream out;
        out << std::setprecision(17);
        for (Eigen::Index k = 0; k < value.size(); ++k) {
          if (k) {
            out << ';';
          }
          out << value[k];
        }
        return out.str();
      };
      auto mat = [](const Eigen::MatrixXd& value) {
        std::ostringstream out;
        out << std::setprecision(17);
        for (Eigen::Index r = 0; r < value.rows(); ++r) {
          for (Eigen::Index c = 0; c < value.cols(); ++c) {
            if (r || c) {
              out << ';';
            }
            out << value(r, c);
          }
        }
        return out.str();
      };
      auto state = [](const Estimate* estimate) {
        if (!estimate) {
          return std::string{};
        }
        const Eigen::Quaterniond q(estimate->x.R);
        const std::array<double, 16> values{estimate->x.p.x(),
                                            estimate->x.p.y(),
                                            estimate->x.p.z(),
                                            estimate->x.v.x(),
                                            estimate->x.v.y(),
                                            estimate->x.v.z(),
                                            q.x(),
                                            q.y(),
                                            q.z(),
                                            q.w(),
                                            estimate->x.bg.x(),
                                            estimate->x.bg.y(),
                                            estimate->x.bg.z(),
                                            estimate->x.ba.x(),
                                            estimate->x.ba.y(),
                                            estimate->x.ba.z()};
        std::ostringstream out;
        out << std::setprecision(17);
        for (size_t k = 0; k < values.size(); ++k) {
          if (k) {
            out << ';';
          }
          out << values[k];
        }
        return out.str();
      };
      auto frontier_before = [](const StateEstimator::CompletedEvent& event) {
        if (!event.has_trace_before) {
          return std::string{};
        }
        const std::array<double, 10> values{event.p_before.x(),
                                            event.p_before.y(),
                                            event.p_before.z(),
                                            event.v_before.x(),
                                            event.v_before.y(),
                                            event.v_before.z(),
                                            event.q_before.x(),
                                            event.q_before.y(),
                                            event.q_before.z(),
                                            event.q_before.w()};
        std::ostringstream out;
        out << std::setprecision(17);
        for (size_t k = 0; k < values.size(); ++k) {
          if (k) {
            out << ';';
          }
          out << values[k];
        }
        return out.str();
      };
      const auto& ao = a.header_update;
      const auto& bo = b.header_update;
      const Eigen::MatrixXd empty;
      const Eigen::MatrixXd& ah = ao ? ao->observation.H : empty;
      const Eigen::MatrixXd& bh = bo ? bo->observation.H : empty;
      const Eigen::MatrixXd& ar = ao ? ao->observation.R : empty;
      const Eigen::MatrixXd& br = bo ? bo->observation.R : empty;
      Eigen::MatrixXd ap = empty, bp = empty;
      if (ao) {
        ap = ao->before.P;
      }
      if (bo) {
        bp = bo->before.P;
      }
      if (enforce_equivalence) {
        outcomes_match =
            outcomes_match && au.innovation.size() == bu.innovation.size() &&
            au.kalman_gain.rows() == bu.kalman_gain.rows() &&
            au.kalman_gain.cols() == bu.kalman_gain.cols() &&
            au.measurement_covariance.rows() == bu.measurement_covariance.rows() &&
            au.measurement_covariance.cols() == bu.measurement_covariance.cols() &&
            (au.innovation.size() == 0 || (au.innovation - bu.innovation).norm() <= 1e-12) &&
            (au.kalman_gain.size() == 0 ||
             (au.kalman_gain - bu.kalman_gain).cwiseAbs().maxCoeff() <= 1e-12) &&
            (au.measurement_covariance.size() == 0 ||
             (au.measurement_covariance - bu.measurement_covariance).cwiseAbs().maxCoeff() <=
                 1e-12) &&
            (au.innovation_covariance.size() == 0 ||
             (au.innovation_covariance - bu.innovation_covariance).cwiseAbs().maxCoeff() <=
                 1e-12) &&
            (!ao || !bo ||
             (ao->observation.H - bo->observation.H).cwiseAbs().maxCoeff() <= 1e-12) &&
            (!ao || !bo ||
             (ao->observation.R - bo->observation.R).cwiseAbs().maxCoeff() <= 1e-12) &&
            (!ao || !bo || (ao->before.P - bo->before.P).cwiseAbs().maxCoeff() <= 1e-12);
      }
      const bool trace_event_in_window =
          (shadow_event_trace_start_ns_ == 0 || a.event.stamp_ns >= shadow_event_trace_start_ns_) &&
          (shadow_event_trace_end_ns_ == 0 || a.event.stamp_ns <= shadow_event_trace_end_ns_);
      if (trace_event_in_window) {
        shadow_event_file_ << std::setprecision(17) << a.source << ',' << a.event.id << ','
                           << a.event.stamp_ns << ',' << (au.accepted ? 1 : 0) << ','
                           << (bu.accepted ? 1 : 0) << ',' << au.reason << ',' << bu.reason << ','
                           << au.nis << ',' << bu.nis << ',' << vec(au.innovation) << ','
                           << vec(bu.innovation) << ',' << mat(ah) << ',' << mat(bh) << ','
                           << mat(ar) << ',' << mat(br) << ',' << mat(au.innovation_covariance)
                           << ',' << mat(bu.innovation_covariance) << ','
                           << mat(au.raw_kalman_gain.size() ? au.raw_kalman_gain : au.kalman_gain)
                           << ',' << mat(au.kalman_gain) << ','
                           << mat(bu.raw_kalman_gain.size() ? bu.raw_kalman_gain : bu.kalman_gain)
                           << ',' << mat(bu.kalman_gain) << ',' << (ao ? ao->held_imu_stamp_ns : 0)
                           << ',' << (bo ? bo->held_imu_stamp_ns : 0) << ',' << mat(ap) << ','
                           << mat(bp) << ',' << mat(ao ? Eigen::MatrixXd(ao->after.P) : empty)
                           << ',' << mat(bo ? Eigen::MatrixXd(bo->after.P) : empty) << ','
                           << state(ao ? &ao->before : nullptr) << ','
                           << state(bo ? &bo->before : nullptr) << ','
                           << state(ao ? &ao->after : nullptr) << ','
                           << state(bo ? &bo->after : nullptr) << ',' << a.frontier_before_ns << ','
                           << b.frontier_before_ns << ',' << a.current.x.stamp_ns << ','
                           << b.current.x.stamp_ns << ',' << frontier_before(a) << ','
                           << frontier_before(b) << ',' << state(&a.current) << ','
                           << state(&b.current) << '\n';
      }
    }
    compareShadowState(source, 0, primary[i].accepted, primary[i].deferred_reason);
  }
  if (!outcomes_match) {
    ++shadow_event_mismatch_count_;
    ++shadow_mismatch_count_;
    if (shadow_first_mismatch_.empty()) {
      shadow_first_mismatch_ = source + ":event outcome mismatch";
    }
  }
  if (primary.empty() || shadow.empty()) {
    compareShadowState(source);
  }
}

/** Copy a consistent estimator view, then publish and log after releasing the filter lock. */
void EskfNode::publishStatus()
{
  DiagnosticsInput report;
  const auto stamp = now();
  const int64_t now_ns = stamp.nanoseconds();
  const auto steady_now = std::chrono::steady_clock::now();
  report.stamp = stamp;
  report.now_ns = now_ns;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    logInitializationReport();
    if (activation_requested_) {
      tryActivate();
    }
    const bool sim_paused = updateSimulationClockState(now_ns, steady_now);
    const auto active_elapsed = activeElapsedNs(now_ns, steady_now);
    report.health = estimator_->status(now_ns,
                                       steady_now,
                                       active_,
                                       active_elapsed,
                                       sim_paused,
                                       use_legacy_wheel_twist_.load(),
                                       planner_traj_,
                                       planner_s_,
                                       activation_requested_,
                                       activation_wait_reason_);
    if (state_trace_file_ && estimator_->initialized() &&
        (last_state_trace_ns_ == 0 || now_ns - last_state_trace_ns_ >= 100'000'000)) {
      const Estimate e = estimator_->current();
      if (e.x.stamp_ns > last_state_trace_header_ns_) {
        last_state_trace_ns_ = now_ns;
        last_state_trace_header_ns_ = e.x.stamp_ns;
        const Eigen::Quaterniond q(e.x.R);
        const auto steady_ns =
            std::chrono::duration_cast<std::chrono::nanoseconds>(steady_now.time_since_epoch())
                .count();
        state_trace_file_ << e.x.stamp_ns << ',' << now_ns << ',' << steady_ns << ','
                          << estimator_->currentEventId() << ',' << e.x.p.x() << ',' << e.x.p.y()
                          << ',' << e.x.p.z() << ',' << e.x.v.x() << ',' << e.x.v.y() << ','
                          << e.x.v.z() << ',' << q.x() << ',' << q.y() << ',' << q.z() << ','
                          << q.w() << ',' << e.x.bg.x() << ',' << e.x.bg.y() << ',' << e.x.bg.z()
                          << ',' << e.x.ba.x() << ',' << e.x.ba.y() << ',' << e.x.ba.z();
        for (int i = 0; i < 15; ++i) {
          for (int j = 0; j < 15; ++j) {
            state_trace_file_ << ',' << e.P(i, j);
          }
        }
        state_trace_file_ << '\n';
        state_trace_file_.flush();
      }
    }
    report.lidar_policy_phase =
        lidar_preserve_invalid_
            ? LidarObservationManager::name(estimator_->lidarObservationPhaseAt(now_ns))
            : "LEGACY";
    report.lidar_recovery_requested = estimator_->lidarObservationState().recovery_requested;
    report.summary_ready = last_diagnostics_summary_.time_since_epoch().count() == 0 ||
                           steady_now - last_diagnostics_summary_ >= std::chrono::seconds(1);
    if (report.summary_ready) {
      last_diagnostics_summary_ = steady_now;
      report.lidar_fused = std::exchange(lidar_fused_window_, 0);
      report.lidar_rejected = std::exchange(lidar_rejected_window_, 0);
      report.lidar_deferred = std::exchange(lidar_deferred_window_, 0);
      report.lidar_reject_reasons.swap(lidar_reject_reasons_window_);
      report.lidar_covariance_stamp_ns = estimator_->fusion().lidar_stamp_ns;
      report.lidar_covariance = {estimator_->fusion().lidar_covariance.x(),
                                 estimator_->fusion().lidar_covariance.y(),
                                 estimator_->fusion().lidar_covariance.z()};
      report.lidar_nis = estimator_->fusion().lidar_nis;
      report.replay_max_ms = std::exchange(max_replay_elapsed_ms_window_, 0.0);
      std::lock_guard<std::mutex> queue_lock(imu_queue_mutex_);
      report.imu_received = std::exchange(imu_receive_count_window_, 0);
      report.imu_dropped = std::exchange(imu_queue_dropped_window_, 0);
      report.input_dropped = std::exchange(input_queue_dropped_window_, 0);
      report.queue_max_depth = std::exchange(max_imu_queue_depth_window_, imu_queue_.size());
      report.receive_gap_ms = std::exchange(max_imu_receive_gap_ms_window_, 0.0);
      report.queue_wait_ms = std::exchange(max_imu_queue_wait_ms_window_, 0.0);
      report.input_wait_ms = std::exchange(max_input_queue_wait_ms_window_, 0.0);
      if (!imu_queue_.empty()) {
        report.oldest_input_ms =
            std::chrono::duration<double, std::milli>(steady_now - imu_queue_.front().received)
                .count();
      }
    }
  }
  diagnostics_->publish(report);
}

} // namespace eskf_localizer
