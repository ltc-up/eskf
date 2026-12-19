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
  bool traces_ok = true;
  for (auto* file : {&event_trace_file_,
                     &kistler_gain_file_,
                     &lidar_header_yaw_file_,
                     &seed_trace_file_,
                     &state_trace_file_,
                     &shadow_trace_file_,
                     &shadow_event_file_}) {
    traces_ok &= file->close();
  }
  auto& qualification = shadow_qualification_file_;
  if (!qualification.is_open()) {
    return;
  }
  qualification << "{\n  \"status\": \""
                << (!traces_ok ? "FAIL"
                    : shadow_expected_divergence_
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

/** @brief Record the opt-in event trace; caller owns the estimator lock.
 * A default-constructed stream can have good status without an open file.
 */
void EskfNode::recordResearchEvent(const StateEstimator::CompletedEvent& completed)
{
  const auto& event = completed.event;
  const auto& source = completed.source;
  const auto& result = completed.result;
  if (lidar_header_yaw_file_.is_open() && lidar_header_yaw_file_ && source == "LIDAR" &&
      completed.header_update) {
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
  if (kistler_gain_file_.is_open() && kistler_gain_file_) {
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
  if (event_trace_file_.is_open() && event_trace_file_ && completed.has_trace_before &&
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
}

/** @brief Record the opt-in state trace at its existing rate and Header semantics. */
void EskfNode::recordResearchState(int64_t now_ns, std::chrono::steady_clock::time_point steady_now)
{
  if (state_trace_file_.is_open() && state_trace_file_ && estimator_->initialized() &&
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
                        << e.x.v.z() << ',' << q.x() << ',' << q.y() << ',' << q.z() << ',' << q.w()
                        << ',' << e.x.bg.x() << ',' << e.x.bg.y() << ',' << e.x.bg.z() << ','
                        << e.x.ba.x() << ',' << e.x.ba.y() << ',' << e.x.ba.z();
      for (int i = 0; i < 15; ++i) {
        for (int j = 0; j < 15; ++j) {
          state_trace_file_ << ',' << e.P(i, j);
        }
      }
      state_trace_file_ << '\n';
    }
  }
}

void EskfNode::compareShadowState(const std::string& source,
                                  uint64_t event_id,
                                  bool accepted,
                                  const std::string& reason)
{
  if (!shadow_estimator_ || !shadow_trace_file_.is_open() || !shadow_trace_file_) {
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
      if (trace_event_in_window && shadow_event_file_) {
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

} // namespace eskf_localizer
