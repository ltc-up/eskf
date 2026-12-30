#include <cmath>
#include <stdexcept>

#include "eskf_localizer/manager/imu_input_manager.hpp"

namespace eskf_localizer {
namespace {
constexpr int64_t kVectorNavBufferHorizonNs = 500000000LL;
constexpr double kMaximumPairedGyroDifferenceRadS = 0.5;
constexpr double kMaximumPairedForceDifferenceMps2 = 5.0;
} // namespace

ImuInputManager::Fir::Fir(std::vector<double> coefficients) : coefficients_(std::move(coefficients))
{
  // A causal unity-DC filter must have a finite, normalized coefficient set.
  if (coefficients_.empty()) {
    throw std::invalid_argument("IMU FIR coefficients cannot be empty");
  }
  double sum = 0.0;
  for (double coefficient : coefficients_) {
    if (!std::isfinite(coefficient)) {
      throw std::invalid_argument("IMU FIR coefficients must be finite");
    }
    sum += coefficient;
  }
  if (std::abs(sum - 1.0) > 1e-9) {
    throw std::invalid_argument("IMU FIR coefficients must sum to one");
  }
}

/**
 * @brief Apply causal FIR taps and retain the source sample's Header timestamp.
 * @param sample IMU angular rate (rad/s), specific force (m/s^2), and sensor time.
 * @return Filtered sample; startup taps are normalized while history fills.
 */
ImuSample ImuInputManager::Fir::step(const ImuSample& sample)
{
  // Coefficients are applied newest-first. Preserve the input Header time;
  // the FIR's physical group delay is a configuration effect, not a timestamp shift.
  history_.push_front(sample);
  if (history_.size() > coefficients_.size()) {
    history_.pop_back();
  }
  ImuSample filtered = sample;
  filtered.omega.setZero();
  filtered.force.setZero();
  double weight = 0.0;
  for (size_t i = 0; i < history_.size(); ++i) {
    filtered.omega += coefficients_[i] * history_[i].omega;
    filtered.force += coefficients_[i] * history_[i].force;
    weight += coefficients_[i];
  }
  // Startup normalization avoids inventing zero acceleration while FIR history fills.
  if (std::abs(weight) < 1e-12) {
    return sample;
  }
  filtered.omega /= weight;
  filtered.force /= weight;
  return filtered;
}

/** @brief Clear per-source FIR history without changing configured coefficients. */
void ImuInputManager::Fir::reset()
{
  history_.clear();
}

/** @brief Construct with Bosch-only input and unity FIR defaults. */
ImuInputManager::ImuInputManager() : ImuInputManager(Config{})
{
}

ImuInputManager::ImuInputManager(Config config)
    : config_(std::move(config)), bosch_fir_(config_.bosch_fir),
      vectornav_fir_(config_.vectornav_fir)
{
  // Invalid windows could create immediate failover or divide-by-zero in paired-time checks.
  if (config_.bosch_timeout_ns <= 0 || config_.pair_window_ns <= 0 ||
      config_.calibration_min_pairs < 1) {
    throw std::invalid_argument("Invalid IMU source timing or calibration parameter");
  }
}

/**
 * @brief Validate and select primary Bosch data while preserving monotonic Header time.
 * @param raw Converted Bosch rate/force sample in ESKF body axes and SI units.
 * @return Selected sample or a reason explaining why no propagation sample was emitted.
 */
ImuSelection ImuInputManager::ingestBosch(const ImuSample& raw)
{
  ImuSelection result;
  result.source = source_;
  if (raw.stamp_ns <= 0 || !raw.omega.allFinite() || !raw.force.allFinite()) {
    result.reason = "BOSCH_INVALID";
    return result;
  }
  if (last_bosch_ && raw.stamp_ns <= last_bosch_->stamp_ns) {
    result.reason = "BOSCH_OUT_OF_ORDER";
    return result;
  }
  const ImuSample sample = bosch_fir_.step(raw);
  // Learn only a bounded offset from near-synchronous, plausible pairs. This
  // aligns the backup sensor without adding a second propagation sample.
  // Estimate VectorNav-to-Bosch bias/scale offset only from closely paired,
  // physically consistent samples; never fuse both streams for one interval.
  last_bosch_ = sample;
  if (last_vectornav_ &&
      std::abs(sample.stamp_ns - last_vectornav_->stamp_ns) <= config_.pair_window_ns) {
    const Eigen::Vector3d gyro_difference = last_vectornav_->omega - sample.omega;
    const Eigen::Vector3d force_difference = last_vectornav_->force - sample.force;
    // The two sensors cannot identify the faulty unit. Inhibit consumption
    // after sustained disagreement, without switching to an unverified peer.
    const int64_t t = sample.stamp_ns;
    if (last_vectornav_->stamp_ns <= t) {
      // Acceleration also includes lever-arm and asynchronous vibration terms.
      if (gyro_difference.norm() >= kMaximumPairedGyroDifferenceRadS) {
        if (!conflict_start_ || t - conflict_last_ > config_.bosch_timeout_ns) {
          conflict_start_ = t;
        }
        conflict_last_ = t;
        disagreement_ = t - conflict_start_ >= 100000000LL;
      } else {
        conflict_start_ = 0;
        disagreement_ = false;
      }
    }
    if (gyro_difference.norm() < kMaximumPairedGyroDifferenceRadS &&
        force_difference.norm() < kMaximumPairedForceDifferenceMps2) {
      const double gain = 1.0 / static_cast<double>(std::min(calibration_pairs_ + 1, 200));
      vectornav_gyro_offset_ += gain * (gyro_difference - vectornav_gyro_offset_);
      vectornav_force_offset_ += gain * (force_difference - vectornav_force_offset_);
      ++calibration_pairs_;
    }
  }
  if (sample.stamp_ns <= last_output_ns_) {
    result.reason = "BOSCH_BEHIND_PROPAGATED_STATE";
    return result;
  }
  if (last_output_ns_ > 0 && sample.stamp_ns - last_output_ns_ > kMaximumImuGapNs) {
    const bool first_gap = !bosch_unusable_;
    bosch_unusable_ = true;
    // Report the transition once. Later Bosch samples still refresh last_bosch_
    // and can return after an alternate stream bridges propagation time, but
    // cannot be emitted across this missing interval on their own.
    if (first_gap) {
      result.reason = source_ == ImuSource::VECTORNAV ? "BOSCH_HANDOFF_GAP" : "BOSCH_SAMPLE_GAP";
    } else {
      result.reason = "BOSCH_WAITING_FOR_BRIDGE";
    }
    return result;
  }
  result.switched = source_ != ImuSource::BOSCH;
  source_ = ImuSource::BOSCH;
  bosch_unusable_ = false;
  result.source = source_;
  result.samples.push_back(sample);
  result.reason = result.switched ? "BOSCH_ACTIVE" : "BOSCH_CONTINUE";
  return result;
}

/**
 * @brief Buffer and optionally select calibrated backup data after Bosch timeout.
 * @param raw Converted VectorNav sample in ESKF body axes and SI units.
 * @return Ordered new backup samples or a reason explaining why the source is withheld.
 */
ImuSelection ImuInputManager::ingestVectorNav(const ImuSample& raw)
{
  ImuSelection result;
  result.source = source_;
  if (raw.stamp_ns <= 0 || !raw.omega.allFinite() || !raw.force.allFinite()) {
    result.reason = "VECTORNAV_INVALID";
    return result;
  }
  if (last_vectornav_ && raw.stamp_ns <= last_vectornav_->stamp_ns) {
    result.reason = "VECTORNAV_OUT_OF_ORDER";
    return result;
  }
  const ImuSample sample = vectornav_fir_.step(raw);
  last_vectornav_ = sample;
  vectornav_history_.push_back(sample);
  while (!vectornav_history_.empty() &&
         sample.stamp_ns - vectornav_history_.front().stamp_ns > kVectorNavBufferHorizonNs) {
    vectornav_history_.pop_front();
  }
  if (!config_.vectornav_fallback) {
    result.reason = "VECTORNAV_FALLBACK_DISABLED";
    return result;
  }
  if (last_bosch_ && sample.stamp_ns - last_bosch_->stamp_ns <= config_.bosch_timeout_ns &&
      source_ != ImuSource::VECTORNAV && !bosch_unusable_) {
    result.reason = "BOSCH_HEALTHY";
    return result;
  }
  if (calibration_pairs_ < config_.calibration_min_pairs) {
    result.reason = "VECTORNAV_OFFSET_UNCALIBRATED";
    return result;
  }
  // Handoff drains the short Header-time buffer in order and skips samples
  // already represented in the ESKF state.
  // On handoff, emit only buffered samples newer than the already propagated
  // state time and remove the calibrated source offset before propagation.
  int64_t previous = last_output_ns_;
  for (const auto& stored : vectornav_history_) {
    if (stored.stamp_ns <= previous) {
      continue;
    }
    if (previous > 0 && stored.stamp_ns - previous > kMaximumImuGapNs) {
      result.samples.clear();
      result.reason = "VECTORNAV_HANDOFF_GAP";
      return result;
    }
    ImuSample corrected = stored;
    corrected.omega -= vectornav_gyro_offset_;
    corrected.force -= vectornav_force_offset_;
    result.samples.push_back(corrected);
    previous = stored.stamp_ns;
  }
  if (result.samples.empty()) {
    result.reason = "VECTORNAV_BEHIND_PROPAGATED_STATE";
    return result;
  }
  result.switched = source_ != ImuSource::VECTORNAV;
  source_ = ImuSource::VECTORNAV;
  result.source = source_;
  result.reason = result.switched ? "VECTORNAV_ACTIVE" : "VECTORNAV_CONTINUE";
  return result;
}

/** @brief Commit a selected frontier after the core accepted its propagation. */
void ImuInputManager::confirmCommitted(int64_t stamp_ns)
{
  if (stamp_ns <= last_output_ns_) {
    return;
  }
  last_output_ns_ = stamp_ns;
  while (!vectornav_history_.empty() && vectornav_history_.front().stamp_ns <= stamp_ns) {
    vectornav_history_.pop_front();
  }
}

bool ImuInputManager::bridgeLost() const
{
  if (!bosch_unusable_ || last_output_ns_ <= 0) {
    return false;
  }
  // Bound the wait for a missing backup by the existing handoff history.
  // Only advancing primary Headers consume this budget, never wall time.
  if (!config_.vectornav_fallback ||
      (last_bosch_ && last_bosch_->stamp_ns - last_output_ns_ > kVectorNavBufferHorizonNs)) {
    return true;
  }
  // Both streams are strictly increasing. Only a buffered or still outstanding
  // backup sample can bridge the first missing interval.
  for (const auto& sample : vectornav_history_) {
    if (sample.stamp_ns > last_output_ns_) {
      return sample.stamp_ns - last_output_ns_ > kMaximumImuGapNs;
    }
  }
  return false;
}

bool ImuInputManager::bothUnavailable(int64_t now_ns) const
{
  if (bridgeLost()) {
    return true;
  }
  // Freshness is compared with ROS time; an uncalibrated backup is not usable.
  const auto fresh = [&](const std::optional<ImuSample>& candidate) {
    return candidate && candidate->stamp_ns <= now_ns &&
           now_ns - candidate->stamp_ns <= config_.bosch_timeout_ns;
  };
  const bool bosch_fresh = !bosch_unusable_ && fresh(last_bosch_);
  const bool vectornav_fresh = config_.vectornav_fallback &&
                               calibration_pairs_ >= config_.calibration_min_pairs &&
                               fresh(last_vectornav_);
  return !bosch_fresh && !vectornav_fresh;
}

std::optional<ImuSample> ImuInputManager::freshRecoverySample(int64_t now_ns,
                                                              int64_t max_age_ns) const
{
  std::optional<ImuSample> best;
  const auto consider = [&](const std::optional<ImuSample>& candidate, bool vectornav) {
    if (!candidate || candidate->stamp_ns <= 0 || candidate->stamp_ns > now_ns ||
        now_ns - candidate->stamp_ns > max_age_ns || !candidate->omega.allFinite() ||
        !candidate->force.allFinite()) {
      return;
    }
    ImuSample sample = *candidate;
    if (vectornav) {
      sample.omega -= vectornav_gyro_offset_;
      sample.force -= vectornav_force_offset_;
    }
    if (!best || sample.stamp_ns > best->stamp_ns) {
      best = sample;
    }
  };
  consider(last_bosch_, false);
  if (config_.vectornav_fallback && calibration_pairs_ >= config_.calibration_min_pairs) {
    consider(last_vectornav_, true);
  }
  return best;
}
} // namespace eskf_localizer
