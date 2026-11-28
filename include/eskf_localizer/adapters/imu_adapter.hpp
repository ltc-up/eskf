#pragma once

#include <deque>
#include <optional>
#include <string>
#include <vector>

#include <sensor_msgs/msg/imu.hpp>
#include <vectornav_msgs/msg/imu_group.hpp>

#include "eskf_localizer/core/imu_propagation.hpp"

namespace eskf_localizer {
/**
 * @brief Convert Bosch or VectorNav ROS messages into base-axis IMU samples.
 * @note Message Header time is preserved; angular rate is rad/s and specific
 * force is m/s^2. No bias is removed here.
 */
class ImuAdapter
{
public:
  /** @param R_base_sensor Fixed rotation from sensor axes into base_link axes. */
  explicit ImuAdapter(const Eigen::Matrix3d& R_base_sensor) : R_(R_base_sensor)
  {
  }

  /** @brief Convert Bosch raw values while preserving the Header timestamp. */
  ImuSample bosch(const sensor_msgs::msg::Imu& msg) const;

  /** @brief Convert VectorNav uncompensated values at their native sample rate. */
  ImuSample vectorNav(const vectornav_msgs::msg::ImuGroup& msg) const;

private:
  /// Fixed sensor-to-base rotation; translation does not affect vector quantities.
  Eigen::Matrix3d R_;
};

enum class ImuSource
{
  NONE,
  BOSCH,
  VECTORNAV
};

struct ImuSelection
{
  /// Samples selected for propagation, increasing by original Header time.
  std::vector<ImuSample> samples;
  /// Active source after this input was examined.
  ImuSource source = ImuSource::NONE;
  /// True only when the active source differs from the previous selection.
  bool switched = false;
  /// Stable reason for selection, rejection or withheld backup data.
  std::string reason;
};

/**
 * @brief Select one timestamped IMU stream and align its overlapping samples.
 *
 * Bosch is primary. An enabled VectorNav backup is released only after Bosch
 * timeout and overlap calibration. Its calibration offset aligns sensor
 * systems; the ESKF state biases remain the only dynamic bg/ba estimate. Every
 * returned sample keeps its original sensor timestamp and source rate.
 */
class ImuInputManager
{
public:
  /** @brief Source timeouts/overlap in ns and per-source FIR coefficients. */
  struct Config
  {
    /// Bosch stale threshold before backup selection, nanoseconds.
    int64_t bosch_timeout_ns = 50000000LL;
    /// Maximum difference between paired sensor Header times, nanoseconds.
    int64_t pair_window_ns = 10000000LL;
    /// Plausible pairs required before backup bias alignment is used.
    int calibration_min_pairs = 20;
    bool vectornav_fallback = false;
    std::vector<double> bosch_fir{1.0};
    std::vector<double> vectornav_fir{1.0};
  };

  /** @brief Construct with primary-only defaults. */
  ImuInputManager();

  /** @brief Construct from validated timeout, overlap and causal FIR settings. */
  explicit ImuInputManager(Config config);

  /** @brief Observe a Bosch sample and return it only when Bosch is selected. */
  ImuSelection ingestBosch(const ImuSample& sample);

  /** @brief Observe a VectorNav sample and return ordered backup samples if selected. */
  ImuSelection ingestVectorNav(const ImuSample& sample);

  /** @brief Advance the selected frontier only after Replay commits this IMU. */
  void confirmCommitted(int64_t stamp_ns);

  ImuSource source() const
  {
    return source_;
  }

  /** @brief Number of plausible paired samples accumulated for source alignment. */
  int calibrationPairs() const
  {
    return calibration_pairs_;
  }

  /** @brief Newest Replay-confirmed selected IMU time, nanoseconds. */
  int64_t lastOutputStamp() const
  {
    return last_output_ns_;
  }

  /** @brief Report whether configured sources lack fresh Header-time samples. */
  bool bothUnavailable(int64_t now_ns) const;

  /** @brief Return a real recent sensor sample suitable for an operator-confirmed static reset. */
  std::optional<ImuSample> freshRecoverySample(int64_t now_ns, int64_t max_age_ns) const;

private:
  class Fir
  {
  public:
    explicit Fir(std::vector<double> coefficients);
    ImuSample step(const ImuSample& sample);
    void reset();

  private:
    /// Newest-first causal taps and corresponding raw Header-time samples.
    std::vector<double> coefficients_;
    std::deque<ImuSample> history_;
  };

  /// Failover/preprocessing limits; time values are nanoseconds.
  Config config_;
  Fir bosch_fir_;
  Fir vectornav_fir_;
  ImuSource source_ = ImuSource::NONE;
  /// Latest accepted Bosch/VectorNav samples after source-local filtering.
  std::optional<ImuSample> last_bosch_;
  std::optional<ImuSample> last_vectornav_;
  /// Short backup history drained in source-time order during handoff.
  std::deque<ImuSample> vectornav_history_;
  /// Paired-source offsets applied only to VectorNav values, before core bias handling.
  Eigen::Vector3d vectornav_gyro_offset_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d vectornav_force_offset_ = Eigen::Vector3d::Zero();
  int calibration_pairs_ = 0;
  /// Newest selected IMU Header time confirmed by DelayedReplay.
  int64_t last_output_ns_ = 0;
  /// Blocks repeated failover attempts until Bosch is usable and contiguous again.
  bool bosch_unusable_ = false;
};
} // namespace eskf_localizer
